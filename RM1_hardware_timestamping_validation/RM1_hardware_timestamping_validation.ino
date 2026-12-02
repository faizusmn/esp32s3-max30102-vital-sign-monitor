#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include "MAX30105.h"
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include "esp_timer.h"

// ============================================================
// RM1 VALIDATION FIRMWARE - SKRIPSI
// "Efektivitas Hardware Timestamping dalam ISR dengan Konfigurasi
//  FIFO MAX30102 terhadap Eliminasi Jitter, Kestabilan Interval
//  Sampling, dan Akurasi Ekstraksi Sinyal PPG Mentah (Raw Data)"
//
// Target Hardware : ESP32-S3 + MAX30102 (+ Opsional OLED SSD1306)
// I2C Bus         : 400 kHz Fast Mode (SDA=GPIO8, SCL=GPIO9)
// Hardware INT    : GPIO4 (Active-Low FALLING, A_FULL = 24 sampel)
//
// 4 MODE PENGUJIAN INTERAKTIF (Serial 115200 baud, Seragam 30 Detik):
//   [1] Mode 1 (Default, 30 dtk) : Akuisisi Deterministik ISR + FIFO (Silent)
//   [2] Mode 2 (30 dtk)          : Stress-Test ISR + FIFO + Refresh OLED 5 Hz
//   [3] Mode 3 (30 dtk)          : Baseline Task FreeRTOS Periodik (60 ms) + OLED 5 Hz
//   [4] Mode 4 (30 dtk)          : Baseline Konvensional (Software Polling + OLED 5 Hz)
//
// Perintah Serial tambahan setelah selesai:
//   'p' -> Cetak ulang laporan lengkap & tabel Markdown siap salin (Bab 6)
//   'w' -> Ekspor preview CSV sinyal mentah 400 Hz & sinyal desimasi 50 Hz
//   'm' -> Tampilkan menu / batalkan auto-start
//   'r' -> Restart ESP32
// ============================================================

// ============================================================
// KONFIGURASI PIN & PERANGKAT KERAS
// ============================================================
#define I2C_SDA                 8
#define I2C_SCL                 9
#define INT_PIN                 4

#define MAX30102_ADDR           0x57
#define EXPECTED_PART_ID        0x15

#define OLED_WIDTH              128
#define OLED_HEIGHT             64
#define OLED_ADDR               0x3C
#define OLED_REFRESH_MS         200UL   // 5 Hz refresh rate pada Mode 2, 3, & 4

// ============================================================
// REGISTER MAX30102
// ============================================================
#define REG_INT_STATUS_1        0x00
#define REG_INT_STATUS_2        0x01
#define REG_INT_ENABLE_1        0x02
#define REG_INT_ENABLE_2        0x03
#define REG_FIFO_WR_PTR         0x04
#define REG_FIFO_OVF            0x05
#define REG_FIFO_RD_PTR         0x06
#define REG_FIFO_DATA           0x07
#define REG_FIFO_CONFIG         0x08
#define REG_MODE_CONFIG         0x09
#define REG_SPO2_CONFIG         0x0A
#define REG_LED1_PA             0x0C    // Red LED
#define REG_LED2_PA             0x0D    // IR LED
#define REG_PART_ID             0xFF

// ============================================================
// PARAMETER AKUISISI TERVALIDASI
// ============================================================
#define SAMPLE_RATE_HZ          400
#define SAMPLE_PERIOD_US        2500LL
#define FIFO_CAPACITY           32
#define FIFO_BATCH              24
#define FIFO_SAFETY_MARGIN      (FIFO_CAPACITY - FIFO_BATCH) // 8 slot = 20 ms
#define EXPECTED_EVENT_US       60000LL                      // 24 x 2500 us

#define LED_BRIGHTNESS          40      // ~8 mA
#define SENSOR_AVERAGING        1
#define SENSOR_LED_MODE         2       // Red + IR (SpO2 mode)
#define SENSOR_PULSE_WIDTH      411     // 18-bit ADC resolution
#define SENSOR_ADC_RANGE        4096    // 4096 nA full scale

// Register target eksplisit & readback verification:
// FIFO_CONFIG = 0x08 -> SMP_AVE=000 (1), FIFO_ROLLOVER_EN=0, FIFO_A_FULL=8 (24 unread)
// SPO2_CONFIG = 0x2F -> ADC_RGE=01 (4096nA), SR=011 (400Hz), PW=11 (411us, 18-bit)
// INT_ENABLE1 = 0x80 -> A_FULL_EN=1
#define TARGET_FIFO_CONFIG      0x08
#define TARGET_SPO2_CONFIG      0x2F
#define TARGET_INT_ENABLE_1     0x80

// ============================================================
// DURASI PENGUJIAN & PARAMETER DESIMASI (SERAGAM 30 DETIK)
// ============================================================
#define ISR_TEST_DURATION_MS    30000UL
#define RTOS_TEST_DURATION_MS   30000UL
#define RTOS_TASK_PERIOD_MS     60UL    // Periode task FreeRTOS 60 ms (= 24 sampel @ 400 Hz)
#define POLL_TEST_DURATION_MS   30000UL
#define AUTOSTART_COUNTDOWN_MS  5000UL

#define DECIMATION_FACTOR       8
#define OUTPUT_RATE_HZ          50
#define FILTER_WARMUP_SAMPLES   5
#define LPF_SETTLE_SAMPLES      100     // Skip 0.25s awal untuk metrik noise LPF

// ============================================================
// BATAS STANDAR MEDIS & BIOMEDIS (RM1)
// ============================================================
#define STD_SAMPLING_1PCT_BATCH_US  600.0   // < 1% * 60000 us (< 25 us/sampel)
#define STD_HRV_SIGMA_MAX_US        1000.0  // <= 1 ms untuk PRV/HRV & morfologi
#define STD_INSTRUMENT_CV_MAX_PCT   0.1     // < 0.1% sistem akuisisi deterministik
#define STD_MAX30102_RC_TOL_PCT     1.53    // Toleransi osilator RC MAX30102 datasheet +-1.53%

// ============================================================
// KAPASITAS BUFFER STATIS (ZERO HEAP ALLOCATION, SELARAS PROTOTYPE_FINAL)
// ============================================================
#define ISR_QUEUE_SIZE          128
#define RAM_BUFFER_SIZE         1024
#define MAX_EVENTS              600
#define RAW_PREVIEW_CAP         1000    // 2.5 detik @ 400 Hz
#define DECIM_PREVIEW_CAP       1500    // 30 detik @ 50 Hz

#define ADC_FULL_SCALE          262143UL
#define SAT_95_THRESHOLD        250000UL
#define SAT_97_THRESHOLD        255000UL
#define SAT_99_THRESHOLD        260000UL

// ============================================================
// INSTANSIASI PERANGKAT KERAS
// ============================================================
MAX30105 particleSensor;
Adafruit_SSD1306 display(OLED_WIDTH, OLED_HEIGHT, &Wire, -1);
bool oledReady = false;

// ============================================================
// STRUKTUR DATA
// ============================================================
enum TestMode : uint8_t
{
  MODE_NONE = 0,
  MODE_1_ISR_SILENT = 1,
  MODE_2_ISR_OLED_STRESS = 2,
  MODE_3_FREERTOS_TASK = 3,
  MODE_4_POLLING_BASELINE = 4
};

enum RunState : uint8_t
{
  STATE_WAIT_AUTOSTART = 0,
  STATE_MENU_IDLE = 1,
  STATE_RUNNING = 2,
  STATE_DONE = 3
};

struct PPGSample
{
  int64_t timestamp_us;
  uint32_t red;
  uint32_t ir;
  uint32_t sampleIndex;
};

struct RawSamplePreview
{
  int64_t ts_us;
  uint32_t red;
  uint32_t ir;
};

struct DecimSamplePreview
{
  int64_t ts_us;
  float red;
  float ir;
};

struct ChannelStats
{
  uint64_t count = 0;
  double minVal = 1e18;
  double maxVal = -1e18;
  double mean = 0.0;
  double m2 = 0.0;

  uint64_t count95 = 0;
  uint64_t count97 = 0;
  uint64_t count99 = 0;
  uint64_t zeroCount = 0;

  double first2sSum = 0.0;
  uint64_t first2sCount = 0;
  double last2sSum = 0.0;
  uint64_t last2sCount = 0;

  bool hasPrev = false;
  double prevVal = 0.0;
  double diffMean = 0.0;
  double diffM2 = 0.0;
  uint64_t diffCount = 0;
};

struct RegisterAudit
{
  uint8_t partId = 0;
  uint8_t fifoConfig = 0;
  uint8_t spo2Config = 0;
  uint8_t intEnable1 = 0;
  uint8_t modeConfig = 0;
  uint8_t led1Pa = 0;
  uint8_t led2Pa = 0;
  bool allMatch = false;
};

struct ModeSummary
{
  bool valid = false;
  uint8_t modeId = 0;
  uint32_t durationMs = 0;
  uint32_t isrOrPollEvents = 0;
  uint64_t totalSamples = 0;
  double sampleLossPct = 0.0;
  uint32_t fifoOverflow = 0;
  uint32_t ramOverflow = 0;
  uint8_t maxFifoUnread = 0;

  // Timing utama (ISR untuk Mode 1/2, Polling untuk Mode 3)
  double meanIntervalUs = 0.0;
  double actualFsHz = 0.0;
  double staticSkewUs = 0.0;
  double oscDevPct = 0.0;
  double jitterPPUs = 0.0;
  double stdDevUs = 0.0;
  double allanDevUs = 0.0;
  double cvPct = 0.0;

  // Pembanding Software Post-I2C dalam mode yang sama
  double swJitterPPUs = 0.0;
  double swStdDevUs = 0.0;
  double swCvPct = 0.0;
  double meanServiceLatUs = 0.0;
  double meanI2cReadUs = 0.0;

  // Raw & LPF/Decimation accuracy
  double irMeanDc = 0.0;
  double irAcRms = 0.0;
  double irAcDcPct = 0.0;
  double irDiffNoiseRaw = 0.0;
  double irDiffNoiseDecim50 = 0.0;
  double irLpfAttenuationDb = 0.0;

  bool stdPass = false;
};

// ============================================================
// ANTREAN ISR & RING BUFFER RAM (ALOKASI STATIS)
// ============================================================
volatile int64_t isrTimestampQueue[ISR_QUEUE_SIZE];
volatile uint16_t isrQueueWrite = 0;
volatile uint16_t isrQueueRead = 0;
volatile uint16_t isrQueueCount = 0;
volatile uint32_t totalIsrEvents = 0;
volatile uint32_t isrQueueOverflow = 0;

PPGSample ringBuffer[RAM_BUFFER_SIZE];
uint16_t ringWrite = 0;
uint16_t ringRead = 0;
uint16_t ringCount = 0;
uint16_t ringMaxCount = 0;

// Rekaman per-event untuk analisis two-pass exact
int64_t eventTsISR[MAX_EVENTS];
int64_t eventTsSwStart[MAX_EVENTS];
int64_t eventTsSwEnd[MAX_EVENTS];
uint8_t eventUnread[MAX_EVENTS];
uint8_t eventSamplesRead[MAX_EVENTS];
uint16_t recordedEvents = 0;

// Sinkronisasi FreeRTOS khusus Mode 3 (Task Periodik 60 ms + OLED 5 Hz)
SemaphoreHandle_t i2cMutex = nullptr;
portMUX_TYPE ringMux = portMUX_INITIALIZER_UNLOCKED;
TaskHandle_t rtosTaskHandle = nullptr;
volatile bool rtosTaskStopFlag = false;
volatile bool rtosTaskDoneFlag = true;
volatile uint32_t totalRtosEvents = 0;

// Preview buffer untuk ekspor CSV perintah 'w'
RawSamplePreview rawPreview[RAW_PREVIEW_CAP];
uint16_t rawPreviewCount = 0;
DecimSamplePreview decimPreview[DECIM_PREVIEW_CAP];
uint16_t decimPreviewCount = 0;

// Scratchpad FIFO batch read (kapasitas 32 agar Mode 3 FreeRTOS bisa menguras FIFO penuh)
uint32_t redBatch[FIFO_CAPACITY];
uint32_t irBatch[FIFO_CAPACITY];

// ============================================================
// FILTER LPF BUTTERWORTH ORDE-2 (Fc = 10 Hz @ 400 Hz)
// Koefisien identik dengan Prototype_Final.ino & E5A1/E7.7
// ============================================================
const float COEF_B0 = 0.0055427172f;
const float COEF_B1 = 0.0110854344f;
const float COEF_B2 = 0.0055427172f;
const float COEF_A1 = -1.7786317778f;
const float COEF_A2 = 0.8008026467f;

class BiquadLowPass
{
public:
  float x1 = 0.0f, x2 = 0.0f;
  float y1 = 0.0f, y2 = 0.0f;
  bool initialized = false;

  void reset()
  {
    x1 = x2 = y1 = y2 = 0.0f;
    initialized = false;
  }

  void prime(float x)
  {
    x1 = x2 = x;
    y1 = y2 = x;
    initialized = true;
  }

  float process(float x)
  {
    if (!initialized)
    {
      prime(x);
      return x;
    }

    float y = COEF_B0 * x + COEF_B1 * x1 + COEF_B2 * x2
              - COEF_A1 * y1 - COEF_A2 * y2;
    x2 = x1;
    x1 = x;
    y2 = y1;
    y1 = y;
    return y;
  }
};

BiquadLowPass redFilter;
BiquadLowPass irFilter;
uint32_t warmupRed[FILTER_WARMUP_SAMPLES];
uint32_t warmupIR[FILTER_WARMUP_SAMPLES];
uint8_t warmupCount = 0;
bool filterWarmupComplete = false;
uint32_t decimationPhase = 0;

// ============================================================
// VARIABEL STATISTIK & INTEGRITAS RUN
// ============================================================
TestMode activeMode = MODE_NONE;
RunState runState = STATE_WAIT_AUTOSTART;
uint32_t bootMs = 0;
uint32_t runStartMs = 0;
uint32_t runEndMs = 0;
uint32_t lastOledRefreshMs = 0;
uint32_t oledRefreshCount = 0;

RegisterAudit regAudit;

// Accounting & integrity counters
uint32_t servicedEvents = 0;
uint32_t failedServiceEvents = 0;
uint32_t fifoReadFailures = 0;
uint32_t fifoOverflowEvents = 0;
uint32_t fifoOverflowCounterSum = 0;
uint32_t fifoPointerAdvanceErrors = 0;
uint8_t maxFifoUnreadObserved = 0;

uint32_t totalSamplesAcquired = 0;
uint32_t totalSamplesStored = 0;
uint32_t totalSamplesConsumed = 0;
uint32_t ramOverflowSamples = 0;
uint32_t nextSampleIndex = 0;
uint32_t expectedConsumerSampleIndex = 0;
uint32_t missingSequenceSamples = 0;
uint32_t duplicateSequenceSamples = 0;
uint32_t outOfOrderSequenceSamples = 0;

// Reconstructed nominal per-sample timing check (Mode 1/2)
int64_t lastNomSampleTs = 0;
uint64_t reconNomIntervals = 0;
uint64_t reconNomNon2500 = 0;
uint64_t reconNomWithinBatchNon2500 = 0;
uint64_t reconNomMonotonicityErr = 0;
double reconNomSumUs = 0.0;
int64_t reconNomMinUs = INT64_MAX;
int64_t reconNomMaxUs = 0;

// Mode 3 Software Polling Online Stats (Welford)
bool pollHavePrevTs = false;
int64_t pollPrevTs = 0;
uint64_t pollIntervals = 0;
double pollMeanUs = 0.0;
double pollM2Us = 0.0;
int64_t pollMinUs = INT64_MAX;
int64_t pollMaxUs = 0;
uint64_t pollOutOf10PctCount = 0; // luar 2500 +- 250 us
uint64_t pollOver1MsJitterCount = 0;
uint32_t pollReadCycles = 0;

// Statistik kanal PPG
ChannelStats rawRedStats;
ChannelStats rawIRStats;
ChannelStats lpfRedStats;
ChannelStats lpfIRStats;
ChannelStats decimRedStats;
ChannelStats decimIRStats;

// Akumulator RMS noise frekuensi tinggi yang dipangkas LPF (> 10 Hz)
double hfNoiseSqSumRed = 0.0;
double hfNoiseSqSumIR = 0.0;
uint64_t hfNoiseCount = 0;

// Cache ringkasan untuk perbandingan Mode 1 vs Mode 2 vs Mode 3 vs Mode 4
ModeSummary modeSummaries[5];
ModeSummary lastSummary;

// ============================================================
// FORWARD DECLARATIONS
// ============================================================
bool writeRegister8(uint8_t reg, uint8_t value);
uint8_t readRegister8(uint8_t reg);
uint8_t fifoUnreadCount();
bool readOneFifoSample(uint32_t &red, uint32_t &ir);
void IRAM_ATTR max30102ISR();
bool configureAndAuditSensor(bool enableInterrupt);
void stopSensorClean();
void startMode(TestMode mode);
void servicePendingISRs();
void consumeRAMBuffer(uint32_t expectedDurationMs);
void rtosAcquisitionTask(void *pvParameters);
void pollMode4Step();
void finalizeRun();
void printFullReport(const ModeSummary &s);
void printComparisonTable();
void dumpWaveformsCSV();
void printMenu();
void updateOledStatus(const char *line1, const char *line2, const char *line3, const char *line4);

// ============================================================
// FUNGSI AKSES REGISTER I2C
// ============================================================
bool writeRegister8(uint8_t reg, uint8_t value)
{
  Wire.beginTransmission(MAX30102_ADDR);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

uint8_t readRegister8(uint8_t reg)
{
  Wire.beginTransmission(MAX30102_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0)
    return 0xFF;

  if (Wire.requestFrom(MAX30102_ADDR, (uint8_t)1, (uint8_t)true) != 1)
    return 0xFF;

  return Wire.read();
}

uint8_t fifoUnreadCount()
{
  uint8_t wr = readRegister8(REG_FIFO_WR_PTR) & 0x1F;
  uint8_t rd = readRegister8(REG_FIFO_RD_PTR) & 0x1F;
  return (uint8_t)((wr - rd) & 0x1F);
}

void resetFIFO()
{
  writeRegister8(REG_FIFO_WR_PTR, 0x00);
  writeRegister8(REG_FIFO_OVF, 0x00);
  writeRegister8(REG_FIFO_RD_PTR, 0x00);
}

bool readOneFifoSample(uint32_t &red, uint32_t &ir)
{
  Wire.beginTransmission(MAX30102_ADDR);
  Wire.write(REG_FIFO_DATA);
  if (Wire.endTransmission(false) != 0)
    return false;

  if (Wire.requestFrom(MAX30102_ADDR, (uint8_t)6, (uint8_t)true) != 6)
  {
    while (Wire.available()) Wire.read();
    return false;
  }

  uint32_t redRaw = ((uint32_t)Wire.read() << 16) |
                    ((uint32_t)Wire.read() << 8)  |
                    ((uint32_t)Wire.read());
  uint32_t irRaw  = ((uint32_t)Wire.read() << 16) |
                    ((uint32_t)Wire.read() << 8)  |
                    ((uint32_t)Wire.read());

  red = redRaw & 0x3FFFFUL;
  ir  = irRaw  & 0x3FFFFUL;
  return true;
}

// ============================================================
// HARDWARE ISR (BERADA DI IRAM AGAR BEBAS CACHE MISS)
// ============================================================
void IRAM_ATTR max30102ISR()
{
  // T0 + ~1 us: Tangkap waktu hardware 64-bit SEBELUM transaksi I2C apapun
  const int64_t now = esp_timer_get_time();

  totalIsrEvents++;

  if (isrQueueCount >= ISR_QUEUE_SIZE)
  {
    isrQueueOverflow++;
    return;
  }

  isrTimestampQueue[isrQueueWrite] = now;
  isrQueueWrite++;
  if (isrQueueWrite >= ISR_QUEUE_SIZE)
    isrQueueWrite = 0;

  isrQueueCount++;
}

// ============================================================
// HELPER STATISTIK ONLINE (WELFORD)
// ============================================================
void resetChannelStats(ChannelStats &s)
{
  s = ChannelStats();
}

void updateChannelStats(ChannelStats &s, double val, uint32_t sampleIdx,
                        uint32_t fsHz, uint32_t durationMs)
{
  s.count++;
  if (val < s.minVal) s.minVal = val;
  if (val > s.maxVal) s.maxVal = val;

  double delta = val - s.mean;
  s.mean += delta / (double)s.count;
  double delta2 = val - s.mean;
  s.m2 += delta * delta2;

  if (val >= (double)SAT_95_THRESHOLD) s.count95++;
  if (val >= (double)SAT_97_THRESHOLD) s.count97++;
  if (val >= (double)SAT_99_THRESHOLD) s.count99++;
  if (val == 0.0) s.zeroCount++;

  uint32_t twoSecSamples = 2UL * fsHz;
  uint32_t expectedTotal = (durationMs / 1000UL) * fsHz;

  if (sampleIdx < twoSecSamples)
  {
    s.first2sSum += val;
    s.first2sCount++;
  }
  if (expectedTotal > twoSecSamples && sampleIdx >= (expectedTotal - twoSecSamples))
  {
    s.last2sSum += val;
    s.last2sCount++;
  }

  if (s.hasPrev)
  {
    double d = val - s.prevVal;
    s.diffCount++;
    double dd = d - s.diffMean;
    s.diffMean += dd / (double)s.diffCount;
    double dd2 = d - s.diffMean;
    s.diffM2 += dd * dd2;
  }
  s.prevVal = val;
  s.hasPrev = true;
}

double getStdDev(const ChannelStats &s)
{
  if (s.count < 2) return 0.0;
  double v = s.m2 / (double)(s.count - 1);
  return (v > 0.0) ? sqrt(v) : 0.0;
}

double getDiffNoiseRms(const ChannelStats &s)
{
  // RMS dari selisih berurutan dibagi sqrt(2) mengaproksimasi white noise sigma
  if (s.diffCount < 2) return 0.0;
  double v = s.diffM2 / (double)(s.diffCount - 1);
  double stdDiff = (v > 0.0) ? sqrt(v) : 0.0;
  return stdDiff / sqrt(2.0);
}

// ============================================================
// HELPER OLED
// ============================================================
void updateOledStatus(const char *line1, const char *line2,
                      const char *line3, const char *line4)
{
  if (!oledReady) return;

  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);

  display.setCursor(0, 0);
  display.println(line1);
  display.drawFastHLine(0, 10, 128, SSD1306_WHITE);

  display.setCursor(0, 16);
  display.println(line2);
  display.setCursor(0, 32);
  display.println(line3);
  display.setCursor(0, 48);
  display.println(line4);

  display.display();
  // Cegah Adafruit_SSD1306 menurunkan clock I2C menjadi 100 kHz setelah refresh
  Wire.setClock(400000);
}

// ============================================================
// MANAJEMEN RING BUFFER RAM
// ============================================================
bool pushRAM(const PPGSample &sample)
{
  portENTER_CRITICAL(&ringMux);
  if (ringCount >= RAM_BUFFER_SIZE)
  {
    ramOverflowSamples++;
    portEXIT_CRITICAL(&ringMux);
    return false;
  }

  ringBuffer[ringWrite] = sample;
  ringWrite = (ringWrite + 1) % RAM_BUFFER_SIZE;
  ringCount++;
  totalSamplesStored++;

  if (ringCount > ringMaxCount)
    ringMaxCount = ringCount;

  portEXIT_CRITICAL(&ringMux);
  return true;
}

bool popRAM(PPGSample &sample)
{
  portENTER_CRITICAL(&ringMux);
  if (ringCount == 0)
  {
    portEXIT_CRITICAL(&ringMux);
    return false;
  }

  sample = ringBuffer[ringRead];
  ringRead = (ringRead + 1) % RAM_BUFFER_SIZE;
  ringCount--;
  totalSamplesConsumed++;
  portEXIT_CRITICAL(&ringMux);
  return true;
}

// ============================================================
// FILTERING & DESIMASI 400 Hz -> 50 Hz
// ============================================================
uint32_t median5(const uint32_t v[5])
{
  uint32_t a[5];
  for (uint8_t i = 0; i < 5; i++) a[i] = v[i];
  for (uint8_t i = 0; i < 5; i++)
    for (uint8_t j = i + 1; j < 5; j++)
      if (a[j] < a[i])
      {
        uint32_t t = a[i];
        a[i] = a[j];
        a[j] = t;
      }
  return a[2];
}

void processFilteredAndDecimate(const PPGSample &sample, uint32_t durationMs)
{
  if (!filterWarmupComplete)
  {
    warmupRed[warmupCount] = sample.red;
    warmupIR[warmupCount] = sample.ir;
    warmupCount++;

    if (warmupCount < FILTER_WARMUP_SAMPLES)
      return;

    redFilter.prime((float)median5(warmupRed));
    irFilter.prime((float)median5(warmupIR));
    filterWarmupComplete = true;
    decimationPhase = FILTER_WARMUP_SAMPLES % DECIMATION_FACTOR;
    return;
  }

  float filtRed = redFilter.process((float)sample.red);
  float filtIR  = irFilter.process((float)sample.ir);

  if (!isfinite(filtRed) || !isfinite(filtIR))
    return;

  updateChannelStats(lpfRedStats, (double)filtRed, sample.sampleIndex,
                     SAMPLE_RATE_HZ, durationMs);
  updateChannelStats(lpfIRStats, (double)filtIR, sample.sampleIndex,
                     SAMPLE_RATE_HZ, durationMs);

  // Ukur energi noise frekuensi tinggi (>10 Hz) yang dipangkas setelah settling
  if (sample.sampleIndex >= LPF_SETTLE_SAMPLES)
  {
    double diffR = (double)sample.red - (double)filtRed;
    double diffI = (double)sample.ir  - (double)filtIR;
    hfNoiseSqSumRed += diffR * diffR;
    hfNoiseSqSumIR  += diffI * diffI;
    hfNoiseCount++;
  }

  if (decimationPhase == (DECIMATION_FACTOR - 1))
  {
    decimationPhase = 0;
    uint32_t decimIdx = (uint32_t)decimIRStats.count;

    updateChannelStats(decimRedStats, (double)filtRed, decimIdx,
                       OUTPUT_RATE_HZ, durationMs);
    updateChannelStats(decimIRStats, (double)filtIR, decimIdx,
                       OUTPUT_RATE_HZ, durationMs);

    if (decimPreviewCount < DECIM_PREVIEW_CAP)
    {
      decimPreview[decimPreviewCount].ts_us = sample.timestamp_us;
      decimPreview[decimPreviewCount].red   = filtRed;
      decimPreview[decimPreviewCount].ir    = filtIR;
      decimPreviewCount++;
    }
  }
  else
  {
    decimationPhase++;
  }
}

// ============================================================
// RESET STATE & KONFIGURASI SENSOR + AUDIT REGISTER
// ============================================================
void resetAllRunState()
{
  noInterrupts();
  isrQueueWrite = 0;
  isrQueueRead = 0;
  isrQueueCount = 0;
  totalIsrEvents = 0;
  isrQueueOverflow = 0;
  interrupts();

  ringWrite = 0;
  ringRead = 0;
  ringCount = 0;
  ringMaxCount = 0;

  recordedEvents = 0;
  rawPreviewCount = 0;
  decimPreviewCount = 0;

  redFilter.reset();
  irFilter.reset();
  warmupCount = 0;
  filterWarmupComplete = false;
  decimationPhase = 0;

  servicedEvents = 0;
  failedServiceEvents = 0;
  fifoReadFailures = 0;
  fifoOverflowEvents = 0;
  fifoOverflowCounterSum = 0;
  fifoPointerAdvanceErrors = 0;
  maxFifoUnreadObserved = 0;

  totalSamplesAcquired = 0;
  totalSamplesStored = 0;
  totalSamplesConsumed = 0;
  ramOverflowSamples = 0;
  nextSampleIndex = 0;
  expectedConsumerSampleIndex = 0;
  missingSequenceSamples = 0;
  duplicateSequenceSamples = 0;
  outOfOrderSequenceSamples = 0;

  lastNomSampleTs = 0;
  reconNomIntervals = 0;
  reconNomNon2500 = 0;
  reconNomWithinBatchNon2500 = 0;
  reconNomMonotonicityErr = 0;
  reconNomSumUs = 0.0;
  reconNomMinUs = INT64_MAX;
  reconNomMaxUs = 0;

  pollHavePrevTs = false;
  pollPrevTs = 0;
  pollIntervals = 0;
  pollMeanUs = 0.0;
  pollM2Us = 0.0;
  pollMinUs = INT64_MAX;
  pollMaxUs = 0;
  pollOutOf10PctCount = 0;
  pollOver1MsJitterCount = 0;
  pollReadCycles = 0;

  resetChannelStats(rawRedStats);
  resetChannelStats(rawIRStats);
  resetChannelStats(lpfRedStats);
  resetChannelStats(lpfIRStats);
  resetChannelStats(decimRedStats);
  resetChannelStats(decimIRStats);

  hfNoiseSqSumRed = 0.0;
  hfNoiseSqSumIR = 0.0;
  hfNoiseCount = 0;
  oledRefreshCount = 0;
  totalRtosEvents = 0;
  rtosTaskStopFlag = false;
  rtosTaskDoneFlag = true;
}

bool configureAndAuditSensor(bool enableInterrupt)
{
  detachInterrupt(digitalPinToInterrupt(INT_PIN));

  particleSensor.setup(
      LED_BRIGHTNESS,
      SENSOR_AVERAGING,
      SENSOR_LED_MODE,
      SAMPLE_RATE_HZ,
      SENSOR_PULSE_WIDTH,
      SENSOR_ADC_RANGE);
  delay(20);

  // Masuk mode shutdown terlebih dahulu agar konfigurasi bersih
  uint8_t mode = readRegister8(REG_MODE_CONFIG);
  if (mode == 0xFF) return false;
  if (!writeRegister8(REG_MODE_CONFIG, mode | 0x80)) return false;
  delay(10);

  if (!writeRegister8(REG_INT_ENABLE_1, 0x00)) return false;
  if (!writeRegister8(REG_FIFO_CONFIG, TARGET_FIFO_CONFIG)) return false;
  if (!writeRegister8(REG_SPO2_CONFIG, TARGET_SPO2_CONFIG)) return false;
  if (!writeRegister8(REG_LED1_PA, LED_BRIGHTNESS)) return false;
  if (!writeRegister8(REG_LED2_PA, LED_BRIGHTNESS)) return false;

  resetFIFO();
  (void)readRegister8(REG_INT_STATUS_1);

  if (enableInterrupt)
  {
    if (!writeRegister8(REG_INT_ENABLE_1, TARGET_INT_ENABLE_1)) return false;
  }
  else
  {
    if (!writeRegister8(REG_INT_ENABLE_1, 0x00)) return false;
  }

  // Audit readback seluruh register SEBELUM sensor dibangunkan dari shutdown
  // (agar FIFO tetap kosong 0/32 saat Serial & OLED startup dicetak)
  regAudit.partId     = readRegister8(REG_PART_ID);
  regAudit.fifoConfig = readRegister8(REG_FIFO_CONFIG);
  regAudit.spo2Config = readRegister8(REG_SPO2_CONFIG);
  regAudit.intEnable1 = readRegister8(REG_INT_ENABLE_1);
  regAudit.led1Pa     = readRegister8(REG_LED1_PA);
  regAudit.led2Pa     = readRegister8(REG_LED2_PA);
  regAudit.modeConfig = readRegister8(REG_MODE_CONFIG);

  uint8_t expectedIntEn = enableInterrupt ? TARGET_INT_ENABLE_1 : 0x00;
  regAudit.allMatch =
      (regAudit.partId == EXPECTED_PART_ID) &&
      (regAudit.fifoConfig == TARGET_FIFO_CONFIG) &&
      (regAudit.spo2Config == TARGET_SPO2_CONFIG) &&
      (regAudit.intEnable1 == expectedIntEn) &&
      (regAudit.led1Pa == LED_BRIGHTNESS) &&
      (regAudit.led2Pa == LED_BRIGHTNESS) &&
      ((regAudit.modeConfig & 0x07) == 0x03);

  return true;
}

void stopSensorClean()
{
  detachInterrupt(digitalPinToInterrupt(INT_PIN));
  writeRegister8(REG_INT_ENABLE_1, 0x00);
  uint8_t mode = readRegister8(REG_MODE_CONFIG);
  if (mode != 0xFF)
    writeRegister8(REG_MODE_CONFIG, mode | 0x80); // Shutdown hemat daya & diam
}

// ============================================================
// SERVICE EVENT ISR -> BACA FIFO -> PUSH KE RING BUFFER RAM
// ============================================================
bool serviceOneEvent(int64_t tsISR)
{
  int64_t tsSwStart = esp_timer_get_time();

  // Catat status overflow sebelum pembacaan
  uint8_t ovfBefore = readRegister8(REG_FIFO_OVF);
  if (ovfBefore != 0xFF && ovfBefore > 0)
  {
    fifoOverflowEvents++;
    fifoOverflowCounterSum += ovfBefore;
  }

  // Snapshot FIFO pointers untuk memverifikasi akurasi pointer & margin 8 slot
  uint8_t wrBefore = readRegister8(REG_FIFO_WR_PTR) & 0x1F;
  uint8_t rdBefore = readRegister8(REG_FIFO_RD_PTR) & 0x1F;
  uint8_t unreadBefore = (uint8_t)((wrBefore - rdBefore) & 0x1F);
  // Jika WR_PTR berputar penuh 32 slot (WR == RD) saat A_FULL ISR aktif
  if (unreadBefore == 0)
    unreadBefore = FIFO_CAPACITY;
  if (unreadBefore > maxFifoUnreadObserved)
    maxFifoUnreadObserved = unreadBefore;

  uint8_t samplesToRead = FIFO_BATCH;
  uint8_t nRead = 0;

  for (uint8_t i = 0; i < samplesToRead; i++)
  {
    if (!readOneFifoSample(redBatch[nRead], irBatch[nRead]))
    {
      fifoReadFailures++;
      break;
    }
    nRead++;
  }

  // Bersihkan flag interrupt sensor agar pin INT open-drain lepas ke HIGH
  (void)readRegister8(REG_INT_STATUS_1);

  int64_t tsSwEnd = esp_timer_get_time();

  // Verifikasi kemajuan RD pointer hardware MAX30102
  uint8_t rdAfter = readRegister8(REG_FIFO_RD_PTR) & 0x1F;
  uint8_t expectedRdAfter = (uint8_t)((rdBefore + nRead) & 0x1F);
  if (rdAfter != expectedRdAfter)
    fifoPointerAdvanceErrors++;

  // Simpan jejak waktu event untuk analisis two-pass exact di akhir run
  if (recordedEvents < MAX_EVENTS)
  {
    eventTsISR[recordedEvents]       = tsISR;
    eventTsSwStart[recordedEvents]   = tsSwStart;
    eventTsSwEnd[recordedEvents]     = tsSwEnd;
    eventUnread[recordedEvents]      = unreadBefore;
    eventSamplesRead[recordedEvents] = nRead;
    recordedEvents++;
  }

  if (nRead != FIFO_BATCH)
  {
    failedServiceEvents++;
    return false;
  }

  totalSamplesAcquired += nRead;

  for (uint8_t i = 0; i < nRead; i++)
  {
    PPGSample s;
    // Rekonstruksi nominal: sampel terakhir batch = tsISR
    s.timestamp_us = tsISR - (int64_t)(nRead - 1 - i) * SAMPLE_PERIOD_US;
    s.red          = redBatch[i];
    s.ir           = irBatch[i];
    s.sampleIndex  = nextSampleIndex++;
    pushRAM(s);
  }

  servicedEvents++;
  return true;
}

void servicePendingISRs()
{
  while (true)
  {
    int64_t tsISR = 0;
    bool available = false;

    noInterrupts();
    if (isrQueueCount > 0)
    {
      tsISR = isrTimestampQueue[isrQueueRead];
      isrQueueRead = (isrQueueRead + 1) % ISR_QUEUE_SIZE;
      isrQueueCount--;
      available = true;
    }
    interrupts();

    if (!available)
      break;

    serviceOneEvent(tsISR);
  }
}

void consumeRAMBuffer(uint32_t expectedDurationMs)
{
  PPGSample sample;
  while (popRAM(sample))
  {
    // 1. Verifikasi integritas sekuens
    if (sample.sampleIndex > expectedConsumerSampleIndex)
    {
      missingSequenceSamples += (sample.sampleIndex - expectedConsumerSampleIndex);
      outOfOrderSequenceSamples++;
    }
    else if (sample.sampleIndex < expectedConsumerSampleIndex)
    {
      duplicateSequenceSamples++;
      outOfOrderSequenceSamples++;
    }
    expectedConsumerSampleIndex = sample.sampleIndex + 1;

    // 2. Analisis rekonstruksi interval nominal (2500 us)
    if (lastNomSampleTs != 0)
    {
      int64_t dt = sample.timestamp_us - lastNomSampleTs;
      if (dt <= 0) reconNomMonotonicityErr++;

      reconNomIntervals++;
      reconNomSumUs += (double)dt;
      if (dt < reconNomMinUs) reconNomMinUs = dt;
      if (dt > reconNomMaxUs) reconNomMaxUs = dt;

      if (dt != SAMPLE_PERIOD_US)
      {
        reconNomNon2500++;
        // Indeks dalam batch != 0 berarti bukan di batas antar-batch
        if ((sample.sampleIndex % FIFO_BATCH) != 0)
          reconNomWithinBatchNon2500++;
      }
    }
    lastNomSampleTs = sample.timestamp_us;

    // 3. Simpan preview raw 400 Hz & statistik kanal mentah
    if (rawPreviewCount < RAW_PREVIEW_CAP)
    {
      rawPreview[rawPreviewCount].ts_us = sample.timestamp_us;
      rawPreview[rawPreviewCount].red   = sample.red;
      rawPreview[rawPreviewCount].ir    = sample.ir;
      rawPreviewCount++;
    }

    updateChannelStats(rawRedStats, (double)sample.red, sample.sampleIndex,
                       SAMPLE_RATE_HZ, expectedDurationMs);
    updateChannelStats(rawIRStats, (double)sample.ir, sample.sampleIndex,
                       SAMPLE_RATE_HZ, expectedDurationMs);

    // 4. Filter LPF 10 Hz + desimasi 8x ke 50 Hz
    processFilteredAndDecimate(sample, expectedDurationMs);
  }
}

// ============================================================
// MODE 3: BASELINE TASK FREERTOS PERIODIK (60 ms) + OLED 5 Hz
// ============================================================
void rtosAcquisitionTask(void *pvParameters)
{
  (void)pvParameters;
  TickType_t xLastWakeTime = xTaskGetTickCount();
  const TickType_t xPeriodTicks = pdMS_TO_TICKS(RTOS_TASK_PERIOD_MS);

  while (!rtosTaskStopFlag)
  {
    vTaskDelayUntil(&xLastWakeTime, xPeriodTicks);
    if (rtosTaskStopFlag)
      break;

    // Timestamp berbasis penjadwalan task FreeRTOS saat task bangun
    const int64_t tsTaskWake = esp_timer_get_time();
    totalRtosEvents++;

    if (i2cMutex != nullptr)
      xSemaphoreTake(i2cMutex, portMAX_DELAY);

    int64_t tsSwStart = esp_timer_get_time();

    uint8_t ovfBefore = readRegister8(REG_FIFO_OVF);
    bool hadOvf = (ovfBefore != 0xFF && ovfBefore > 0);
    if (hadOvf)
    {
      fifoOverflowEvents++;
      fifoOverflowCounterSum += ovfBefore;
    }

    uint8_t wrBefore = readRegister8(REG_FIFO_WR_PTR) & 0x1F;
    uint8_t rdBefore = readRegister8(REG_FIFO_RD_PTR) & 0x1F;
    uint8_t unreadBefore = (uint8_t)((wrBefore - rdBefore) & 0x1F);
    if (unreadBefore == 0 && hadOvf)
      unreadBefore = FIFO_CAPACITY;
    if (unreadBefore > maxFifoUnreadObserved)
      maxFifoUnreadObserved = unreadBefore;

    if (hadOvf)
      writeRegister8(REG_FIFO_OVF, 0x00);

    uint8_t nRead = 0;
    for (uint8_t i = 0; i < unreadBefore; i++)
    {
      if (!readOneFifoSample(redBatch[nRead], irBatch[nRead]))
      {
        fifoReadFailures++;
        break;
      }
      nRead++;
    }

    int64_t tsSwEnd = esp_timer_get_time();

    uint8_t rdAfter = readRegister8(REG_FIFO_RD_PTR) & 0x1F;
    uint8_t expectedRdAfter = (uint8_t)((rdBefore + nRead) & 0x1F);
    if (rdAfter != expectedRdAfter)
      fifoPointerAdvanceErrors++;

    if (i2cMutex != nullptr)
      xSemaphoreGive(i2cMutex);

    if (recordedEvents < MAX_EVENTS)
    {
      eventTsISR[recordedEvents]       = tsTaskWake;
      eventTsSwStart[recordedEvents]   = tsSwStart;
      eventTsSwEnd[recordedEvents]     = tsSwEnd;
      eventUnread[recordedEvents]      = unreadBefore;
      eventSamplesRead[recordedEvents] = nRead;
      recordedEvents++;
    }

    if (nRead > 0)
    {
      totalSamplesAcquired += nRead;
      for (uint8_t i = 0; i < nRead; i++)
      {
        PPGSample s;
        s.timestamp_us = tsTaskWake - (int64_t)(nRead - 1 - i) * SAMPLE_PERIOD_US;
        s.red          = redBatch[i];
        s.ir           = irBatch[i];
        s.sampleIndex  = nextSampleIndex++;
        pushRAM(s);
      }
      servicedEvents++;
    }
    else
    {
      failedServiceEvents++;
    }
  }

  rtosTaskDoneFlag = true;
  rtosTaskHandle = nullptr;
  vTaskDelete(NULL);
}

// ============================================================
// MODE 4: BASELINE SOFTWARE POLLING KONVENSIONAL (TANPA ISR)
// ============================================================
void pollMode4Step()
{
  uint8_t ovf = readRegister8(REG_FIFO_OVF);
  bool hadOvf = (ovf != 0xFF && ovf > 0);
  if (hadOvf)
  {
    fifoOverflowEvents++;
    fifoOverflowCounterSum += ovf;
  }

  uint8_t unread = fifoUnreadCount();
  if (unread == 0 && hadOvf)
  {
    // Wrap-around 32 slot FIFO penuh (WR_PTR == RD_PTR dengan OVF > 0)
    unread = FIFO_CAPACITY;
  }
  if (unread > maxFifoUnreadObserved)
    maxFifoUnreadObserved = unread;

  if (unread == 0)
    return;

  if (hadOvf)
  {
    // Reset OVF counter setelah ditangani agar tidak dihitung berulang kali
    writeRegister8(REG_FIFO_OVF, 0x00);
  }

  pollReadCycles++;

  for (uint8_t i = 0; i < unread; i++)
  {
    uint32_t red = 0, ir = 0;
    if (!readOneFifoSample(red, ir))
    {
      fifoReadFailures++;
      break;
    }

    // Metode polling konvensional mencatat timestamp SETELAH pembacaan I2C selesai
    int64_t tPoll = esp_timer_get_time();

    if (pollHavePrevTs)
    {
      int64_t dt = tPoll - pollPrevTs;
      pollIntervals++;
      if (dt < pollMinUs) pollMinUs = dt;
      if (dt > pollMaxUs) pollMaxUs = dt;

      double x = (double)dt;
      double d1 = x - pollMeanUs;
      pollMeanUs += d1 / (double)pollIntervals;
      double d2 = x - pollMeanUs;
      pollM2Us += d1 * d2;

      if (llabs(dt - SAMPLE_PERIOD_US) > 250LL)
        pollOutOf10PctCount++;
      if (llabs(dt - SAMPLE_PERIOD_US) > 1000LL)
        pollOver1MsJitterCount++;
    }
    pollPrevTs = tPoll;
    pollHavePrevTs = true;

    PPGSample s;
    s.timestamp_us = tPoll;
    s.red          = red;
    s.ir           = ir;
    s.sampleIndex  = nextSampleIndex++;

    totalSamplesAcquired++;
    if (pushRAM(s))
      consumeRAMBuffer(POLL_TEST_DURATION_MS);
  }
}

// ============================================================
// MULAI & SELESAIKAN PENGUJIAN
// ============================================================
void startMode(TestMode mode)
{
  activeMode = mode;
  resetAllRunState();

  bool useISR = (mode == MODE_1_ISR_SILENT || mode == MODE_2_ISR_OLED_STRESS);

  Serial.println();
  Serial.println("============================================================");
  if (mode == MODE_1_ISR_SILENT)
    Serial.println("[START] MODE 1: Deterministik ISR Hardware Timestamping + FIFO (30s, Silent)");
  else if (mode == MODE_2_ISR_OLED_STRESS)
    Serial.println("[START] MODE 2: Stress-Test ISR + FIFO + Concurrent 5 Hz OLED I2C (30s)");
  else if (mode == MODE_3_FREERTOS_TASK)
    Serial.println("[START] MODE 3: Baseline Task FreeRTOS Periodik (60 ms) + 5 Hz OLED (30s)");
  else
    Serial.println("[START] MODE 4: Baseline Konvensional Software Polling + 5 Hz OLED (30s)");
  Serial.println("============================================================");

  if (!configureAndAuditSensor(useISR))
  {
    Serial.println("[ERROR] Gagal mengkonfigurasi MAX30102!");
    runState = STATE_MENU_IDLE;
    return;
  }

  Serial.print("Part ID MAX30102        : 0x"); Serial.println(regAudit.partId, HEX);
  Serial.print("REG_FIFO_CONFIG (0x08)  : 0x"); Serial.print(regAudit.fifoConfig, HEX);
  Serial.print(" (A_FULL="); Serial.print(regAudit.fifoConfig & 0x0F);
  Serial.print(" -> trig="); Serial.print(FIFO_CAPACITY - (regAudit.fifoConfig & 0x0F));
  Serial.println(" sampel)");
  Serial.print("REG_SPO2_CONFIG (0x0A)  : 0x"); Serial.println(regAudit.spo2Config, HEX);
  Serial.print("REG_INT_ENABLE_1 (0x02) : 0x"); Serial.println(regAudit.intEnable1, HEX);
  Serial.print("LED PA (Red / IR)       : "); Serial.print(regAudit.led1Pa);
  Serial.print(" / "); Serial.println(regAudit.led2Pa);
  Serial.print("Register Audit          : ");
  Serial.println(regAudit.allMatch ? "PASS (Sesuai Spesifikasi)" : "WARNING (Cek Nilai Register)");
  Serial.print("SSD1306 OLED (0x3C)     : ");
  Serial.println(oledReady ? "TERDETEKSI" : "TIDAK TERDETEKSI");

  if (mode == MODE_1_ISR_SILENT)
  {
    updateOledStatus("RM1 MODE 1: SILENT", "ISR+FIFO Running...",
                     "30s No-I2C Contention", "Jgn sentuh serial...");
    Serial.println("Serial logging selama akuisisi: OFF (Zero-Interference Window)");
  }
  else if (mode == MODE_2_ISR_OLED_STRESS)
  {
    updateOledStatus("RM1 MODE 2: STRESS", "ISR+FIFO + OLED 5Hz",
                     "Testing I2C Contention", "Collecting 30s...");
    Serial.println("Serial logging selama akuisisi: OFF | OLED 5 Hz I2C Stress: ON");
  }
  else if (mode == MODE_3_FREERTOS_TASK)
  {
    updateOledStatus("RM1 MODE 3: RTOS", "Task 60ms + OLED 5Hz",
                     "vTaskDelayUntil Test", "Collecting 30s...");
    Serial.println("Serial logging selama akuisisi: OFF | FreeRTOS Periodic Task 60 ms + OLED 5 Hz: ON");
  }
  else
  {
    updateOledStatus("RM1 MODE 4: POLLING", "No ISR + OLED 5Hz",
                     "Baseline Comparison", "Collecting 30s...");
    Serial.println("Serial logging selama akuisisi: OFF | Software Polling + OLED 5 Hz: ON");
  }

  Serial.flush();

  // Persiapan terakhir SAAT SENSOR MASIH SHUTDOWN (pola E4.5 / E7.1)
  noInterrupts();
  isrQueueWrite = 0;
  isrQueueRead = 0;
  isrQueueCount = 0;
  totalIsrEvents = 0;
  isrQueueOverflow = 0;
  interrupts();

  resetFIFO();
  (void)readRegister8(REG_INT_STATUS_1);

  if (useISR)
  {
    attachInterrupt(digitalPinToInterrupt(INT_PIN), max30102ISR, FALLING);
    writeRegister8(REG_INT_ENABLE_1, TARGET_INT_ENABLE_1);
    (void)readRegister8(REG_INT_STATUS_1);
    resetFIFO();
  }
  else
  {
    writeRegister8(REG_INT_ENABLE_1, 0x00);
    (void)readRegister8(REG_INT_STATUS_1);
    resetFIFO();
  }

  // Operasi TERAKHIR sebelum akuisisi: bangunkan MAX30102 dari shutdown (clear bit 7)
  uint8_t modeWake = readRegister8(REG_MODE_CONFIG);
  modeWake &= (uint8_t)~0x80;
  writeRegister8(REG_MODE_CONFIG, modeWake);

  runStartMs = millis();
  lastOledRefreshMs = runStartMs;
  runState = STATE_RUNNING;

  if (mode == MODE_3_FREERTOS_TASK)
  {
    rtosTaskStopFlag = false;
    rtosTaskDoneFlag = false;
    // Prioritas 1 di Core 1 (berbagi core & bus I2C dengan loop OLED 5 Hz)
    xTaskCreatePinnedToCore(
        rtosAcquisitionTask,
        "RM1_RTOS_60ms",
        4096,
        nullptr,
        1,
        &rtosTaskHandle,
        1);
  }
}

void finalizeRun()
{
  runEndMs = millis();

  if (activeMode == MODE_1_ISR_SILENT || activeMode == MODE_2_ISR_OLED_STRESS)
  {
    detachInterrupt(digitalPinToInterrupt(INT_PIN));
    writeRegister8(REG_INT_ENABLE_1, 0x00);
    servicePendingISRs();
    consumeRAMBuffer(ISR_TEST_DURATION_MS);
  }
  else if (activeMode == MODE_3_FREERTOS_TASK)
  {
    rtosTaskStopFlag = true;
    uint32_t waitStart = millis();
    while (!rtosTaskDoneFlag && (millis() - waitStart < 500UL))
    {
      delay(5);
    }
    consumeRAMBuffer(RTOS_TEST_DURATION_MS);
  }

  uint8_t ovfFinal = readRegister8(REG_FIFO_OVF);
  if (ovfFinal != 0xFF && ovfFinal > 0 && fifoOverflowEvents == 0)
  {
    fifoOverflowEvents++;
    fifoOverflowCounterSum += ovfFinal;
  }

  stopSensorClean();
  runState = STATE_DONE;

  // Hitung ringkasan & cetak laporan lengkap
  ModeSummary s;
  s.valid          = true;
  s.modeId         = (uint8_t)activeMode;
  s.durationMs     = runEndMs - runStartMs;
  s.totalSamples   = totalSamplesAcquired;
  s.fifoOverflow   = fifoOverflowEvents;
  s.ramOverflow    = ramOverflowSamples;
  s.maxFifoUnread  = maxFifoUnreadObserved;

  // Hitung statistik IR PPG mentah & desimasi
  s.irMeanDc       = rawIRStats.mean;
  s.irAcRms        = getStdDev(rawIRStats);
  s.irAcDcPct      = (fabs(s.irMeanDc) > 1e-9) ? (s.irAcRms / s.irMeanDc) * 100.0 : 0.0;
  s.irDiffNoiseRaw = getDiffNoiseRms(rawIRStats);
  s.irDiffNoiseDecim50 = getDiffNoiseRms(decimIRStats);
  double lpfDiffNoise = getDiffNoiseRms(lpfIRStats);
  if (s.irDiffNoiseRaw > 1e-9 && lpfDiffNoise > 1e-9)
    s.irLpfAttenuationDb = 20.0 * log10(s.irDiffNoiseRaw / lpfDiffNoise);

  char l2[32], l3[32], l4[32];

  if (activeMode == MODE_4_POLLING_BASELINE)
  {
    s.isrOrPollEvents = pollReadCycles;
    uint64_t totExpectedPoll = totalSamplesAcquired + fifoOverflowCounterSum;
    s.sampleLossPct   = (totExpectedPoll > 0)
                          ? ((double)fifoOverflowCounterSum / (double)totExpectedPoll) * 100.0
                          : 0.0;
    s.meanIntervalUs  = pollMeanUs;
    s.actualFsHz      = (pollMeanUs > 1e-9) ? (1e6 / pollMeanUs) : 0.0;
    s.staticSkewUs    = pollMeanUs - (double)SAMPLE_PERIOD_US;
    s.oscDevPct       = ((s.actualFsHz - 400.0) / 400.0) * 100.0;
    s.jitterPPUs      = (pollIntervals > 0) ? (double)(pollMaxUs - pollMinUs) : 0.0;
    s.stdDevUs        = (pollIntervals > 1) ? sqrt(pollM2Us / (double)(pollIntervals - 1)) : 0.0;
    s.cvPct           = (pollMeanUs > 1e-9) ? (s.stdDevUs / pollMeanUs) * 100.0 : 0.0;
    s.swJitterPPUs    = s.jitterPPUs;
    s.swStdDevUs      = s.stdDevUs;
    s.swCvPct         = s.cvPct;
    s.stdPass         = (s.jitterPPUs < 25.0) &&
                        (s.stdDevUs <= STD_HRV_SIGMA_MAX_US) &&
                        (s.cvPct < STD_INSTRUMENT_CV_MAX_PCT) &&
                        (s.sampleLossPct == 0.0);
    lastSummary = s;
    modeSummaries[4] = s;
    printFullReport(s);
    snprintf(l2, sizeof(l2), "Jpp: %.2f ms", s.jitterPPUs / 1000.0);
    snprintf(l3, sizeof(l3), "Std: %.1f us", s.stdDevUs);
    snprintf(l4, sizeof(l4), "Samples: %lu", (unsigned long)s.totalSamples);
    updateOledStatus("MODE 4 DONE", l2, l3, l4);
    return;
  }

  // MODE 1, MODE 2 (ISR) & MODE 3 (FREERTOS TASK 60 ms): TWO-PASS EXACT STATISTIK
  bool isRtosMode = (activeMode == MODE_3_FREERTOS_TASK);
  if (isRtosMode)
  {
    s.isrOrPollEvents = totalRtosEvents;
    uint64_t totExpectedRtos = totalSamplesAcquired + fifoOverflowCounterSum;
    s.sampleLossPct = (totExpectedRtos > 0)
                        ? ((double)fifoOverflowCounterSum / (double)totExpectedRtos) * 100.0
                        : 0.0;
  }
  else
  {
    s.isrOrPollEvents = totalIsrEvents;
    uint64_t expectedFromISR = (uint64_t)totalIsrEvents * FIFO_BATCH;
    int64_t missing = (int64_t)expectedFromISR - (int64_t)totalSamplesAcquired;
    if (missing < 0) missing = 0;
    s.sampleLossPct = (expectedFromISR > 0)
                        ? ((double)missing / (double)expectedFromISR) * 100.0
                        : 0.0;
  }

  if (recordedEvents > 2)
  {
    uint16_t nInt = recordedEvents - 1;

    // Pass 1: Mean delta Event (ISR/Task) & SW End + latency + I2C duration
    double sumIsrDt = 0.0, sumSwEndDt = 0.0;
    double sumLat = 0.0, sumI2c = 0.0;
    int64_t minIsrDt = INT64_MAX, maxIsrDt = 0;
    int64_t minSwDt  = INT64_MAX, maxSwDt  = 0;

    for (uint16_t k = 0; k < recordedEvents; k++)
    {
      sumLat += (double)(eventTsSwStart[k] - eventTsISR[k]);
      sumI2c += (double)(eventTsSwEnd[k] - eventTsSwStart[k]);

      if (k > 0)
      {
        int64_t dtIsr = eventTsISR[k] - eventTsISR[k - 1];
        int64_t dtSw  = eventTsSwEnd[k] - eventTsSwEnd[k - 1];

        sumIsrDt += (double)dtIsr;
        sumSwEndDt += (double)dtSw;

        if (dtIsr < minIsrDt) minIsrDt = dtIsr;
        if (dtIsr > maxIsrDt) maxIsrDt = dtIsr;
        if (dtSw < minSwDt) minSwDt = dtSw;
        if (dtSw > maxSwDt) maxSwDt = dtSw;
      }
    }

    double meanIsrDt   = sumIsrDt / (double)nInt;
    double meanSwEndDt = sumSwEndDt / (double)nInt;
    s.meanServiceLatUs = sumLat / (double)recordedEvents;
    s.meanI2cReadUs    = sumI2c / (double)recordedEvents;

    // Pass 2: True Dynamic Jitter (centered around meanIsrDt) & Allan Deviation
    double sumSqDynIsr = 0.0, sumSqDynSw = 0.0, sumSqAllan = 0.0;
    int64_t prevIsrDt = 0;

    for (uint16_t k = 1; k < recordedEvents; k++)
    {
      int64_t dtIsr = eventTsISR[k] - eventTsISR[k - 1];
      int64_t dtSw  = eventTsSwEnd[k] - eventTsSwEnd[k - 1];

      double dynIsr = (double)dtIsr - meanIsrDt;
      double dynSw  = (double)dtSw  - meanSwEndDt;
      sumSqDynIsr += dynIsr * dynIsr;
      sumSqDynSw  += dynSw  * dynSw;

      if (k > 1)
      {
        double diffAdj = (double)(dtIsr - prevIsrDt);
        sumSqAllan += diffAdj * diffAdj;
      }
      prevIsrDt = dtIsr;
    }

    s.meanIntervalUs = meanIsrDt;
    if (isRtosMode)
    {
      double spanUs = (double)(eventTsISR[recordedEvents - 1] - eventTsISR[0]);
      uint64_t samplesInSpan = 0;
      for (uint16_t k = 1; k < recordedEvents; k++)
        samplesInSpan += eventSamplesRead[k];
      s.actualFsHz = (spanUs > 1e-3) ? ((double)samplesInSpan * 1e6 / spanUs) : 0.0;
    }
    else
    {
      double tsActual = meanIsrDt / (double)FIFO_BATCH;
      s.actualFsHz    = 1e6 / tsActual;
    }
    s.staticSkewUs   = meanIsrDt - (double)EXPECTED_EVENT_US;
    s.oscDevPct      = ((s.actualFsHz - (double)SAMPLE_RATE_HZ) / (double)SAMPLE_RATE_HZ) * 100.0;
    s.jitterPPUs     = (double)(maxIsrDt - minIsrDt);
    s.stdDevUs       = (nInt > 1) ? sqrt(sumSqDynIsr / (double)(nInt - 1)) : 0.0;
    s.allanDevUs     = (nInt > 1) ? sqrt(sumSqAllan / (2.0 * (double)(nInt - 1))) : 0.0;
    s.cvPct          = (s.stdDevUs / meanIsrDt) * 100.0;

    s.swJitterPPUs   = (double)(maxSwDt - minSwDt);
    s.swStdDevUs     = (nInt > 1) ? sqrt(sumSqDynSw / (double)(nInt - 1)) : 0.0;
    s.swCvPct        = (s.swStdDevUs / meanSwEndDt) * 100.0;

    bool pass1pct  = (s.jitterPPUs < STD_SAMPLING_1PCT_BATCH_US);
    bool passHrv   = (s.stdDevUs <= STD_HRV_SIGMA_MAX_US);
    bool passCv    = (s.cvPct < STD_INSTRUMENT_CV_MAX_PCT);
    bool passOsc   = (fabs(s.oscDevPct) <= STD_MAX30102_RC_TOL_PCT);
    s.stdPass      = pass1pct && passHrv && passCv && passOsc && (s.sampleLossPct == 0.0);
  }

  lastSummary = s;
  modeSummaries[s.modeId] = s;
  printFullReport(s);

  const char *hdr = (s.modeId == 1) ? "MODE 1 SELESAI" :
                    (s.modeId == 2) ? "MODE 2 SELESAI" : "MODE 3 SELESAI";
  snprintf(l2, sizeof(l2), "Jpp: %.1f us", s.jitterPPUs);
  snprintf(l3, sizeof(l3), "Std: %.2f us", s.stdDevUs);
  snprintf(l4, sizeof(l4), "Loss:%.2f%% %s", s.sampleLossPct, s.stdPass ? "PASS" : "FAIL");
  updateOledStatus(hdr, l2, l3, l4);
}

// ============================================================
// CETAK LAPORAN KOMPREHENSIF RM1 & TABEL BAB 4
// ============================================================
void printFullReport(const ModeSummary &s)
{
  Serial.println();
  Serial.println("============================================================");
  Serial.print("LAPORAN EVALUASI RM1 - ");
  if (s.modeId == 1) Serial.println("MODE 1 (ISR + FIFO SILENT 30s)");
  else if (s.modeId == 2) Serial.println("MODE 2 (ISR + FIFO + OLED 5Hz STRESS 30s)");
  else if (s.modeId == 3) Serial.println("MODE 3 (FREERTOS TASK 60ms + OLED 5Hz 30s)");
  else Serial.println("MODE 4 (SOFTWARE POLLING BASELINE + OLED 5Hz 30s)");
  Serial.println("============================================================");

  // 1. AUDIT REGISTER HARDWARE
  Serial.println("\n[1. KONFIGURASI REGISTER FIFO & HARDWARE MAX30102]");
  Serial.print("Part ID                     : 0x"); Serial.println(regAudit.partId, HEX);
  Serial.print("REG_FIFO_CONFIG (0x08)      : 0x"); Serial.print(regAudit.fifoConfig, HEX);
  Serial.print(" (A_FULL="); Serial.print(regAudit.fifoConfig & 0x0F);
  Serial.print(", Trigger="); Serial.print(FIFO_BATCH);
  Serial.print("/32, Margin="); Serial.print(FIFO_SAFETY_MARGIN);
  Serial.println(" slot = 20 ms)");
  Serial.print("REG_SPO2_CONFIG (0x0A)      : 0x"); Serial.print(regAudit.spo2Config, HEX);
  Serial.println(" (400 Hz, 411 us 18-bit, 4096 nA)");
  Serial.print("REG_INT_ENABLE_1 (0x02)     : 0x"); Serial.println(regAudit.intEnable1, HEX);
  Serial.print("Register Readback Status    : "); Serial.println(regAudit.allMatch ? "PASS" : "FAIL");
  Serial.print("Max Unread FIFO Observed    : "); Serial.print(maxFifoUnreadObserved);
  Serial.println(" / 32 slot");
  Serial.print("FIFO Pointer Advance Errors : "); Serial.println(fifoPointerAdvanceErrors);
  Serial.print("FIFO Overflow Events / OVF  : "); Serial.print(fifoOverflowEvents);
  Serial.print(" / "); Serial.println(fifoOverflowCounterSum);
  if (s.modeId != 1)
  {
    Serial.print("OLED 5 Hz Refreshes         : "); Serial.println(oledRefreshCount);
  }

  // 2. ANALISIS TIMING & JITTER (SEPARASI CLOCK SKEW VS TRUE DYNAMIC JITTER)
  if (s.modeId == 1 || s.modeId == 2 || s.modeId == 3)
  {
    bool isRtosMode = (s.modeId == 3);
    uint16_t nInt = (recordedEvents > 1) ? (recordedEvents - 1) : 0;
    int64_t minIsrDt = INT64_MAX, maxIsrDt = 0;
    int64_t minRawJit = INT64_MAX, maxRawJit = INT64_MIN, maxAbsRawJit = 0;
    double minDynJit = 1e12, maxDynJit = -1e12, sumAbsDyn = 0.0, maxAbsDyn = 0.0;
    int64_t minLat = INT64_MAX, maxLat = 0;
    int64_t minI2c = INT64_MAX, maxI2c = 0;
    int64_t minSwDt = INT64_MAX, maxSwDt = 0;
    uint32_t monoErrors = 0;

    for (uint16_t k = 0; k < recordedEvents; k++)
    {
      int64_t lat = eventTsSwStart[k] - eventTsISR[k];
      int64_t i2c = eventTsSwEnd[k] - eventTsSwStart[k];
      if (lat < minLat) minLat = lat;
      if (lat > maxLat) maxLat = lat;
      if (i2c < minI2c) minI2c = i2c;
      if (i2c > maxI2c) maxI2c = i2c;

      if (k > 0)
      {
        int64_t dt = eventTsISR[k] - eventTsISR[k - 1];
        int64_t dtSw = eventTsSwEnd[k] - eventTsSwEnd[k - 1];
        if (dt <= 0) monoErrors++;
        if (dt < minIsrDt) minIsrDt = dt;
        if (dt > maxIsrDt) maxIsrDt = dt;
        if (dtSw < minSwDt) minSwDt = dtSw;
        if (dtSw > maxSwDt) maxSwDt = dtSw;

        int64_t rawJ = dt - EXPECTED_EVENT_US;
        if (rawJ < minRawJit) minRawJit = rawJ;
        if (rawJ > maxRawJit) maxRawJit = rawJ;
        if (llabs(rawJ) > maxAbsRawJit) maxAbsRawJit = llabs(rawJ);

        double dynJ = (double)dt - s.meanIntervalUs;
        if (dynJ < minDynJit) minDynJit = dynJ;
        if (dynJ > maxDynJit) maxDynJit = dynJ;
        sumAbsDyn += fabs(dynJ);
        if (fabs(dynJ) > maxAbsDyn) maxAbsDyn = fabs(dynJ);
      }
    }

    double madDyn = (nInt > 0) ? (sumAbsDyn / (double)nInt) : 0.0;
    double meanTsActual = (s.actualFsHz > 1e-9) ? (1e6 / s.actualFsHz) : (s.meanIntervalUs / (double)FIFO_BATCH);
    bool hasIsrData = (recordedEvents > 2 && totalSamplesAcquired > 0);

    Serial.println(isRtosMode ? "\n[2. DEKOMPOSISI WAKTU TASK FREERTOS PERIODIK (60 ms)]"
                              : "\n[2. DEKOMPOSISI WAKTU ISR HARDWARE TIMESTAMPING]");
    Serial.print("Durasi Uji Aktual           : "); Serial.print(s.durationMs); Serial.println(" ms");
    Serial.print(isRtosMode ? "Total Siklus Task / Tercatat: " : "Total Event ISR / Tercatat  : ");
    Serial.print(isRtosMode ? totalRtosEvents : totalIsrEvents);
    Serial.print(" / "); Serial.print(recordedEvents);
    Serial.print(" (Interval: "); Serial.print(nInt); Serial.println(")");
    Serial.print("Error Monotonisitas Waktu   : "); Serial.println(monoErrors);
    Serial.print("Interval Min / Max          : "); Serial.print((long long)(nInt > 0 ? minIsrDt : 0LL));
    Serial.print(" / "); Serial.print((long long)(nInt > 0 ? maxIsrDt : 0LL)); Serial.println(" us");
    Serial.print("Mean Interval Batch         : "); Serial.print(s.meanIntervalUs, 4); Serial.println(" us");
    Serial.print("Mean Periode per Sampel     : "); Serial.print(meanTsActual, 4); Serial.println(" us (Nominal: 2500.0000 us)");
    Serial.print("Frekuensi Sampling Aktual   : "); Serial.print(s.actualFsHz, 4); Serial.println(" Hz (Target: 400.0000 Hz)");
    Serial.print("Static Clock Skew (RC Chip) : "); Serial.print(s.staticSkewUs, 4);
    Serial.print(" us ("); Serial.print(s.oscDevPct, 4); Serial.println(" %)");
    Serial.print("Raw Offset vs 60ms [Min/Max]: ["); Serial.print((long long)(nInt > 0 ? minRawJit : 0LL));
    Serial.print(", "); Serial.print((long long)(nInt > 0 ? maxRawJit : 0LL)); Serial.println("] us");

    Serial.println("\n[3. TRUE DYNAMIC JITTER (BEBAS STATIC CLOCK SKEW)]");
    Serial.print("Dynamic Jitter [Min / Max]  : ["); Serial.print(nInt > 0 ? minDynJit : 0.0, 3);
    Serial.print(", "); Serial.print(nInt > 0 ? maxDynJit : 0.0, 3); Serial.println("] us");
    Serial.print("Jitter Peak-to-Peak (Batch) : "); Serial.print(s.jitterPPUs, 3); Serial.println(" us");
    Serial.print("Jitter Peak-to-Peak (/Sampl): "); Serial.print(s.jitterPPUs / (double)FIFO_BATCH, 4); Serial.println(" us");
    Serial.print("Standar Deviasi (Sigma_t)   : "); Serial.print(s.stdDevUs, 4); Serial.println(" us");
    Serial.print("Mean Abs Dynamic Jitter     : "); Serial.print(madDyn, 4); Serial.println(" us");
    Serial.print("Max Abs Dynamic Jitter      : "); Serial.print(maxAbsDyn, 3); Serial.println(" us");
    Serial.print("Allan Deviation (tau=60ms)  : "); Serial.print(s.allanDevUs, 4); Serial.println(" us");
    Serial.print("Koefisien Variasi (CV_t)    : "); Serial.print(s.cvPct, 6); Serial.println(" %");

    Serial.println("\n[4. PEMBANDING INTERNAL: HARDWARE ISR (T_ISR) VS SOFTWARE POST-I2C (T_SW_end)]");
    Serial.print("Latensi ISR -> Service Loop : Mean="); Serial.print(s.meanServiceLatUs, 2);
    Serial.print(" us | Min="); Serial.print((long long)(recordedEvents > 0 ? minLat : 0LL));
    Serial.print(" us | Max="); Serial.print((long long)(recordedEvents > 0 ? maxLat : 0LL)); Serial.println(" us");
    Serial.print("Durasi Burst Read 24 Sampel : Mean="); Serial.print(s.meanI2cReadUs, 2);
    Serial.print(" us | Min="); Serial.print((long long)(recordedEvents > 0 ? minI2c : 0LL));
    Serial.print(" us | Max="); Serial.print((long long)(recordedEvents > 0 ? maxI2c : 0LL)); Serial.println(" us");
    Serial.print("SW Post-I2C Jitter P-P      : "); Serial.print(s.swJitterPPUs, 2);
    Serial.print(" us (vs ISR: "); Serial.print(s.jitterPPUs, 2); Serial.println(" us)");
    Serial.print("SW Post-I2C Std Dev         : "); Serial.print(s.swStdDevUs, 2);
    Serial.print(" us (vs ISR: "); Serial.print(s.stdDevUs, 2); Serial.println(" us)");
    if (s.jitterPPUs > 0.0 && s.swJitterPPUs > s.jitterPPUs)
    {
      double redPct = ((s.swJitterPPUs - s.jitterPPUs) / s.swJitterPPUs) * 100.0;
      Serial.print("Reduksi Jitter P-P oleh ISR : "); Serial.print(redPct, 2); Serial.println(" %");
    }

    // 5. EVALUASI STANDAR ALAT MEDIS & BIOMEDIS
    bool pass1pct = hasIsrData && (s.jitterPPUs < STD_SAMPLING_1PCT_BATCH_US);
    bool passHrv  = hasIsrData && (s.stdDevUs <= STD_HRV_SIGMA_MAX_US);
    bool passCv   = hasIsrData && (s.cvPct < STD_INSTRUMENT_CV_MAX_PCT);
    bool passOsc  = hasIsrData && (fabs(s.oscDevPct) <= STD_MAX30102_RC_TOL_PCT);

    Serial.println("\n[5. KEPATUHAN TERHADAP STANDAR JITTER ALAT MEDIS]");
    Serial.print("1) Konsistensi <1% Ts (<600 us/batch)  : "); Serial.print(s.jitterPPUs, 2);
    Serial.print(" us -> "); Serial.println(pass1pct ? "PASS" : "FAIL");
    Serial.print("2) Morfologi/HRV/PRV (sigma <= 1000 us): "); Serial.print(s.stdDevUs, 2);
    Serial.print(" us -> "); Serial.println(passHrv ? "PASS" : "FAIL");
    Serial.print("3) Instrumen Deterministik (CV < 0.1%) : "); Serial.print(s.cvPct, 6);
    Serial.print(" % -> "); Serial.println(passCv ? "PASS" : "FAIL");
    Serial.print("4) Toleransi RC MAX30102 (|df| <=1.53%): "); Serial.print(fabs(s.oscDevPct), 4);
    Serial.print(" % -> "); Serial.println(passOsc ? "PASS" : "FAIL");

    // 6. LOSSLESS ACCOUNTING & REKONSTRUKSI TIMESTAMP PER-SAMPEL
    uint64_t expectedFromEvent = isRtosMode
                                   ? ((uint64_t)totalSamplesAcquired + (uint64_t)fifoOverflowCounterSum)
                                   : ((uint64_t)totalIsrEvents * FIFO_BATCH);
    int64_t accDiff = (int64_t)expectedFromEvent - (int64_t)totalSamplesAcquired;

    Serial.println("\n[6. INTEGRITAS SEKUENS, LOSSLESS ACCOUNTING & REKONSTRUKSI TIMESTAMP]");
    Serial.print(isRtosMode ? "Expected (Acq + OVF)        : " : "Expected (ISR x 24)         : ");
    Serial.println((unsigned long long)expectedFromEvent);
    Serial.print("Acquired / Stored / Consumed: ");
    Serial.print(totalSamplesAcquired); Serial.print(" / ");
    Serial.print(totalSamplesStored); Serial.print(" / ");
    Serial.println(totalSamplesConsumed);
    Serial.print("Accounting Diff / Loss Rate : "); Serial.print((long long)accDiff);
    Serial.print(" / "); Serial.print(s.sampleLossPct, 6); Serial.println(" %");
    Serial.print("Missing / Dup / OutOfOrder  : ");
    Serial.print(missingSequenceSamples); Serial.print(" / ");
    Serial.print(duplicateSequenceSamples); Serial.print(" / ");
    Serial.println(outOfOrderSequenceSamples);
    Serial.print("RAM Max Occupancy / Overflow: "); Serial.print(ringMaxCount);
    Serial.print(" / "); Serial.print(RAM_BUFFER_SIZE);
    Serial.print(" (Ovf="); Serial.print(ramOverflowSamples); Serial.println(")");

    // Evaluasi Rekonstruksi Nominal (2500 us) vs Terkalibrasi Drift (Ts_aktual)
    double meanReconNom = (reconNomIntervals > 0) ? (reconNomSumUs / (double)reconNomIntervals) : 0.0;
    Serial.print("Rekonstruksi Nominal (2500us): Mean="); Serial.print(meanReconNom, 4);
    Serial.print(" us | Min="); Serial.print((long long)(reconNomIntervals > 0 ? reconNomMinUs : 0LL));
    Serial.print(" us | Max="); Serial.print((long long)(reconNomIntervals > 0 ? reconNomMaxUs : 0LL));
    Serial.print(" us | Intra-Batch Err="); Serial.println((unsigned long long)reconNomWithinBatchNon2500);

    // Hitung RMSE rekonstruksi pada batas batch: Nominal (2500 us) vs Terkalibrasi (meanTsActual)
    if (!isRtosMode && recordedEvents > 1)
    {
      double sqErrNom = 0.0, sqErrCal = 0.0;
      int64_t minStepNom = INT64_MAX, maxStepNom = INT64_MIN;
      double minStepCal = 1e9, maxStepCal = -1e9;
      uint16_t nBnd = recordedEvents - 1;

      for (uint16_t k = 1; k < recordedEvents; k++)
      {
        int64_t dt = eventTsISR[k] - eventTsISR[k - 1];
        double stepNom = (double)(dt - 23LL * SAMPLE_PERIOD_US);
        double stepCal = (double)dt - 23.0 * meanTsActual;

        if ((int64_t)stepNom < minStepNom) minStepNom = (int64_t)stepNom;
        if ((int64_t)stepNom > maxStepNom) maxStepNom = (int64_t)stepNom;
        if (stepCal < minStepCal) minStepCal = stepCal;
        if (stepCal > maxStepCal) maxStepCal = stepCal;

        double eNom = stepNom - (double)SAMPLE_PERIOD_US;
        double eCal = stepCal - meanTsActual;
        sqErrNom += eNom * eNom;
        sqErrCal += eCal * eCal;
      }

      double rmseNom = sqrt(sqErrNom / (double)nBnd);
      double rmseCal = sqrt(sqErrCal / (double)nBnd);
      Serial.print("Langkah Batas Batch (Nom)   : ["); Serial.print((long long)minStepNom);
      Serial.print(", "); Serial.print((long long)maxStepNom);
      Serial.print("] us | RMSE vs 2500us = "); Serial.print(rmseNom, 3); Serial.println(" us");
      Serial.print("Langkah Batas Batch (Drift) : ["); Serial.print(minStepCal, 2);
      Serial.print(", "); Serial.print(maxStepCal, 2);
      Serial.print("] us | RMSE vs Ts_akt = "); Serial.print(rmseCal, 3); Serial.println(" us");
    }
  }
  else
  {
    Serial.println("\n[2. HASIL BENCHMARK SOFTWARE POLLING KONVENSIONAL (MODE 4)]");
    Serial.print("Durasi Uji Aktual           : "); Serial.print(s.durationMs); Serial.println(" ms");
    Serial.print("Polling Read Cycles         : "); Serial.println(pollReadCycles);
    Serial.print("Total Sampel Terbaca        : "); Serial.println((unsigned long long)s.totalSamples);
    Serial.print("Interval Min / Max          : "); Serial.print((long long)(pollIntervals > 0 ? pollMinUs : 0LL));
    Serial.print(" / "); Serial.print((long long)(pollIntervals > 0 ? pollMaxUs : 0LL)); Serial.println(" us");
    Serial.print("Mean Interval Polling       : "); Serial.print(s.meanIntervalUs, 2); Serial.println(" us");
    Serial.print("Jitter Peak-to-Peak (P-P)   : "); Serial.print(s.jitterPPUs, 2);
    Serial.print(" us ("); Serial.print(s.jitterPPUs / 1000.0, 3); Serial.println(" ms)");
    Serial.print("Standar Deviasi (Sigma_t)   : "); Serial.print(s.stdDevUs, 2);
    Serial.print(" us ("); Serial.print(s.stdDevUs / 1000.0, 3); Serial.println(" ms)");
    Serial.print("Koefisien Variasi (CV_t)    : "); Serial.print(s.cvPct, 4); Serial.println(" %");
    Serial.print("Interval di Luar 2500+-250us: "); Serial.print((unsigned long long)pollOutOf10PctCount);
    Serial.print(" / "); Serial.println((unsigned long long)pollIntervals);
    Serial.print("Interval Jitter > 1.000 us  : "); Serial.println((unsigned long long)pollOver1MsJitterCount);
  }

  // 7. AKURASI EKSTRAKSI SINYAL PPG MENTAH (400 Hz) & DESIMASI ANTI-ALIASING (50 Hz)
  Serial.println("\n[7. AKURASI EKSTRAKSI RAW DATA PPG & DESIMASI 400 Hz -> 50 Hz]");
  auto printChan = [](const char *label, const ChannelStats &raw,
                      const ChannelStats &decim, uint64_t hfN, double hfSq)
  {
    Serial.print("--- Kanal "); Serial.print(label); Serial.println(" ---");
    if (raw.count == 0)
    {
      Serial.println("  [TIDAK ADA SAMPEL DITERIMA - CEK STATUS FIFO / INT]");
      return;
    }

    double rawStd = getStdDev(raw);
    double rawMean = raw.mean;
    double rawAcDc = (fabs(rawMean) > 1e-9) ? (rawStd / rawMean) * 100.0 : 0.0;
    double rawUtil = (raw.maxVal <= (double)ADC_FULL_SCALE)
                       ? (raw.maxVal / (double)ADC_FULL_SCALE) * 100.0
                       : 100.0;
    double rawFirst = (raw.first2sCount > 0) ? (raw.first2sSum / (double)raw.first2sCount) : 0.0;
    double rawLast  = (raw.last2sCount  > 0) ? (raw.last2sSum  / (double)raw.last2sCount)  : 0.0;
    double driftPct = (fabs(rawFirst) > 1e-9) ? ((rawLast - rawFirst) / rawFirst) * 100.0 : 0.0;
    double rawNoise = getDiffNoiseRms(raw);
    double decNoise = getDiffNoiseRms(decim);
    double hfRms    = (hfN > 0) ? sqrt(hfSq / (double)hfN) : 0.0;

    Serial.print("  400 Hz Raw Count / Zero   : "); Serial.print((unsigned long long)raw.count);
    Serial.print(" / "); Serial.println((unsigned long long)raw.zeroCount);
    Serial.print("  Min / Max (18-bit counts) : "); Serial.print((unsigned long)raw.minVal);
    Serial.print(" / "); Serial.println((unsigned long)raw.maxVal);
    Serial.print("  Mean DC / AC RMS (StdDev) : "); Serial.print(rawMean, 2);
    Serial.print(" / "); Serial.println(rawStd, 2);
    Serial.print("  Peak-to-Peak / AC-DC (%)  : "); Serial.print((unsigned long)(raw.maxVal - raw.minVal));
    Serial.print(" / "); Serial.print(rawAcDc, 4); Serial.println(" %");
    Serial.print("  ADC 18-bit Utilization    : "); Serial.print(rawUtil, 2);
    Serial.print(" % (Sat >=95/97/99%: "); Serial.print((unsigned long long)raw.count95);
    Serial.print("/"); Serial.print((unsigned long long)raw.count97);
    Serial.print("/"); Serial.print((unsigned long long)raw.count99); Serial.println(")");
    Serial.print("  DC Drift 2s Awal->Akhir   : "); Serial.print(driftPct, 4); Serial.println(" %");
    Serial.print("  Diff-Noise RMS (400 Hz)   : "); Serial.print(rawNoise, 3); Serial.println(" counts");
    Serial.print("  HF Residual >10Hz Dihapus : "); Serial.print(hfRms, 3); Serial.println(" counts RMS");
    Serial.print("  50 Hz Decim Count / Diff  : "); Serial.print((unsigned long long)decim.count);
    Serial.print(" / "); Serial.print(decNoise, 3); Serial.println(" counts");
  };

  printChan("RED (660 nm)", rawRedStats, decimRedStats, hfNoiseCount, hfNoiseSqSumRed);
  printChan("IR  (880 nm)", rawIRStats,  decimIRStats,  hfNoiseCount, hfNoiseSqSumIR);

  Serial.print("LPF 10 Hz Attenuasi HF (IR) : "); Serial.print(s.irLpfAttenuationDb, 2);
  Serial.println(" dB | Process Gain Desimasi 8x Teoretis = +9.03 dB");

  // 8. TABEL MARKDOWN SIAP SALIN KE SKRIPSI BAB 6
  bool isBatchMode = (s.modeId == 1 || s.modeId == 2 || s.modeId == 3);
  bool hasData   = isBatchMode
                     ? (recordedEvents > 2 && s.totalSamples > 0)
                     : (pollIntervals > 1 && s.totalSamples > 0);
  double jppLimit  = isBatchMode ? STD_SAMPLING_1PCT_BATCH_US : 25.0;
  bool rowFsPass   = hasData && (fabs(s.oscDevPct) <= STD_MAX30102_RC_TOL_PCT);
  bool rowJppPass  = hasData && (s.jitterPPUs < jppLimit);
  bool rowStdPass  = hasData && (s.stdDevUs <= STD_HRV_SIGMA_MAX_US);
  bool rowCvPass   = hasData && (s.cvPct < STD_INSTRUMENT_CV_MAX_PCT);
  bool rowLossPass = hasData && (s.sampleLossPct == 0.0);

  Serial.println("\n[8. TABEL MARKDOWN SIAP SALIN KE BAB 6 SKRIPSI]");
  Serial.println("| Parameter Evaluasi RM1 | Hasil Pengukuran | Target / Standar Medis | Status |");
  Serial.println("| :--- | :---: | :---: | :---: |");
  Serial.print("| Mode Pengujian | Mode "); Serial.print(s.modeId); Serial.println(" | Konfigurasi FIFO A_FULL=24 | - |");
  Serial.print("| Frekuensi Sampling Aktual | "); Serial.print(s.actualFsHz, 3); Serial.print(" Hz | 400 Hz (+-1.53% Osilator RC) | "); Serial.print(rowFsPass ? "PASS" : "FAIL"); Serial.println(" |");
  Serial.print("| Static Clock Skew | "); Serial.print(s.staticSkewUs, 2); Serial.println(" us | Variasi Wafer RC Internal | INFO |");
  Serial.print("| True Jitter Peak-to-Peak | "); Serial.print(s.jitterPPUs, 2);
  Serial.print(isBatchMode ? " us | < 600 us (<1% Ts Batch) | " : " us | < 25 us (<1% Ts Sampel) | ");
  Serial.print(rowJppPass ? "PASS" : "FAIL"); Serial.println(" |");
  Serial.print("| Standar Deviasi Interval | "); Serial.print(s.stdDevUs, 3); Serial.print(" us | <= 1000 us (HRV/Morfologi) | "); Serial.print(rowStdPass ? "PASS" : "FAIL"); Serial.println(" |");
  Serial.print("| Koefisien Variasi (CV_t) | "); Serial.print(s.cvPct, 5); Serial.print(" % | < 0.1% (Deterministik) | "); Serial.print(rowCvPass ? "PASS" : "FAIL"); Serial.println(" |");
  if (isBatchMode)
  {
    Serial.print("| SW Post-I2C Jitter P-P | "); Serial.print(s.swJitterPPUs, 2); Serial.println(" us | Pembanding Pasca-I2C | INFO |");
    Serial.print("| SW Post-I2C Std Dev | "); Serial.print(s.swStdDevUs, 2); Serial.println(" us | Pembanding Pasca-I2C | INFO |");
  }
  Serial.print("| Sample Loss Rate | "); Serial.print(s.sampleLossPct, 4); Serial.print(" % | 0.0000% (Lossless) | "); Serial.print(rowLossPass ? "PASS" : "FAIL"); Serial.println(" |");
  Serial.print("| IR AC RMS / Mean DC | "); Serial.print(s.irAcRms, 2); Serial.print(" / "); Serial.print(s.irMeanDc, 1); Serial.println(" | 18-bit ADC Tak Tersaturasi | INFO |");

  // Jika >= 2 mode sudah pernah dijalankan dalam sesi ini, cetak tabel perbandingan
  int doneCount = (modeSummaries[1].valid ? 1 : 0) +
                  (modeSummaries[2].valid ? 1 : 0) +
                  (modeSummaries[3].valid ? 1 : 0) +
                  (modeSummaries[4].valid ? 1 : 0);
  if (doneCount >= 2)
  {
    printComparisonTable();
  }

  Serial.println("\n============================================================");
  Serial.println("Ketik: '1' (Mode 1), '2' (Mode 2), '3' (Mode 3 RTOS), '4' (Mode 4 Poll), 'p' (Reprint), 'w' (CSV), 'm' (Menu)");
  Serial.println("============================================================");
}

void printComparisonTable()
{
  Serial.println("\n[TABEL KOMPARASI LINTAS MODE UNTUK BAB 6 SKRIPSI]");
  Serial.println("| Metrik Kinerja | Mode 1: ISR Silent | Mode 2: ISR + OLED 5Hz | Mode 3: FreeRTOS 60ms + OLED | Mode 4: Polling + OLED 5Hz |");
  Serial.println("| :--- | :---: | :---: | :---: | :---: |");

  auto cell = [](int m, int type)
  {
    if (!modeSummaries[m].valid) { Serial.print("N/A"); return; }
    const ModeSummary &x = modeSummaries[m];
    if (type == 0) Serial.print(x.jitterPPUs, 2);
    else if (type == 1) Serial.print(x.stdDevUs, 2);
    else if (type == 2) Serial.print(x.cvPct, 5);
    else if (type == 3) Serial.print(x.sampleLossPct, 4);
    else if (type == 4) Serial.print((unsigned long)x.fifoOverflow);
    else if (type == 5) Serial.print(x.maxFifoUnread);
  };

  Serial.print("| Jitter Peak-to-Peak (us) | "); cell(1, 0); Serial.print(" | "); cell(2, 0); Serial.print(" | "); cell(3, 0); Serial.print(" | "); cell(4, 0); Serial.println(" |");
  Serial.print("| Standar Deviasi (us)     | "); cell(1, 1); Serial.print(" | "); cell(2, 1); Serial.print(" | "); cell(3, 1); Serial.print(" | "); cell(4, 1); Serial.println(" |");
  Serial.print("| Koefisien Variasi (%)    | "); cell(1, 2); Serial.print(" | "); cell(2, 2); Serial.print(" | "); cell(3, 2); Serial.print(" | "); cell(4, 2); Serial.println(" |");
  Serial.print("| Sample Loss Rate (%)     | "); cell(1, 3); Serial.print(" | "); cell(2, 3); Serial.print(" | "); cell(3, 3); Serial.print(" | "); cell(4, 3); Serial.println(" |");
  Serial.print("| FIFO Overflow Events     | "); cell(1, 4); Serial.print(" | "); cell(2, 4); Serial.print(" | "); cell(3, 4); Serial.print(" | "); cell(4, 4); Serial.println(" |");
  Serial.print("| Max Unread FIFO (slot)   | "); cell(1, 5); Serial.print(" | "); cell(2, 5); Serial.print(" | "); cell(3, 5); Serial.print(" | "); cell(4, 5); Serial.println(" |");
}

void dumpWaveformsCSV()
{
  Serial.println("\n=== CSV PREVIEW: RAW 400 Hz (Maks 1000 Sampel Awal) ===");
  Serial.println("idx,timestamp_us,red_raw,ir_raw");
  for (uint16_t i = 0; i < rawPreviewCount; i++)
  {
    Serial.print(i); Serial.print(",");
    Serial.print((long long)rawPreview[i].ts_us); Serial.print(",");
    Serial.print(rawPreview[i].red); Serial.print(",");
    Serial.println(rawPreview[i].ir);
  }

  Serial.println("\n=== CSV PREVIEW: LPF 10 Hz + DESIMASI 8x -> 50 Hz ===");
  Serial.println("idx_50hz,timestamp_us,red_50hz,ir_50hz");
  for (uint16_t i = 0; i < decimPreviewCount; i++)
  {
    Serial.print(i); Serial.print(",");
    Serial.print((long long)decimPreview[i].ts_us); Serial.print(",");
    Serial.print(decimPreview[i].red, 3); Serial.print(",");
    Serial.println(decimPreview[i].ir, 3);
  }
  Serial.println("=== AKHIR EKSPOR CSV ===");
}

void printMenu()
{
  Serial.println();
  Serial.println("============================================================");
  Serial.println("FIRMWARE VALIDASI RUMUSAN MASALAH 1 (RM1) - ESP32-S3 + MAX30102");
  Serial.println("============================================================");
  Serial.println("Pilih mode pengujian melalui Serial Monitor (115200 baud):");
  Serial.println("  [1] Mode 1 : ISR Hardware Timestamping + FIFO (30s, Silent)");
  Serial.println("  [2] Mode 2 : ISR + FIFO + Concurrent 5 Hz OLED Stress-Test (30s)");
  Serial.println("  [3] Mode 3 : FreeRTOS Periodic Task (60 ms) + 5 Hz OLED Baseline (30s)");
  Serial.println("  [4] Mode 4 : Conventional Software Polling + 5 Hz OLED Baseline (30s)");
  Serial.println("  [p] Cetak ulang laporan terakhir & tabel Markdown Bab 6");
  Serial.println("  [w] Ekspor CSV gelombang Raw 400 Hz & Decimated 50 Hz");
  Serial.println("  [m] Tampilkan menu / batalkan auto-start");
  Serial.println("  [r] Restart ESP32");
  Serial.println("============================================================");
}

// ============================================================
// SETUP
// ============================================================
void setup()
{
  Serial.begin(115200);
  delay(800);

  i2cMutex = xSemaphoreCreateMutex();

  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(400000);
  pinMode(INT_PIN, INPUT_PULLUP);

  if (display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR))
  {
    oledReady = true;
    updateOledStatus("RM1 VALIDATION", "ESP32-S3 + MAX30102",
                     "Auto Mode 1 in 5s", "Serial: 1 / 2 / 3 / 4");
  }

  if (!particleSensor.begin(Wire, I2C_SPEED_FAST))
  {
    Serial.println("[FATAL] MAX30102 tidak ditemukan pada bus I2C (0x57)!");
    if (oledReady)
      updateOledStatus("ERROR", "MAX30102 NOT FOUND", "Check SDA=8 SCL=9", "System Halted");
    while (true) delay(1000);
  }

  printMenu();
  Serial.println(">> Auto-start Mode 1 dalam 5 detik... (Ketik '1','2','3','4' atau 'm' untuk batal)");
  bootMs = millis();
  runState = STATE_WAIT_AUTOSTART;
}

// ============================================================
// MAIN LOOP
// ============================================================
void loop()
{
  uint32_t now = millis();

  // Handler perintah Serial (aktif saat menunggu atau selesai; selama RUNNING diam demi nol interferensi)
  if (runState != STATE_RUNNING && Serial.available())
  {
    char c = (char)Serial.read();
    if (c == '1') { startMode(MODE_1_ISR_SILENT); return; }
    else if (c == '2') { startMode(MODE_2_ISR_OLED_STRESS); return; }
    else if (c == '3') { startMode(MODE_3_FREERTOS_TASK); return; }
    else if (c == '4') { startMode(MODE_4_POLLING_BASELINE); return; }
    else if (c == 'p' || c == 'P')
    {
      if (lastSummary.valid) printFullReport(lastSummary);
      else Serial.println("[INFO] Belum ada hasil pengujian.");
    }
    else if (c == 'w' || c == 'W')
    {
      if (rawPreviewCount > 0 || decimPreviewCount > 0) dumpWaveformsCSV();
      else Serial.println("[INFO] Buffer preview kosong.");
    }
    else if (c == 'm' || c == 'M')
    {
      runState = STATE_MENU_IDLE;
      printMenu();
      updateOledStatus("RM1 MENU IDLE", "Pilih via Serial:",
                       "1:Silent 2:ISR+OLED", "3:RTOS60 4:Polling");
    }
    else if (c == 'r' || c == 'R')
    {
      ESP.restart();
    }
  }

  if (runState == STATE_WAIT_AUTOSTART)
  {
    if ((now - bootMs) >= AUTOSTART_COUNTDOWN_MS)
    {
      startMode(MODE_1_ISR_SILENT);
    }
    return;
  }

  if (runState != STATE_RUNNING)
  {
    delay(10);
    return;
  }

  char l2[32], l3[32], l4[32];

  // Eksekusi sesuai mode aktif
  if (activeMode == MODE_1_ISR_SILENT)
  {
    servicePendingISRs();
    consumeRAMBuffer(ISR_TEST_DURATION_MS);

    if ((now - runStartMs) >= ISR_TEST_DURATION_MS)
      finalizeRun();
  }
  else if (activeMode == MODE_2_ISR_OLED_STRESS)
  {
    servicePendingISRs();
    consumeRAMBuffer(ISR_TEST_DURATION_MS);

    if ((now - lastOledRefreshMs) >= OLED_REFRESH_MS)
    {
      lastOledRefreshMs = now;
      oledRefreshCount++;
      if (oledReady)
      {
        uint32_t remS = (ISR_TEST_DURATION_MS > (now - runStartMs))
                          ? ((ISR_TEST_DURATION_MS - (now - runStartMs)) / 1000UL + 1)
                          : 0;
        snprintf(l2, sizeof(l2), "ISR Ev: %lu", (unsigned long)totalIsrEvents);
        snprintf(l3, sizeof(l3), "IR Raw: %.0f", rawIRStats.mean);
        snprintf(l4, sizeof(l4), "Sisa: %lu s", (unsigned long)remS);
        updateOledStatus("RM1 MODE 2: STRESS", l2, l3, l4);
      }
    }

    if ((now - runStartMs) >= ISR_TEST_DURATION_MS)
      finalizeRun();
  }
  else if (activeMode == MODE_3_FREERTOS_TASK)
  {
    consumeRAMBuffer(RTOS_TEST_DURATION_MS);

    if ((now - lastOledRefreshMs) >= OLED_REFRESH_MS)
    {
      lastOledRefreshMs = now;
      oledRefreshCount++;
      if (oledReady)
      {
        uint32_t remS = (RTOS_TEST_DURATION_MS > (now - runStartMs))
                          ? ((RTOS_TEST_DURATION_MS - (now - runStartMs)) / 1000UL + 1)
                          : 0;
        snprintf(l2, sizeof(l2), "RTOS Ev: %lu", (unsigned long)totalRtosEvents);
        snprintf(l3, sizeof(l3), "Samples: %lu", (unsigned long)totalSamplesAcquired);
        snprintf(l4, sizeof(l4), "Sisa: %lu s", (unsigned long)remS);
        if (i2cMutex != nullptr)
          xSemaphoreTake(i2cMutex, portMAX_DELAY);
        updateOledStatus("RM1 MODE 3: RTOS", l2, l3, l4);
        if (i2cMutex != nullptr)
          xSemaphoreGive(i2cMutex);
      }
    }

    if ((now - runStartMs) >= RTOS_TEST_DURATION_MS)
      finalizeRun();
    else
      delay(1);
  }
  else if (activeMode == MODE_4_POLLING_BASELINE)
  {
    pollMode4Step();

    if ((now - lastOledRefreshMs) >= OLED_REFRESH_MS)
    {
      lastOledRefreshMs = now;
      oledRefreshCount++;
      if (oledReady)
      {
        uint32_t remS = (POLL_TEST_DURATION_MS > (now - runStartMs))
                          ? ((POLL_TEST_DURATION_MS - (now - runStartMs)) / 1000UL + 1)
                          : 0;
        snprintf(l2, sizeof(l2), "Samples: %lu", (unsigned long)totalSamplesAcquired);
        snprintf(l3, sizeof(l3), "Max Jpp: %ldus", pollIntervals > 0 ? (long)(pollMaxUs - pollMinUs) : 0L);
        snprintf(l4, sizeof(l4), "Sisa: %lu s", (unsigned long)remS);
        updateOledStatus("RM1 MODE 4: POLL", l2, l3, l4);
      }
    }

    if ((now - runStartMs) >= POLL_TEST_DURATION_MS)
      finalizeRun();
  }
}
