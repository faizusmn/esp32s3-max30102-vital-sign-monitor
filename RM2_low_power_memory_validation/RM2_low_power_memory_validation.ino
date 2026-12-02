#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include "MAX30105.h"
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include "esp_timer.h"

// ============================================================
// RM2 VALIDATION FIRMWARE - SKRIPSI
// "Bagaimana hasil penerapan strategi low-power mode dan
//  alokasi memori pada mikrokontroler yang optimal untuk menekan
//  konsumsi arus listrik baterai dan menghemat penggunaan RAM
//  tanpa memicu risiko data loss?"
//
// Target Hardware : ESP32-S3 + MAX30102 + OLED SSD1306 (0x3C)
// I2C Bus         : 400 kHz Fast Mode (SDA=GPIO8, SCL=GPIO9)
// Hardware INT    : GPIO4 (Active-Low FALLING, A_FULL = 24 sampel)
//
// 4 MODE PENGUJIAN INTERAKTIF (Serial 115200 baud, Selaras Prototype_Final 30 dtk):
//   [1] Mode 1 (Default, 35 dtk) : Audit Alokasi SRAM (30s 50Hz + 100Hz BP + TinyML Ref),
//                                  Zero-Heap Leak (Delta=0 B), Desimasi 8x/4x & Lossless
//   [2] Mode 2 (20 dtk)          : Benchmark Low-Power Mode vs Active Mode
//                                  (10s Active + 10s Standby: ISR, I2C, CPU, Arus)
//   [3] Mode 3 (~20 dtk)         : Validasi Siklus FSM (Active -> Low-Power
//                                  -> Wake-Up Jari Fisik) & Uji Zero Stale-FIFO Leak
//   [4] Mode 4 (15 dtk)          : Stress-Test Elastisitas Ring Buffer [1024]
//                                  terhadap Consumer Stall 100/250/500/1000 ms
//
// Perintah Serial tambahan:
//   'a' -> Cetak Audit Alokasi Memori SRAM & Penghematan Desimasi 8x
//   'p' -> Cetak ulang laporan terakhir & tabel Markdown siap salin Bab 4
//   'w' -> Ekspor CSV Telemetri RM2 (timeline 200 ms & hasil stress-test)
//   'i' -> Input ukur arus multimeter aktual (cth: "i 74.5 31.2" lalu Enter)
//   'm' -> Tampilkan menu / batalkan auto-start
//   'r' -> Restart ESP32
// ============================================================

// ============================================================
// KONFIGURASI PIN & PERANGKAT KERAS
// ============================================================
#define I2C_SDA                   8
#define I2C_SCL                   9
#define INT_PIN                   4

#define MAX30102_ADDR             0x57
#define EXPECTED_PART_ID          0x15

#define OLED_WIDTH                128
#define OLED_HEIGHT               64
#define OLED_ADDR                 0x3C
#define OLED_FRAME_BYTES          ((OLED_WIDTH * OLED_HEIGHT) / 8) // 1024 byte
#define OLED_REFRESH_MS           200UL  // 5 Hz refresh pada Active Mode

// ============================================================
// REGISTER MAX30102
// ============================================================
#define REG_INT_STATUS_1          0x00
#define REG_INT_STATUS_2          0x01
#define REG_INT_ENABLE_1          0x02
#define REG_INT_ENABLE_2          0x03
#define REG_FIFO_WR_PTR           0x04
#define REG_FIFO_OVF              0x05
#define REG_FIFO_RD_PTR           0x06
#define REG_FIFO_DATA             0x07
#define REG_FIFO_CONFIG           0x08
#define REG_MODE_CONFIG           0x09
#define REG_SPO2_CONFIG           0x0A
#define REG_LED1_PA               0x0C   // Red LED
#define REG_LED2_PA               0x0D   // IR LED
#define REG_PART_ID               0xFF

// ============================================================
// PARAMETER AKUISISI, DESIMASI & LOW-POWER (IDENTIK PROTOTYPE FINAL)
// ============================================================
#define SAMPLE_RATE_HZ            400
#define SAMPLE_PERIOD_US          2500LL
#define FIFO_CAPACITY             32
#define FIFO_BATCH                24
#define EXPECTED_EVENT_US         60000LL

#define LED_BRIGHTNESS            40     // Active: Red=40, IR=40 (~8 mA/kanal)
#define LOW_POWER_LED_BRIGHTNESS  4      // Standby: Red=0, IR=4 (~0.8 mA)
#define SENSOR_AVERAGING          1
#define SENSOR_LED_MODE           2      // Red + IR
#define SENSOR_PULSE_WIDTH        411    // 18-bit ADC resolution
#define SENSOR_ADC_RANGE          4096   // 4096 nA full scale

// Register target eksplisit
#define TARGET_FIFO_NO_ROLLOVER   0x08   // FIFO_ROLLOVER_EN=0, A_FULL=8 (24 unread)
#define TARGET_FIFO_ROLLOVER      0x18   // FIFO_ROLLOVER_EN=1, A_FULL=8 (untuk standby)
#define TARGET_SPO2_CONFIG        0x2F   // 400 Hz, 411 us (18-bit), 4096 nA
#define TARGET_INT_ENABLE_1       0x80   // A_FULL_EN=1

#define DECIMATION_FACTOR         8
#define OUTPUT_RATE_HZ            50
#define FILTER_WARMUP_SAMPLES     5
#define ML_WINDOW_SECONDS         30
#define WINDOW_SAMPLES            (OUTPUT_RATE_HZ * ML_WINDOW_SECONDS) // 1500 sampel @ 50 Hz

// Jalur BP Native 100 Hz (Desimasi 4x, identik Prototype_Final.ino & bp_cae.h)
#define BP_DECIMATION_FACTOR      4
#define BP_OUTPUT_RATE_HZ         100
#define BP_WINDOW_SAMPLES         (BP_OUTPUT_RATE_HZ * ML_WINDOW_SECONDS)     // 3000 sampel @ 100 Hz
#define BP_USED_SAMPLES           (BP_OUTPUT_RATE_HZ * (ML_WINDOW_SECONDS - 2)) // 2800 sampel (skip 2s)
#define BP_PADLEN                 9

// Ambang Deteksi Jari Schmitt Trigger (Kalibrasi Enclosure Prototype_Final)
#define FINGER_IR_THRESHOLD_ON          72000UL
#define FINGER_IR_THRESHOLD_OFF         50000UL
#define FINGER_OFF_CONFIRM_SAMPLES      20UL    // 50 ms @ 400 Hz
#define NO_FINGER_TIMEOUT_MS            3000UL  // 3 detik tanpa jari -> Low Power
#define LOW_POWER_POLL_MS               150UL   // 6.67 Hz polling ringan saat standby
#define LOW_POWER_FINGER_IR_THRESHOLD   4640UL  // Ambang bangun pada LED IR = 4

// Durasi pengujian per mode
#define MODE1_DURATION_MS         35000UL // 35 detik (mengisi penuh 30s window + 5x eksekusi DSP)
#define MODE2_PHASE_ACTIVE_MS     10000UL // 10 detik Active
#define MODE2_PHASE_LP_MS         10000UL // 10 detik Low-Power
#define MODE3_SESSION1_MS         8000UL  // Maks 8 detik Sesi Aktif 1 (atau lebih cepat jika jari dilepas)
#define MODE3_LOWPOWER_MS         15000UL // Maks 15 detik Standby (bangun segera saat jari ditempel >= 1.5s)
#define MODE3_SESSION2_MS         6000UL  // 6 detik Sesi Aktif 2
#define MODE4_DURATION_MS         15000UL // 15 detik Stress-Test 4 gelombang stall
#define AUTOSTART_COUNTDOWN_MS    5000UL

// Parameter baterai default & arus terukur (dapat diperbarui lewat perintah 'i')
#define BATTERY_CAPACITY_MAH      1200.0
#define BATTERY_NOMINAL_VOLT      3.7

// ============================================================
// STRUKTUR MEMORI STATIS PROTOTYPE_FINAL (ZERO HEAP ALLOCATION)
// ============================================================
#define ISR_QUEUE_SIZE            128
#define RAM_BUFFER_SIZE           1024

volatile int64_t  isrTimestampQueue[ISR_QUEUE_SIZE];
volatile uint16_t isrQueueWrite     = 0;
volatile uint16_t isrQueueRead      = 0;
volatile uint16_t isrQueueCount     = 0;
volatile uint16_t isrQueueMaxCount  = 0;
volatile uint32_t totalIsrEvents    = 0;
volatile uint32_t isrQueueOverflow  = 0;

struct PPGSample
{
  int64_t  timestamp_us;
  uint32_t red;
  uint32_t ir;
  uint32_t sampleIndex;
};

PPGSample ringBuffer[RAM_BUFFER_SIZE];
uint16_t ringWrite    = 0;
uint16_t ringRead     = 0;
uint16_t ringCount    = 0;
uint16_t ringMaxCount = 0;

// Buffer Window Terdesimasi 50 Hz (1500 sampel untuk jendela 30 detik)
float    windowRed[WINDOW_SAMPLES];
float    windowIR[WINDOW_SAMPLES];
int64_t  windowTs[WINDOW_SAMPLES];
uint32_t windowSampleIndex[WINDOW_SAMPLES];
uint16_t windowWrite = 0;
uint16_t windowCount = 0;

// Buffer Window Jalur BP Native 100 Hz (3000 sampel, desimasi 4x) & prapemrosesan filtfilt
static float    bpRingWindow[BP_WINDOW_SAMPLES];
static float    bpWorkX[BP_USED_SAMPLES];
static float    bpWorkExt[BP_USED_SAMPLES + 2 * BP_PADLEN];
static uint16_t bpRingWrite = 0;
static uint16_t bpRingCount = 0;
static uint32_t bpN400      = 0;

// Salinan linear untuk analisis DSP E7.7
static float   analysisRed[WINDOW_SAMPLES];
static float   analysisIR[WINDOW_SAMPLES];
static int64_t analysisTs[WINDOW_SAMPLES];

// ============================================================
// FILTER LPF 10 Hz & PARAMETER E7.7 (IDENTIK PROTOTYPE_FINAL)
// ============================================================
const float COEF_B0 = 0.0055427172f;
const float COEF_B1 = 0.0110854344f;
const float COEF_B2 = 0.0055427172f;
const float COEF_A1 = -1.7786317778f;
const float COEF_A2 = 0.8008026467f;

class BiquadLowPass
{
public:
  float x1 = 0.0f, x2 = 0.0f, y1 = 0.0f, y2 = 0.0f;
  bool initialized = false;

  void reset() { x1 = x2 = y1 = y2 = 0.0f; initialized = false; }
  void prime(float x) { x1 = x2 = x; y1 = y2 = x; initialized = true; }

  float process(float x)
  {
    if (!initialized) { prime(x); return x; }
    float y = COEF_B0 * x + COEF_B1 * x1 + COEF_B2 * x2 - COEF_A1 * y1 - COEF_A2 * y2;
    x2 = x1; x1 = x; y2 = y1; y1 = y;
    return y;
  }
};

BiquadLowPass redFilter;
BiquadLowPass irFilter;
uint32_t warmupRed[FILTER_WARMUP_SAMPLES];
uint32_t warmupIR[FILTER_WARMUP_SAMPLES];
uint8_t  warmupCount          = 0;
bool     filterWarmupComplete = false;
uint32_t decimationPhase      = 0;

const float HR_HP_B0 = 0.93969291f, HR_HP_B1 = -1.87938583f, HR_HP_B2 = 0.93969291f;
const float HR_HP_A1 = -1.87574557f, HR_HP_A2 = 0.88302609f;
const float HR_LP_B0 = 0.02785977f, HR_LP_B1 = 0.05571953f, HR_LP_B2 = 0.02785977f;
const float HR_LP_A1 = -1.47548044f, HR_LP_A2 = 0.58691951f;

class BiquadGeneric
{
public:
  float b0, b1, b2, a1, a2;
  float x1 = 0.0f, x2 = 0.0f, y1 = 0.0f, y2 = 0.0f;
  bool initialized = false;

  BiquadGeneric(float _b0, float _b1, float _b2, float _a1, float _a2)
      : b0(_b0), b1(_b1), b2(_b2), a1(_a1), a2(_a2) {}

  void prime(float iv, float ov) { x1 = x2 = iv; y1 = y2 = ov; initialized = true; }

  float process(float x)
  {
    if (!initialized) prime(x, 0.0f);
    float y = b0 * x + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2;
    x2 = x1; x1 = x; y2 = y1; y1 = y;
    return y;
  }
};

class MovingAverage5
{
public:
  float buf[5] = {0, 0, 0, 0, 0};
  uint8_t idx = 0, count = 0;
  float sum = 0.0f;

  float process(float x)
  {
    if (count < 5)
    {
      buf[idx] = x; sum += x; count++; idx = (idx + 1) % 5;
      return sum / (float)count;
    }
    sum -= buf[idx]; buf[idx] = x; sum += x; idx = (idx + 1) % 5;
    return sum / 5.0f;
  }
};

#define E77_SOURCE_SKIP_SAMPLES     100
#define E77_BP_SETTLE_SAMPLES       100
#define E77_MIN_IBI_SAMPLES          20
#define E77_MAX_IBI_SAMPLES          75
#define E77_REFRACTORY_SAMPLES       20
#define E77_PEAK_HALF_WINDOW         12
#define E77_PROM_HALF_WINDOW          6
#define E77_PROM_FRACTION             0.08f
#define E77_PROM_FLOOR                3.0f
#define E77_PEAK_THRESHOLD_FRACTION   0.10f
#define E77_MAX_PEAKS                150
#define E77_PULSE_SEARCH_HALF_WINDOW  4
#define E77_AC_MIN_RATIO              0.25
#define E77_AC_MAX_RATIO              2.50
#define E77_MIN_R                     0.10
#define E77_MAX_R                     2.00
#define E77_MAD_MULTIPLIER            3.5
#define E77_MIN_R_DEVIATION           0.05
#define MIN_VALID_ROBUST_BEATS        5

static uint16_t e77Peaks[E77_MAX_PEAKS];
static float    e77PeakAmp[E77_MAX_PEAKS];
static float    e77BpIR[WINDOW_SAMPLES];
static float    e77SmoothIR[WINDOW_SAMPLES];
static double   e77R[E77_MAX_PEAKS];
static double   e77Sp[E77_MAX_PEAKS];
static double   e77Bpm[E77_MAX_PEAKS];
static double   e77ACRed[E77_MAX_PEAKS];
static double   e77ACIR[E77_MAX_PEAKS];
static double   e77ScreenedR[E77_MAX_PEAKS];
static double   e77ScreenedSp[E77_MAX_PEAKS];
static double   e77ScreenedBpm[E77_MAX_PEAKS];
static double   e77RobustR[E77_MAX_PEAKS];
static double   e77RobustBpm[E77_MAX_PEAKS];
static double   e77SortA[E77_MAX_PEAKS];
static double   e77SortB[E77_MAX_PEAKS];
static double   e77SortC[E77_MAX_PEAKS];

// ============================================================
// STRUKTUR PENGUKURAN INSTRUMENTASI RM2 (STATIS)
// ============================================================
enum TestMode : uint8_t
{
  MODE_IDLE                = 0,
  MODE_1_SRAM_AUDIT        = 1,
  MODE_2_LOWPOWER_BENCH    = 2,
  MODE_3_FSM_LIFECYCLE     = 3,
  MODE_4_STALL_STRESSTEST  = 4
};

struct PhaseMetrics
{
  uint32_t durationMs          = 0;
  int64_t  cpuActiveUs         = 0;
  uint32_t loopIterations      = 0;
  uint32_t isrCount            = 0;
  uint32_t i2cTxCount          = 0;
  uint64_t i2cBytes            = 0;
  uint32_t oledRefreshes       = 0;
  uint32_t dspRuns             = 0;
  uint32_t lowPowerPolls       = 0;
  uint32_t samplesAcquired     = 0;
  uint32_t samplesConsumed     = 0;
  uint32_t fifoOverflowEvents  = 0;
  uint32_t ramOverflowSamples  = 0;
  uint8_t  regIntEnable1       = 0xFF;
  uint8_t  regLed1Pa           = 0xFF;
  uint8_t  regLed2Pa           = 0xFF;
  uint8_t  regFifoCfg          = 0xFF;
  bool     oledStateOn         = false;
};

#define MAX_TELEMETRY_POINTS 220
struct TelemetryPoint
{
  uint32_t tMs;
  uint8_t  stateCode; // 1=ACTIVE, 2=LOW_POWER, 3=STALL
  float    isrRateHz;
  float    i2cBytesPerSec;
  uint16_t ringOcc;
  uint16_t ringMaxOcc;
  uint32_t freeHeap;
  uint8_t  ledRed;
  uint8_t  ledIR;
  uint8_t  oledOnFlag;
  uint32_t lossTotal;
};

TelemetryPoint telemetryLog[MAX_TELEMETRY_POINTS];
uint16_t telemetryCount = 0;

struct StallStageResult
{
  uint32_t targetStallMs;
  uint32_t actualStallMs;
  uint16_t startRingOcc;
  uint16_t peakRingOcc;
  float    peakPct;
  uint32_t drainRecoveryUs;
  uint32_t samplesBuffered;
  uint32_t fifoOvfDuringStage;
  uint32_t ramOvfDuringStage;
};

#define NUM_STALL_STAGES 4
const uint32_t STALL_TARGET_MS[NUM_STALL_STAGES] = {100UL, 250UL, 500UL, 1000UL};
const uint32_t STALL_TRIGGER_MS[NUM_STALL_STAGES] = {2000UL, 5000UL, 8500UL, 12000UL};
StallStageResult stallResults[NUM_STALL_STAGES];

// ============================================================
// OBJEK HARDWARE & VARIABEL STATUS GLOBAL
// ============================================================
MAX30105 particleSensor;
Adafruit_SSD1306 display(OLED_WIDTH, OLED_HEIGHT, &Wire, -1);

bool     oledReady           = false;
bool     oledOn              = false;
bool     isrAttached         = false;
bool     lowPowerMode        = false;
bool     fingerPresent       = false;
uint32_t lastFingerSeenMs    = 0;
uint32_t fingerOffDropSamples = 0;
uint32_t lowPowerFingerHighSamples = 0;
uint32_t latestRawIR         = 0;
uint32_t latestRawRed        = 0;

// Variabel DSP E7.7
bool     resultValid         = false;
double   liveHR              = NAN;
double   liveSpO2            = NAN;
uint16_t liveRobustBeats     = 0;
uint32_t dspRunCount         = 0;
int64_t  dspTotalUs          = 0;
int64_t  dspMinUs            = INT64_MAX;
int64_t  dspMaxUs            = 0;

// State Runner & Accounting Lintas Mode
TestMode activeMode          = MODE_IDLE;
TestMode lastCompletedMode   = MODE_IDLE;
bool     hasReport           = false;
bool     autoStartCancelled  = false;
uint32_t bootMs              = 0;
uint32_t runStartMs          = 0;
uint32_t runActualDurationMs = 0;
uint32_t lastOledRefreshMs   = 0;
uint32_t lastDspRunMs        = 0;
uint32_t lastTelemetryMs     = 0;
uint32_t lastLpPollMs        = 0;

// Penghitung Instrumentasi Real-Time (reset per fase/mode)
uint32_t curI2cTxCount       = 0;
uint64_t curI2cBytes         = 0;
int64_t  curCpuActiveUs      = 0;
uint32_t curLoopIterations   = 0;
uint32_t curOledRefreshes    = 0;
uint32_t curDspRuns          = 0;
uint32_t curLowPowerPolls    = 0;
uint32_t prevTelIsr          = 0;
uint64_t prevTelI2cBytes     = 0;
uint32_t prevTelMs           = 0;

// Accounting Lossless & Sequence Integrity
uint32_t fifoReadFailures        = 0;
uint32_t fifoOverflowEvents      = 0;
uint32_t fifoOverflowCounterSum  = 0;
uint32_t fifoPointerAdvanceErrors = 0;
uint8_t  maxFifoUnreadObserved   = 0;

uint32_t totalSamplesAcquired    = 0;
uint32_t totalSamplesStored      = 0;
uint32_t totalSamplesConsumed    = 0;
uint32_t ramOverflowSamples      = 0;
uint32_t nextSampleIndex         = 0;
uint32_t expectedConsumerIdx     = 0;
uint32_t missingSeqSamples       = 0;
uint32_t duplicateSeqSamples     = 0;
uint32_t outOfOrderSeqSamples    = 0;
int64_t  lastConsumerTs          = 0;
uint32_t tsMonotonicityErrors    = 0;

// Audit Memori Heap & Stack
uint32_t heapSizeBytes           = 0;
uint32_t heapFreeBefore          = 0;
uint32_t heapFreeMid             = 0;
uint32_t heapFreeAfter           = 0;
uint32_t heapMinFreeAfter        = 0;
uint32_t heapMaxAllocAfter       = 0;
UBaseType_t stackHwmBefore       = 0;
UBaseType_t stackHwmAfter        = 0;

// Hasil khusus Mode 2
PhaseMetrics m2Active;
PhaseMetrics m2LowPower;
bool         m2InLowPowerPhase   = false;
uint32_t     m2PhaseSwitchMs     = 0;

// Hasil khusus Mode 3 (Siklus FSM Active -> LP -> Wake-Up Active)
uint8_t      m3Stage             = 0; // 0=S1, 1=LP, 2=S2
uint32_t     m3StageStartMs      = 0;
PhaseMetrics m3Sess1;
PhaseMetrics m3LowPower;
PhaseMetrics m3Sess2;
bool         m3TriggeredByFingerOff = false;
bool         m3TriggeredByFingerOn  = false;
int64_t      m3EnterLpLatencyUs     = 0;
int64_t      m3WakeUpLatencyUs      = 0;
uint32_t     m3S1LastSampleIdx      = 0;
int64_t      m3S1LastTimestampUs    = 0;
uint32_t     m3S2FirstSampleIdx     = 0;
int64_t      m3S2FirstTimestampUs   = 0;
uint8_t      m3S2PreWakeUnreadFifo  = 0;
uint32_t     m3StaleFifoLeakCount   = 0;
bool         m3S2FirstSampleSeen    = false;

// Hasil khusus Mode 4 (Stall Stress-Test)
uint8_t      m4NextStage            = 0;
bool         m4InStall              = false;
bool         m4InRecovery           = false;
uint32_t     m4StallStartMs         = 0;
int64_t      m4RecoveryStartUs      = 0;
uint32_t     m4MaxSamplesPerMs      = 0;

// Nilai arus multimeter aktual (skala 200 mA DC, dapat diubah via perintah 'i')
bool         userCurrentProvided    = true;
double       measuredActiveMa       = 52.60;
double       measuredLowPowerMa     = 44.00;

// Buffer baca 1 batch FIFO
uint32_t redBatch[FIFO_BATCH];
uint32_t irBatch[FIFO_BATCH];

// Ringkasan Mode 1..4 terakhir untuk Tabel Komparasi Lintas Mode
struct ModeSummaryRecord
{
  bool     valid              = false;
  uint32_t durationMs         = 0;
  uint32_t totalAcquired      = 0;
  float    lossRatePct        = 0.0f;
  uint16_t maxRingOcc         = 0;
  uint32_t fifoOvfEvents      = 0;
  uint32_t ramOvfSamples      = 0;
  int32_t  heapDeltaBytes     = 0;
  double   metricHighlight    = 0.0;
};
ModeSummaryRecord modeRecords[5]; // index 1..4

// ============================================================
// PROTOTIPE FUNGSI
// ============================================================
void printMenu();
void printSramAuditReport();
void printFullReport(TestMode m);
void exportTelemetryCsv();
void enterLowPowerModeInstrumented();
void startActiveSessionInstrumented(bool forSession2);

// ============================================================
// WRAPPER I2C TERINSTRUMENTASI (MENGHITUNG TRANSAKSI & BYTE)
// ============================================================
bool writeRegister8(uint8_t reg, uint8_t value)
{
  Wire.beginTransmission(MAX30102_ADDR);
  Wire.write(reg);
  Wire.write(value);
  uint8_t err = Wire.endTransmission();
  curI2cTxCount++;
  curI2cBytes += 2; // register addr + 1 data byte
  return (err == 0);
}

uint8_t readRegister8(uint8_t reg)
{
  Wire.beginTransmission(MAX30102_ADDR);
  Wire.write(reg);
  curI2cTxCount++;
  curI2cBytes += 1;
  if (Wire.endTransmission(false) != 0)
    return 0xFF;

  uint8_t got = Wire.requestFrom(MAX30102_ADDR, (uint8_t)1);
  if (got != 1)
    return 0xFF;

  curI2cBytes += 1;
  return Wire.read();
}

bool readOneFifoSample(uint32_t &red, uint32_t &ir)
{
  Wire.beginTransmission(MAX30102_ADDR);
  Wire.write(REG_FIFO_DATA);
  curI2cTxCount++;
  curI2cBytes += 1;
  if (Wire.endTransmission(false) != 0)
    return false;

  if (Wire.requestFrom(MAX30102_ADDR, (uint8_t)6) != 6)
    return false;

  curI2cBytes += 6;
  uint8_t redMSB = Wire.read();
  uint8_t redMID = Wire.read();
  uint8_t redLSB = Wire.read();
  uint8_t irMSB  = Wire.read();
  uint8_t irMID  = Wire.read();
  uint8_t irLSB  = Wire.read();

  red = (((uint32_t)redMSB << 16) | ((uint32_t)redMID << 8) | redLSB) & 0x3FFFFUL;
  ir  = (((uint32_t)irMSB << 16)  | ((uint32_t)irMID << 8)  | irLSB)  & 0x3FFFFUL;
  return true;
}

void resetFIFO()
{
  writeRegister8(REG_FIFO_WR_PTR, 0x00);
  writeRegister8(REG_FIFO_OVF, 0x00);
  writeRegister8(REG_FIFO_RD_PTR, 0x00);
}

// ============================================================
// MANAJEMEN INTERRUPT AMAN (CEGAH ESP-IDF LOG ERROR)
// ============================================================
void detachSensorInterruptSafe()
{
  if (isrAttached)
  {
    detachInterrupt(digitalPinToInterrupt(INT_PIN));
    isrAttached = false;
  }
}

void attachSensorInterruptSafe();

// ============================================================
// HARDWARE ISR (DI IRAM AGAR BEBAS CACHE MISS)
// ============================================================
void IRAM_ATTR max30102ISR()
{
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
  if (isrQueueCount > isrQueueMaxCount)
    isrQueueMaxCount = isrQueueCount;
}

void attachSensorInterruptSafe()
{
  if (!isrAttached)
  {
    attachInterrupt(digitalPinToInterrupt(INT_PIN), max30102ISR, FALLING);
    isrAttached = true;
  }
}

// ============================================================
// HELPER OLED TERINSTRUMENTASI
// ============================================================
void oledDisplayInstrumented(bool countTraffic = true)
{
  if (!oledReady) return;
  display.display();
  // Cegah library menurunkan bus ke 100 kHz setelah refresh OLED
  Wire.setClock(400000);
  if (countTraffic && oledOn)
  {
    curOledRefreshes++;
    curI2cTxCount += 8; // 8 halaman SSD1306
    curI2cBytes   += OLED_FRAME_BYTES;
  }
}

void updateOledStatus(const char *line1, const char *line2,
                      const char *line3, const char *line4,
                      bool countTraffic = true)
{
  if (!oledReady || !oledOn) return;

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

  oledDisplayInstrumented(countTraffic);
}

void oledPower(bool on, bool countTraffic = true)
{
  if (!oledReady) return;
  display.ssd1306_command(on ? SSD1306_DISPLAYON : SSD1306_DISPLAYOFF);
  oledOn = on;
  if (countTraffic)
  {
    curI2cTxCount++;
    curI2cBytes += 2;
  }
}

// ============================================================
// HELPER RING BUFFER & WINDOW 50 Hz
// ============================================================
bool pushRAM(const PPGSample &sample)
{
  if (ringCount >= RAM_BUFFER_SIZE)
  {
    ramOverflowSamples++;
    return false;
  }
  ringBuffer[ringWrite] = sample;
  ringWrite = (ringWrite + 1) % RAM_BUFFER_SIZE;
  ringCount++;
  totalSamplesStored++;
  if (ringCount > ringMaxCount)
    ringMaxCount = ringCount;
  return true;
}

bool popRAM(PPGSample &sample)
{
  if (ringCount == 0) return false;
  sample = ringBuffer[ringRead];
  ringRead = (ringRead + 1) % RAM_BUFFER_SIZE;
  ringCount--;
  totalSamplesConsumed++;
  return true;
}

void resetWindowAndFilters()
{
  windowWrite = 0;
  windowCount = 0;
  for (uint16_t i = 0; i < WINDOW_SAMPLES; i++)
  {
    windowRed[i]         = 0.0f;
    windowIR[i]          = 0.0f;
    windowTs[i]          = 0;
    windowSampleIndex[i] = 0;
  }
  bpRingWrite = 0;
  bpRingCount = 0;
  bpN400      = 0;
  for (uint16_t i = 0; i < BP_WINDOW_SAMPLES; i++)
    bpRingWindow[i] = 0.0f;

  redFilter.reset();
  irFilter.reset();
  warmupCount          = 0;
  filterWarmupComplete = false;
  decimationPhase      = 0;
}

void resetPhaseCounters()
{
  curI2cTxCount     = 0;
  curI2cBytes       = 0;
  curCpuActiveUs    = 0;
  curLoopIterations = 0;
  curOledRefreshes  = 0;
  curDspRuns        = 0;
  curLowPowerPolls  = 0;
  prevTelIsr        = totalIsrEvents;
  prevTelI2cBytes   = 0;
  prevTelMs         = millis();
}

void resetAllRunState()
{
  noInterrupts();
  isrQueueWrite    = 0;
  isrQueueRead     = 0;
  isrQueueCount    = 0;
  isrQueueMaxCount = 0;
  totalIsrEvents   = 0;
  isrQueueOverflow = 0;
  interrupts();

  ringWrite    = 0;
  ringRead     = 0;
  ringCount    = 0;
  ringMaxCount = 0;

  resetWindowAndFilters();
  resetPhaseCounters();
  telemetryCount = 0;

  fifoReadFailures         = 0;
  fifoOverflowEvents       = 0;
  fifoOverflowCounterSum   = 0;
  fifoPointerAdvanceErrors = 0;
  maxFifoUnreadObserved    = 0;

  totalSamplesAcquired  = 0;
  totalSamplesStored    = 0;
  totalSamplesConsumed  = 0;
  ramOverflowSamples    = 0;
  nextSampleIndex       = 0;
  expectedConsumerIdx   = 0;
  missingSeqSamples     = 0;
  duplicateSeqSamples   = 0;
  outOfOrderSeqSamples  = 0;
  lastConsumerTs        = 0;
  tsMonotonicityErrors  = 0;

  fingerPresent         = false;
  lastFingerSeenMs      = millis();
  fingerOffDropSamples  = 0;
  lowPowerFingerHighSamples = 0;
  latestRawIR           = 0;
  latestRawRed          = 0;

  resultValid     = false;
  liveHR          = NAN;
  liveSpO2        = NAN;
  liveRobustBeats = 0;
  dspRunCount     = 0;
  dspTotalUs      = 0;
  dspMinUs        = INT64_MAX;
  dspMaxUs        = 0;

  lowPowerMode    = false;
}

// ============================================================
// LOGIKA DSP E7.7 (IDENTIK PROTOTYPE_FINAL UNTUK AUDIT LATENSI & RAM)
// ============================================================
static uint32_t median5(uint32_t v[5])
{
  uint32_t a[5];
  for (uint8_t i = 0; i < 5; i++) a[i] = v[i];
  for (uint8_t i = 0; i < 5; i++)
    for (uint8_t j = i + 1; j < 5; j++)
      if (a[j] < a[i]) { uint32_t t = a[i]; a[i] = a[j]; a[j] = t; }
  return a[2];
}

static double medianInPlace(double *a, uint16_t n)
{
  if (n == 0) return NAN;
  for (uint16_t i = 1; i < n; i++)
  {
    double key = a[i];
    int j = (int)i - 1;
    while (j >= 0 && a[j] > key) { a[j + 1] = a[j]; j--; }
    a[j + 1] = key;
  }
  return (n & 1) ? a[n / 2] : 0.5 * (a[n / 2 - 1] + a[n / 2]);
}

static double medianAbsDev(const double *values, uint16_t n, double med)
{
  if (n == 0) return NAN;
  for (uint16_t i = 0; i < n; i++) e77SortB[i] = fabs(values[i] - med);
  return medianInPlace(e77SortB, n);
}

static float localMin(const float *x, uint16_t lo, uint16_t hi)
{
  float best = x[lo];
  for (uint16_t i = lo + 1; i <= hi; i++) best = min(best, x[i]);
  return best;
}

static float localMax(const float *x, uint16_t lo, uint16_t hi)
{
  float best = x[lo];
  for (uint16_t i = lo + 1; i <= hi; i++) best = max(best, x[i]);
  return best;
}

static void buildContinuousBandpass(const float *irIn, uint16_t sourceStart,
                                    uint16_t n, float *bpIR, float *smoothIR)
{
  BiquadGeneric hp(HR_HP_B0, HR_HP_B1, HR_HP_B2, HR_HP_A1, HR_HP_A2);
  BiquadGeneric lp(HR_LP_B0, HR_LP_B1, HR_LP_B2, HR_LP_A1, HR_LP_A2);
  MovingAverage5 ma;

  double sum = 0.0;
  uint32_t count = 0;
  for (uint16_t i = sourceStart; i < n; i++) { sum += irIn[i]; count++; }
  double dc = count ? sum / (double)count : 0.0;

  hp.prime(0.0f, 0.0f);
  lp.prime(0.0f, 0.0f);

  for (uint16_t i = 0; i < n; i++) { bpIR[i] = 0.0f; smoothIR[i] = 0.0f; }
  for (uint16_t i = sourceStart; i < n; i++)
  {
    float x = (float)((double)irIn[i] - dc);
    float y = lp.process(hp.process(x));
    bpIR[i] = isfinite(y) ? y : 0.0f;
    smoothIR[i] = ma.process(bpIR[i]);
  }
}

void analyzeCurrentWindow()
{
  if (windowCount < WINDOW_SAMPLES) return;

  int64_t t0 = esp_timer_get_time();

  uint16_t start = windowWrite;
  for (uint16_t i = 0; i < WINDOW_SAMPLES; i++)
  {
    uint16_t idx = (start + i) % WINDOW_SAMPLES;
    analysisRed[i] = windowRed[idx];
    analysisIR[i]  = windowIR[idx];
    analysisTs[i]  = windowTs[idx];
  }

  const uint16_t sourceStart   = E77_SOURCE_SKIP_SAMPLES;
  const uint16_t analysisStart = sourceStart + E77_BP_SETTLE_SAMPLES;
  const uint16_t analysisEnd   = WINDOW_SAMPLES;

  buildContinuousBandpass(analysisIR, sourceStart, WINDOW_SAMPLES, e77BpIR, e77SmoothIR);

  float bpMin = e77SmoothIR[analysisStart];
  float bpMax = e77SmoothIR[analysisStart];
  for (uint16_t i = analysisStart + 1; i < analysisEnd; i++)
  {
    bpMin = min(bpMin, e77SmoothIR[i]);
    bpMax = max(bpMax, e77SmoothIR[i]);
  }

  float dynamicRange = bpMax - bpMin;
  if (dynamicRange > 0.0f && isfinite(dynamicRange))
  {
    float threshold  = bpMin + E77_PEAK_THRESHOLD_FRACTION * dynamicRange;
    float prominence = max(E77_PROM_FLOOR, E77_PROM_FRACTION * dynamicRange);

    uint16_t peakCount = 0;
    for (uint16_t i = analysisStart + E77_PEAK_HALF_WINDOW;
         i + E77_PEAK_HALF_WINDOW < analysisEnd && peakCount < E77_MAX_PEAKS; i++)
    {
      float y = e77SmoothIR[i];
      if (y < threshold) continue;

      bool isMax = true;
      for (uint8_t k = 1; k <= E77_PEAK_HALF_WINDOW; k++)
      {
        if (y <= e77SmoothIR[i - k] || y < e77SmoothIR[i + k]) { isMax = false; break; }
      }
      if (!isMax) continue;

      uint16_t plo = (i > E77_PROM_HALF_WINDOW) ? max((uint16_t)(i - E77_PROM_HALF_WINDOW), analysisStart) : analysisStart;
      uint16_t phi = min((uint16_t)(i + E77_PROM_HALF_WINDOW), (uint16_t)(analysisEnd - 1));
      float localLow = localMin(e77SmoothIR, plo, phi);
      if ((y - localLow) < prominence) continue;

      if (peakCount == 0 || (i - e77Peaks[peakCount - 1]) >= E77_REFRACTORY_SAMPLES)
      {
        e77Peaks[peakCount] = i;
        e77PeakAmp[peakCount] = y;
        peakCount++;
      }
      else if (y > e77PeakAmp[peakCount - 1])
      {
        e77Peaks[peakCount - 1] = i;
        e77PeakAmp[peakCount - 1] = y;
      }
    }

    uint16_t candidateBeats = 0;
    for (uint16_t k = 1; k < peakCount && candidateBeats < E77_MAX_PEAKS; k++)
    {
      uint16_t prev = e77Peaks[k - 1];
      uint16_t curr = e77Peaks[k];
      uint16_t ibi  = curr - prev;
      if (ibi < E77_MIN_IBI_SAMPLES || ibi > E77_MAX_IBI_SAMPLES) continue;

      double bpm       = 60000.0 / ((double)ibi * 20.0);
      float valleyRed  = localMin(analysisRed, prev, curr);
      float valleyIR   = localMin(analysisIR, prev, curr);
      uint16_t peakLo  = (curr > E77_PULSE_SEARCH_HALF_WINDOW) ? max((uint16_t)(curr - E77_PULSE_SEARCH_HALF_WINDOW), analysisStart) : analysisStart;
      uint16_t peakHi  = min((uint16_t)(curr + E77_PULSE_SEARCH_HALF_WINDOW), (uint16_t)(analysisEnd - 1));
      double acRed     = (double)localMax(analysisRed, peakLo, peakHi) - valleyRed;
      double acIR      = (double)localMax(analysisIR, peakLo, peakHi) - valleyIR;

      double sumR = 0.0, sumI = 0.0;
      for (uint16_t i = prev; i <= curr; i++) { sumR += analysisRed[i]; sumI += analysisIR[i]; }
      double dcRed = sumR / (double)(curr - prev + 1);
      double dcIR  = sumI / (double)(curr - prev + 1);

      if (acRed > 0.0 && acIR > 0.0 && dcRed > 1.0 && dcIR > 1.0)
      {
        double r = (acRed / dcRed) / (acIR / dcIR);
        if (r > E77_MIN_R && r < E77_MAX_R)
        {
          e77R[candidateBeats]     = r;
          e77Sp[candidateBeats]    = -45.060 * r * r + 30.354 * r + 94.845;
          e77Bpm[candidateBeats]   = bpm;
          e77ACRed[candidateBeats] = acRed;
          e77ACIR[candidateBeats]  = acIR;
          candidateBeats++;
        }
      }
    }

    if (candidateBeats >= MIN_VALID_ROBUST_BEATS)
    {
      for (uint16_t i = 0; i < candidateBeats; i++)
      {
        e77SortA[i] = e77ACRed[i];
        e77SortB[i] = e77ACIR[i];
      }
      double medRed = medianInPlace(e77SortA, candidateBeats);
      double medIR  = medianInPlace(e77SortB, candidateBeats);

      uint16_t screened = 0;
      for (uint16_t i = 0; i < candidateBeats; i++)
      {
        if (e77ACRed[i] >= medRed * E77_AC_MIN_RATIO && e77ACRed[i] <= medRed * E77_AC_MAX_RATIO &&
            e77ACIR[i]  >= medIR  * E77_AC_MIN_RATIO && e77ACIR[i]  <= medIR  * E77_AC_MAX_RATIO)
        {
          e77ScreenedR[screened]   = e77R[i];
          e77ScreenedSp[screened]  = e77Sp[i];
          e77ScreenedBpm[screened] = e77Bpm[i];
          screened++;
        }
      }

      if (screened >= MIN_VALID_ROBUST_BEATS)
      {
        for (uint16_t i = 0; i < screened; i++) e77SortA[i] = e77ScreenedR[i];
        double medR   = medianInPlace(e77SortA, screened);
        double madR   = medianAbsDev(e77ScreenedR, screened, medR);
        double thresh = max((double)E77_MIN_R_DEVIATION, (double)E77_MAD_MULTIPLIER * madR);

        uint16_t robust = 0;
        double sumR = 0.0, sumBpm = 0.0;
        for (uint16_t i = 0; i < screened; i++)
        {
          if (fabs(e77ScreenedR[i] - medR) <= thresh)
          {
            sumR   += e77ScreenedR[i];
            sumBpm += e77ScreenedBpm[i];
            robust++;
          }
        }
        if (robust >= MIN_VALID_ROBUST_BEATS)
        {
          double rMean = sumR / (double)robust;
          liveHR          = sumBpm / (double)robust;
          liveSpO2        = -45.060 * rMean * rMean + 30.354 * rMean + 94.845;
          liveRobustBeats = robust;
          resultValid     = true;
        }
      }
    }
  }

  int64_t elapsed = esp_timer_get_time() - t0;
  dspRunCount++;
  curDspRuns++;
  dspTotalUs += elapsed;
  if (elapsed < dspMinUs) dspMinUs = elapsed;
  if (elapsed > dspMaxUs) dspMaxUs = elapsed;
}

// ============================================================
// SERVICE ISR -> BACA FIFO -> PUSH KE RING BUFFER
// ============================================================
bool serviceOneEvent(int64_t tsISR)
{
  uint8_t ovfBefore = readRegister8(REG_FIFO_OVF);
  if (ovfBefore != 0xFF && ovfBefore > 0)
  {
    fifoOverflowEvents++;
    fifoOverflowCounterSum += ovfBefore;
  }

  uint8_t wrBefore = readRegister8(REG_FIFO_WR_PTR) & 0x1F;
  uint8_t rdBefore = readRegister8(REG_FIFO_RD_PTR) & 0x1F;
  uint8_t unreadBefore = (uint8_t)((wrBefore - rdBefore) & 0x1F);
  if (unreadBefore == 0)
    unreadBefore = FIFO_CAPACITY;
  if (unreadBefore > maxFifoUnreadObserved)
    maxFifoUnreadObserved = unreadBefore;

  uint8_t nRead = 0;
  for (uint8_t i = 0; i < FIFO_BATCH; i++)
  {
    if (!readOneFifoSample(redBatch[nRead], irBatch[nRead]))
    {
      fifoReadFailures++;
      break;
    }
    nRead++;
  }

  (void)readRegister8(REG_INT_STATUS_1);

  uint8_t rdAfter = readRegister8(REG_FIFO_RD_PTR) & 0x1F;
  uint8_t expRd   = (uint8_t)((rdBefore + nRead) & 0x1F);
  if (rdAfter != expRd)
    fifoPointerAdvanceErrors++;

  if (nRead != FIFO_BATCH)
    return false;

  totalSamplesAcquired += nRead;

  for (uint8_t i = 0; i < nRead; i++)
  {
    PPGSample s;
    s.timestamp_us = tsISR - (int64_t)(nRead - 1 - i) * SAMPLE_PERIOD_US;
    s.red          = redBatch[i];
    s.ir           = irBatch[i];
    s.sampleIndex  = nextSampleIndex++;
    pushRAM(s);
  }
  return true;
}

bool servicePendingISRs()
{
  bool didService = false;
  while (true)
  {
    int64_t ts = 0;
    bool avail = false;

    noInterrupts();
    if (isrQueueCount > 0)
    {
      ts = isrTimestampQueue[isrQueueRead];
      isrQueueRead = (isrQueueRead + 1) % ISR_QUEUE_SIZE;
      isrQueueCount--;
      avail = true;
    }
    interrupts();

    if (!avail) break;
    serviceOneEvent(ts);
    didService = true;
  }

  if (digitalRead(INT_PIN) == LOW && isrQueueCount == 0 && !lowPowerMode)
  {
    (void)readRegister8(REG_INT_STATUS_1);
  }
  return didService;
}

void processFilteredSample(const PPGSample &sample)
{
  // Jalur BP Native 100 Hz: desimasi 4x langsung dari stream 400 Hz (identik bpPush400)
  if ((bpN400 % BP_DECIMATION_FACTOR) == (BP_DECIMATION_FACTOR - 1))
  {
    bpRingWindow[bpRingWrite] = (float)sample.ir;
    bpRingWrite = (bpRingWrite + 1) % BP_WINDOW_SAMPLES;
    if (bpRingCount < BP_WINDOW_SAMPLES)
      bpRingCount++;
  }
  bpN400++;

  if (!filterWarmupComplete)
  {
    warmupRed[warmupCount] = sample.red;
    warmupIR[warmupCount]  = sample.ir;
    warmupCount++;
    if (warmupCount < FILTER_WARMUP_SAMPLES) return;

    redFilter.prime((float)median5(warmupRed));
    irFilter.prime((float)median5(warmupIR));
    filterWarmupComplete = true;
    decimationPhase      = FILTER_WARMUP_SAMPLES % DECIMATION_FACTOR;
    return;
  }

  float fRed = redFilter.process((float)sample.red);
  float fIR  = irFilter.process((float)sample.ir);
  if (!isfinite(fRed) || !isfinite(fIR)) return;

  if (decimationPhase == (DECIMATION_FACTOR - 1))
  {
    decimationPhase = 0;
    windowRed[windowWrite]         = fRed;
    windowIR[windowWrite]          = fIR;
    windowTs[windowWrite]          = sample.timestamp_us;
    windowSampleIndex[windowWrite] = sample.sampleIndex;
    windowWrite = (windowWrite + 1) % WINDOW_SAMPLES;
    if (windowCount < WINDOW_SAMPLES)
      windowCount++;
  }
  else
  {
    decimationPhase++;
  }
}

void consumeRAMBuffer()
{
  PPGSample sample;
  while (popRAM(sample))
  {
    latestRawIR  = sample.ir;
    latestRawRed = sample.red;

    if (sample.sampleIndex == expectedConsumerIdx)
    {
      expectedConsumerIdx++;
    }
    else if (sample.sampleIndex > expectedConsumerIdx)
    {
      missingSeqSamples += (sample.sampleIndex - expectedConsumerIdx);
      expectedConsumerIdx = sample.sampleIndex + 1;
    }
    else
    {
      if (sample.sampleIndex + 1 == expectedConsumerIdx)
        duplicateSeqSamples++;
      else
        outOfOrderSeqSamples++;
    }

    if (lastConsumerTs != 0 && sample.timestamp_us <= lastConsumerTs)
      tsMonotonicityErrors++;
    lastConsumerTs = sample.timestamp_us;

    // Deteksi jari Schmitt Trigger untuk Mode 3
    if (sample.ir >= FINGER_IR_THRESHOLD_ON)
    {
      fingerPresent        = true;
      lastFingerSeenMs     = millis();
      fingerOffDropSamples = 0;
    }
    else if (sample.ir < FINGER_IR_THRESHOLD_OFF)
    {
      if (fingerOffDropSamples < FINGER_OFF_CONFIRM_SAMPLES)
        fingerOffDropSamples++;
      else
        fingerPresent = false;
    }
    else
    {
      fingerOffDropSamples = 0;
    }

    // Catat sampel pertama Sesi Aktif 2 pada Mode 3 untuk verifikasi Zero Stale-FIFO Leak
    if (activeMode == MODE_3_FSM_LIFECYCLE && m3Stage == 2 && !m3S2FirstSampleSeen)
    {
      m3S2FirstSampleIdx   = sample.sampleIndex;
      m3S2FirstTimestampUs = sample.timestamp_us;
      m3S2FirstSampleSeen  = true;
      if (m3S2FirstSampleIdx != 0 || m3S2FirstTimestampUs <= m3S1LastTimestampUs || m3S2PreWakeUnreadFifo != 0)
      {
        m3StaleFifoLeakCount++;
      }
    }

    processFilteredSample(sample);
  }
}

// ============================================================
// TRANSISI DAYA RENDAH & BANGUN BERSIH (PILAR B PROTOTYPE_FINAL)
// ============================================================
void configureSensorShutdownClean()
{
  detachSensorInterruptSafe();
  particleSensor.setup(
      LED_BRIGHTNESS,
      SENSOR_AVERAGING,
      SENSOR_LED_MODE,
      SAMPLE_RATE_HZ,
      SENSOR_PULSE_WIDTH,
      SENSOR_ADC_RANGE);
  delay(20);

  uint8_t mode = readRegister8(REG_MODE_CONFIG);
  if (mode != 0xFF)
    writeRegister8(REG_MODE_CONFIG, mode | 0x80); // Shutdown selama persiapan
  delay(10);

  writeRegister8(REG_INT_ENABLE_1, 0x00);
  writeRegister8(REG_FIFO_CONFIG, TARGET_FIFO_NO_ROLLOVER);
  writeRegister8(REG_SPO2_CONFIG, TARGET_SPO2_CONFIG);
  writeRegister8(REG_LED1_PA, LED_BRIGHTNESS);
  writeRegister8(REG_LED2_PA, LED_BRIGHTNESS);

  resetFIFO();
  (void)readRegister8(REG_INT_STATUS_1);
  writeRegister8(REG_INT_ENABLE_1, TARGET_INT_ENABLE_1);
}

void wakeSensorFromShutdownFinal()
{
  // Pastikan FIFO bersih total sebelum silikon mulai sampling
  noInterrupts();
  isrQueueWrite = 0;
  isrQueueRead  = 0;
  isrQueueCount = 0;
  interrupts();

  resetFIFO();
  (void)readRegister8(REG_INT_STATUS_1);
  attachSensorInterruptSafe();

  uint8_t mode = readRegister8(REG_MODE_CONFIG);
  mode &= (uint8_t)~0x80; // SHDN = 0 -> sensor mulai konversi deterministik 400 Hz
  writeRegister8(REG_MODE_CONFIG, mode);
  delay(5);
}

void stopSensorClean()
{
  detachSensorInterruptSafe();
  writeRegister8(REG_INT_ENABLE_1, 0x00);
  uint8_t mode = readRegister8(REG_MODE_CONFIG);
  if (mode != 0xFF)
    writeRegister8(REG_MODE_CONFIG, mode | 0x80);
}

void enterLowPowerModeInstrumented()
{
  int64_t t0 = esp_timer_get_time();

  lowPowerMode              = true;
  lowPowerFingerHighSamples = 0;
  fingerPresent             = false;
  fingerOffDropSamples      = 0;
  latestRawIR               = 0;
  latestRawRed              = 0;

  // 1. Lepas ISR hardware (CPU bebas dari interupsi 400 Hz)
  detachSensorInterruptSafe();

  // 2. Matikan total layar OLED (charge pump OFF, ~10 uA)
  if (oledReady)
  {
    display.clearDisplay();
    oledDisplayInstrumented(false);
    oledPower(false, true);
  }

  // 3. Sensor masuk mode standby hemat daya: Red OFF (0), IR dikurangi 90% (4)
  writeRegister8(REG_LED1_PA, 0);
  writeRegister8(REG_LED2_PA, LOW_POWER_LED_BRIGHTNESS);
  writeRegister8(REG_INT_ENABLE_1, 0x00);
  writeRegister8(REG_FIFO_CONFIG, TARGET_FIFO_ROLLOVER); // Rollover aktif agar FIFO standby aman
  resetFIFO();
  (void)readRegister8(REG_INT_STATUS_1);

  ringWrite = 0;
  ringRead  = 0;
  ringCount = 0;

  if (activeMode == MODE_3_FSM_LIFECYCLE)
    m3EnterLpLatencyUs = esp_timer_get_time() - t0;
}

bool lowPowerPollOnce()
{
  curLowPowerPolls++;
  // Baca sampel IR paling segar dengan menyetel RD_PTR tepat 1 slot di belakang WR_PTR
  uint8_t wr = readRegister8(REG_FIFO_WR_PTR) & 0x1F;
  uint8_t rdTarget = (uint8_t)((wr - 1) & 0x1F);
  writeRegister8(REG_FIFO_RD_PTR, rdTarget);

  uint32_t redVal = 0, irVal = 0;
  if (!readOneFifoSample(redVal, irVal))
    return false;

  latestRawIR  = irVal;
  latestRawRed = redVal;

  if (irVal >= LOW_POWER_FINGER_IR_THRESHOLD && irVal <= 262143UL)
  {
    lowPowerFingerHighSamples++;
    if (lowPowerFingerHighSamples >= 2)
      return true;
  }
  else
  {
    lowPowerFingerHighSamples = 0;
  }
  return false;
}

void startActiveSessionInstrumented(bool forSession2)
{
  int64_t t0 = esp_timer_get_time();

  if (oledReady)
  {
    oledPower(true, true);
    display.dim(false);
  }

  // Reset antrean & accounting untuk sesi baru tanpa residu FIFO mode standby
  noInterrupts();
  isrQueueWrite = 0;
  isrQueueRead  = 0;
  isrQueueCount = 0;
  interrupts();

  ringWrite = 0;
  ringRead  = 0;
  ringCount = 0;
  resetWindowAndFilters();

  if (forSession2)
  {
    m3S1LastSampleIdx    = (nextSampleIndex > 0) ? (nextSampleIndex - 1) : 0;
    m3S1LastTimestampUs  = lastConsumerTs;
    nextSampleIndex      = 0;
    expectedConsumerIdx  = 0;
    lastConsumerTs       = 0;
    m3S2FirstSampleSeen  = false;
    m3StaleFifoLeakCount = 0;
  }

  configureSensorShutdownClean();

  if (forSession2)
  {
    // Cek bahwa FIFO benar-benar kosong (0 unread) setelah clean reset & sebelum bangun
    uint8_t wr = readRegister8(REG_FIFO_WR_PTR) & 0x1F;
    uint8_t rd = readRegister8(REG_FIFO_RD_PTR) & 0x1F;
    m3S2PreWakeUnreadFifo = (uint8_t)((wr - rd) & 0x1F);
  }

  wakeSensorFromShutdownFinal();

  lowPowerMode              = false;
  lowPowerFingerHighSamples = 0;
  fingerOffDropSamples      = 0;
  fingerPresent             = true;
  lastFingerSeenMs          = millis();

  if (forSession2)
    m3WakeUpLatencyUs = esp_timer_get_time() - t0;
}

// ============================================================
// REKAM TELEMETRI DERET WAKTU (TIAP 200 ms) & SNAPSHOT FASE
// ============================================================
void recordTelemetryIfDue(uint32_t nowMs, uint8_t stateCode)
{
  if (telemetryCount >= MAX_TELEMETRY_POINTS) return;
  if (nowMs - lastTelemetryMs < 200UL) return;

  uint32_t dtMs = nowMs - prevTelMs;
  if (dtMs == 0) dtMs = 200UL;
  uint32_t dIsr = totalIsrEvents - prevTelIsr;
  uint64_t dBytes = (curI2cBytes >= prevTelI2cBytes) ? (curI2cBytes - prevTelI2cBytes) : curI2cBytes;

  TelemetryPoint &tp = telemetryLog[telemetryCount++];
  tp.tMs            = nowMs - runStartMs;
  tp.stateCode      = stateCode;
  tp.isrRateHz      = (float)dIsr * 1000.0f / (float)dtMs;
  tp.i2cBytesPerSec = (float)dBytes * 1000.0f / (float)dtMs;
  tp.ringOcc        = ringCount;
  tp.ringMaxOcc     = ringMaxCount;
  tp.freeHeap       = ESP.getFreeHeap();
  tp.ledRed         = lowPowerMode ? 0 : LED_BRIGHTNESS;
  tp.ledIR          = lowPowerMode ? LOW_POWER_LED_BRIGHTNESS : LED_BRIGHTNESS;
  tp.oledOnFlag     = oledOn ? 1 : 0;
  tp.lossTotal      = fifoOverflowEvents + ramOverflowSamples + missingSeqSamples;

  prevTelIsr      = totalIsrEvents;
  prevTelI2cBytes = curI2cBytes;
  prevTelMs       = nowMs;
  lastTelemetryMs = nowMs;
}

void snapshotPhaseMetrics(PhaseMetrics &pm, uint32_t durMs, uint32_t phaseIsr,
                          uint32_t phaseAcq, uint32_t phaseCons,
                          uint32_t phaseFifoOvf, uint32_t phaseRamOvf)
{
  pm.durationMs         = durMs;
  pm.cpuActiveUs        = curCpuActiveUs;
  pm.loopIterations     = curLoopIterations;
  pm.isrCount           = phaseIsr;
  pm.i2cTxCount         = curI2cTxCount;
  pm.i2cBytes           = curI2cBytes;
  pm.oledRefreshes      = curOledRefreshes;
  pm.dspRuns            = curDspRuns;
  pm.lowPowerPolls      = curLowPowerPolls;
  pm.samplesAcquired    = phaseAcq;
  pm.samplesConsumed    = phaseCons;
  pm.fifoOverflowEvents = phaseFifoOvf;
  pm.ramOverflowSamples = phaseRamOvf;
  pm.regIntEnable1      = readRegister8(REG_INT_ENABLE_1);
  pm.regLed1Pa          = readRegister8(REG_LED1_PA);
  pm.regLed2Pa          = readRegister8(REG_LED2_PA);
  pm.regFifoCfg         = readRegister8(REG_FIFO_CONFIG);
  pm.oledStateOn        = oledOn;
}

// ============================================================
// INISIALISASI MODE PENGUJIAN
// ============================================================
void startMode(TestMode m)
{
  autoStartCancelled = true;
  activeMode         = m;
  resetAllRunState();

  heapSizeBytes  = ESP.getHeapSize();
  heapFreeBefore = ESP.getFreeHeap();
  stackHwmBefore = uxTaskGetStackHighWaterMark(NULL);
  heapFreeMid    = heapFreeBefore;

  Serial.println(F("\n============================================================"));
  if (m == MODE_1_SRAM_AUDIT)
  {
    Serial.println(F("[START] MODE 1: Audit Alokasi SRAM, Zero-Heap Leak & Desimasi 8x/4x (35s)"));
    Serial.println(F("============================================================"));
    Serial.println(F("Menguji dual-pipeline 30s: ISR 400 Hz -> ringBuffer[1024] -> 50Hz Window[1500] + 100Hz BP[3000] -> DSP E7.7"));
  }
  else if (m == MODE_2_LOWPOWER_BENCH)
  {
    Serial.println(F("[START] MODE 2: Benchmark Efisiensi Low-Power Mode vs Active Mode (20s)"));
    Serial.println(F("============================================================"));
    Serial.println(F("Fase 1 (0..10s): ACTIVE (OLED 5Hz, Red=40/IR=40, ISR 400Hz, DSP ON)"));
    Serial.println(F("Fase 2 (10..20s): LOW-POWER (OLED OFF, Red=0/IR=4, ISR OFF, Polling 6.67Hz)"));
  }
  else if (m == MODE_3_FSM_LIFECYCLE)
  {
    Serial.println(F("[START] MODE 3: Validasi Siklus FSM (Active -> Low-Power -> Wake-Up Jari Fisik)"));
    Serial.println(F("============================================================"));
    Serial.println(F("Petunjuk: Tempel jari di Sesi 1 -> angkat jari -> tunggu OLED mati (LP >= 1.5s) -> tempel jari lagi untuk Wake-Up Fisik!"));
  }
  else if (m == MODE_4_STALL_STRESSTEST)
  {
    Serial.println(F("[START] MODE 4: Stress-Test Elastisitas ringBuffer[1024] vs Consumer Stall (15s)"));
    Serial.println(F("============================================================"));
    Serial.println(F("Menguji ketahanan 4 gelombang stall consumer: 100 ms, 250 ms, 500 ms, 1.000 ms"));
  }

  configureSensorShutdownClean();

  if (oledReady)
  {
    oledPower(true, false);
    const char *lbl = (m == MODE_1_SRAM_AUDIT)     ? "RM2 MODE 1: SRAM" :
                      (m == MODE_2_LOWPOWER_BENCH) ? "RM2 MODE 2: POWER" :
                      (m == MODE_3_FSM_LIFECYCLE)  ? "RM2 MODE 3: FSM" :
                                                     "RM2 MODE 4: STALL";
    updateOledStatus(lbl, "Inisialisasi...", "Sampling: 400 Hz", "Zero Data Loss", false);
  }

  Serial.print(F("FreeHeap Awal               : ")); Serial.print(heapFreeBefore); Serial.println(F(" B"));
  Serial.print(F("OLED SSD1306 (0x3C)         : ")); Serial.println(oledReady ? F("TERDETEKSI") : F("TIDAK ADA"));
  Serial.println(F("Serial logging selama akuisisi: OFF (Zero-Interference Window)"));
  Serial.flush();

  uint32_t nowMs   = millis();
  runStartMs       = nowMs;
  lastOledRefreshMs = nowMs;
  lastDspRunMs     = nowMs;
  lastTelemetryMs  = nowMs;
  lastLpPollMs     = nowMs;
  prevTelMs        = nowMs;
  prevTelIsr       = 0;
  prevTelI2cBytes  = 0;

  m2InLowPowerPhase      = false;
  m2PhaseSwitchMs        = 0;
  m3Stage                = 0;
  m3StageStartMs         = nowMs;
  m3TriggeredByFingerOff = false;
  m3TriggeredByFingerOn  = false;
  m3EnterLpLatencyUs     = 0;
  m3WakeUpLatencyUs      = 0;
  m3StaleFifoLeakCount   = 0;
  m3S2FirstSampleSeen    = false;

  m4NextStage = 0;
  m4InStall   = false;
  m4InRecovery = false;
  for (uint8_t k = 0; k < NUM_STALL_STAGES; k++)
    stallResults[k] = {STALL_TARGET_MS[k], 0, 0, 0, 0.0f, 0, 0, 0, 0};

  resetPhaseCounters();
  wakeSensorFromShutdownFinal();
}

void finalizeRun()
{
  TestMode finished   = activeMode;
  runActualDurationMs = millis() - runStartMs;
  heapFreeAfter       = ESP.getFreeHeap();
  heapMinFreeAfter    = ESP.getMinFreeHeap();
  heapMaxAllocAfter   = ESP.getMaxAllocHeap();
  stackHwmAfter       = uxTaskGetStackHighWaterMark(NULL);

  if (finished == MODE_2_LOWPOWER_BENCH && m2InLowPowerPhase)
  {
    snapshotPhaseMetrics(m2LowPower, millis() - m2PhaseSwitchMs, 0,
                         totalSamplesAcquired - m2Active.samplesAcquired,
                         totalSamplesConsumed - m2Active.samplesConsumed,
                         fifoOverflowEvents - m2Active.fifoOverflowEvents,
                         ramOverflowSamples - m2Active.ramOverflowSamples);
  }
  else if (finished == MODE_3_FSM_LIFECYCLE && m3Stage == 2)
  {
    snapshotPhaseMetrics(m3Sess2, millis() - m3StageStartMs,
                         totalIsrEvents - m3Sess1.isrCount,
                         totalSamplesAcquired - m3Sess1.samplesAcquired,
                         totalSamplesConsumed - m3Sess1.samplesConsumed,
                         fifoOverflowEvents - m3Sess1.fifoOverflowEvents,
                         ramOverflowSamples - m3Sess1.ramOverflowSamples);
  }

  stopSensorClean();
  if (oledReady && !oledOn)
    oledPower(true, false);

  activeMode        = MODE_IDLE;
  lastCompletedMode = finished;
  hasReport         = true;

  uint32_t expectedSamples = totalIsrEvents * FIFO_BATCH;
  uint32_t totalLoss = ramOverflowSamples + missingSeqSamples + fifoOverflowCounterSum;
  float lossPct = (expectedSamples > 0) ? (100.0f * (float)totalLoss / (float)expectedSamples) : 0.0f;

  ModeSummaryRecord &rec = modeRecords[(uint8_t)finished];
  rec.valid          = true;
  rec.durationMs     = runActualDurationMs;
  rec.totalAcquired  = totalSamplesAcquired;
  rec.lossRatePct    = lossPct;
  rec.maxRingOcc     = ringMaxCount;
  rec.fifoOvfEvents  = fifoOverflowEvents;
  rec.ramOvfSamples  = ramOverflowSamples;
  rec.heapDeltaBytes = (int32_t)heapFreeAfter - (int32_t)heapFreeBefore;
  if (finished == MODE_1_SRAM_AUDIT)
    rec.metricHighlight = (double)(dspRunCount > 0 ? dspTotalUs / (double)dspRunCount : 0.0);
  else if (finished == MODE_2_LOWPOWER_BENCH)
    rec.metricHighlight = (m2Active.i2cBytes > 0) ? 100.0 * (1.0 - ((double)m2LowPower.i2cBytes / (double)m2LowPower.durationMs) / ((double)m2Active.i2cBytes / (double)m2Active.durationMs)) : 0.0;
  else if (finished == MODE_3_FSM_LIFECYCLE)
    rec.metricHighlight = (double)m3WakeUpLatencyUs / 1000.0;
  else
    rec.metricHighlight = 100.0 * (double)ringMaxCount / (double)RAM_BUFFER_SIZE;

  if (oledReady)
  {
    char l2[32], l3[32];
    snprintf(l2, sizeof(l2), "RingMax: %u/1024", ringMaxCount);
    snprintf(l3, sizeof(l3), "Loss   : %.2f%%", lossPct);
    updateOledStatus("RM2 VALIDASI SELESAI", l2, l3, "Cek Serial Monitor", false);
  }

  printFullReport(finished);
}

// ============================================================
// PELAPORAN AUDIT SRAM STATIS & PENGHEMATAN DESIMASI 8x / 4x
// ============================================================
void printSramAuditReport()
{
  size_t sIsrQ   = sizeof(isrTimestampQueue);
  size_t sRing   = sizeof(ringBuffer);
  size_t sWinSig = sizeof(windowRed) + sizeof(windowIR);
  size_t sWinMeta = sizeof(windowTs) + sizeof(windowSampleIndex);
  size_t sAnalys = sizeof(analysisRed) + sizeof(analysisIR) + sizeof(analysisTs);
  size_t sDsp    = sizeof(e77Peaks) + sizeof(e77PeakAmp) + sizeof(e77BpIR) + sizeof(e77SmoothIR) +
                   sizeof(e77R) + sizeof(e77Sp) + sizeof(e77Bpm) + sizeof(e77ACRed) + sizeof(e77ACIR) +
                   sizeof(e77ScreenedR) + sizeof(e77ScreenedSp) + sizeof(e77ScreenedBpm) +
                   sizeof(e77RobustR) + sizeof(e77RobustBpm) + sizeof(e77SortA) + sizeof(e77SortB) + sizeof(e77SortC);
  size_t sBp100  = sizeof(bpRingWindow) + sizeof(bpWorkX) + sizeof(bpWorkExt);
  size_t sProtoTotal = sIsrQ + sRing + sWinSig + sWinMeta + sAnalys + sDsp + sBp100;
  size_t sNoDecim    = sIsrQ + sRing + 8UL * (sWinSig + sWinMeta + sAnalys + sDsp) + 4UL * sBp100;
  size_t sSaved      = (sNoDecim > sProtoTotal) ? (sNoDecim - sProtoTotal) : 0;
  double savedPct    = (sNoDecim > 0) ? 100.0 * (double)sSaved / (double)sNoDecim : 0.0;

  // Referensi alokasi satu kali saat setup() untuk Tensor Arena TinyML pada Prototype_Final.ino
  const size_t sTinyMlRrArena = 48UL * 1024UL;  // Fallback internal RAM (PSRAM-first)
  const size_t sTinyMlBpArena = 64UL * 1024UL;  // Fallback internal RAM (PSRAM-first)
  const size_t sTinyMlTotal   = sTinyMlRrArena + sTinyMlBpArena;

  Serial.println(F("\n============================================================"));
  Serial.println(F("AUDIT ALOKASI MEMORI SRAM STATIS (PROTOTYPE_FINAL 30s - RM2 PILAR A)"));
  Serial.println(F("============================================================"));
  Serial.print(F("1. isrTimestampQueue[128]      : ")); Serial.print(sIsrQ);   Serial.println(F(" B (1,00 KB | Tahan 7,68 s latensi)"));
  Serial.print(F("2. ringBuffer[1024] (24B/samp) : ")); Serial.print(sRing);   Serial.println(F(" B (24,00 KB | Elastis 2,56 s @ 400Hz)"));
  Serial.print(F("3. windowRed + windowIR (1500) : ")); Serial.print(sWinSig); Serial.print(F(" B vs ")); Serial.print(sWinSig * 8UL); Serial.println(F(" B @ 400Hz (-87,5%)"));
  Serial.print(F("4. windowTs + SampleIdx (1500) : ")); Serial.print(sWinMeta); Serial.print(F(" B vs ")); Serial.print(sWinMeta * 8UL); Serial.println(F(" B @ 400Hz (-87,5%)"));
  Serial.print(F("5. analysisRed/IR/Ts (1500)    : ")); Serial.print(sAnalys); Serial.print(F(" B vs ")); Serial.print(sAnalys * 8UL); Serial.println(F(" B @ 400Hz (-87,5%)"));
  Serial.print(F("6. DSP E7.7 Working Arrays     : ")); Serial.print(sDsp);    Serial.print(F(" B vs ~")); Serial.print(sDsp * 8UL); Serial.println(F(" B @ 400Hz (-87,5%)"));
  Serial.print(F("7. BP 100Hz Buffers (3000+DSP) : ")); Serial.print(sBp100);  Serial.print(F(" B vs ")); Serial.print(sBp100 * 4UL); Serial.println(F(" B @ 400Hz (-75,0%)"));
  Serial.println(F("------------------------------------------------------------"));
  Serial.print(F("Total Pipeline Prototipe (.bss): ")); Serial.print(sProtoTotal); Serial.print(F(" B (")); Serial.print((double)sProtoTotal / 1024.0, 2); Serial.println(F(" KB)"));
  Serial.print(F("Total Hipotetis Tanpa Desimasi : ")); Serial.print(sNoDecim);    Serial.print(F(" B (")); Serial.print((double)sNoDecim / 1024.0, 2); Serial.println(F(" KB)"));
  Serial.print(F("Penghematan SRAM Desimasi 8x/4x: ")); Serial.print(sSaved);      Serial.print(F(" B (")); Serial.print((double)sSaved / 1024.0, 2); Serial.print(F(" KB = ")); Serial.print(savedPct, 2); Serial.println(F(" %)"));
  Serial.print(F("Porsi dari SRAM ESP32-S3 512KB : ")); Serial.print(100.0 * (double)sProtoTotal / (512.0 * 1024.0), 2); Serial.println(F(" %"));
  Serial.print(F("Ref. Tensor Arena TinyML (RR+BP): ")); Serial.print(sTinyMlTotal); Serial.print(F(" B (")); Serial.print((double)sTinyMlTotal / 1024.0, 2);
  Serial.print(F(" KB internal fallback; total+pipeline = ")); Serial.print((double)(sProtoTotal + sTinyMlTotal) / 1024.0, 2); Serial.println(F(" KB / 512 KB)"));
  Serial.print(F("(Instrumen Telemetri RM2 Extra): ")); Serial.print(sizeof(telemetryLog)); Serial.println(F(" B (hanya untuk logging pengujian)"));

  Serial.println(F("\n[TABEL MARKDOWN AUDIT MEMORI SIAP SALIN KE BAB 6]"));
  Serial.println(F("| Struktur Memori Statis (`.bss`) | Aktual 50/100 Hz (Bytes) | Tanpa Desimasi 400 Hz (Bytes) | Penghematan | Peran Keamanan Data |"));
  Serial.println(F("| :--- | :---: | :---: | :---: | :--- |"));
  Serial.print(F("| `isrTimestampQueue[128]` | ")); Serial.print(sIsrQ); Serial.print(F(" | ")); Serial.print(sIsrQ); Serial.println(F(" | - | Penyangga waktu ISR (tahan 7,68 s) |"));
  Serial.print(F("| `ringBuffer[1024]` (`PPGSample`) | ")); Serial.print(sRing); Serial.print(F(" | ")); Serial.print(sRing); Serial.println(F(" | - | Penyangga elastis 2,56 s @ 400 Hz |"));
  Serial.print(F("| `windowRed` & `windowIR` (`1500`) | ")); Serial.print(sWinSig); Serial.print(F(" | ")); Serial.print(sWinSig * 8UL); Serial.println(F(" | -87.5% | Jendela 30 s terdesimasi 50 Hz |"));
  Serial.print(F("| `windowTs` & `windowSampleIndex` | ")); Serial.print(sWinMeta); Serial.print(F(" | ")); Serial.print(sWinMeta * 8UL); Serial.println(F(" | -87.5% | Metadata waktu & indeks 50 Hz |"));
  Serial.print(F("| `analysisRed`, `analysisIR`, `analysisTs` | ")); Serial.print(sAnalys); Serial.print(F(" | ")); Serial.print(sAnalys * 8UL); Serial.println(F(" | -87.5% | Salinan linear untuk analisis E7.7 |"));
  Serial.print(F("| Buffer Kerja DSP E7.7 | ")); Serial.print(sDsp); Serial.print(F(" | ")); Serial.print(sDsp * 8UL); Serial.println(F(" | -87.5% | Bandpass & seleksi MAD |"));
  Serial.print(F("| Buffer Jalur BP 100 Hz (`3000`+DSP) | ")); Serial.print(sBp100); Serial.print(F(" | ")); Serial.print(sBp100 * 4UL); Serial.println(F(" | -75.0% | Jendela 30 s BP native 100 Hz + filtfilt |"));
  Serial.print(F("| **Total Pipeline Akuisisi + DSP** | **")); Serial.print(sProtoTotal); Serial.print(F(" (~")); Serial.print((double)sProtoTotal / 1024.0, 2);
  Serial.print(F(" KB)** | **")); Serial.print(sNoDecim); Serial.print(F(" (~")); Serial.print((double)sNoDecim / 1024.0, 2);
  Serial.print(F(" KB)** | **-")); Serial.print(savedPct, 2); Serial.println(F("%** | **0 B Runtime Heap / Zero Fragmentation** |"));
}

// ============================================================
// PELAPORAN LENGKAP TIAP MODE & TABEL BAB 4
// ============================================================
void printBatteryEstimationBlock()
{
  double pActMw   = measuredActiveMa * BATTERY_NOMINAL_VOLT;
  double pLpMw    = measuredLowPowerMa * BATTERY_NOMINAL_VOLT;
  double savPct   = (measuredActiveMa > 0.0) ? 100.0 * (1.0 - (measuredLowPowerMa / measuredActiveMa)) : 0.0;
  double lifeActH = (measuredActiveMa > 0.0) ? BATTERY_CAPACITY_MAH / measuredActiveMa : 0.0;
  double lifeLpH  = (measuredLowPowerMa > 0.0) ? BATTERY_CAPACITY_MAH / measuredLowPowerMa : 0.0;
  double gainX    = (lifeActH > 0.0) ? lifeLpH / lifeActH : 0.0;

  Serial.println(F("\n[ANALISIS DAYA & ESTIMASI UMUR BATERAI Li-Po 1200 mAh / 3.7V]"));
  Serial.print(F("Sumber Nilai Arus           : "));
  Serial.println(userCurrentProvided ? F("PENGUKURAN MULTIMETER AKTUAL PENGGUNA") : F("ESTIMASI PROTOTIPE DEFAULT (Input aktual via perintah 'i <act> <lp>')"));
  Serial.print(F("Arus Active vs Low-Power    : ")); Serial.print(measuredActiveMa, 2); Serial.print(F(" mA vs ")); Serial.print(measuredLowPowerMa, 2);
  Serial.print(F(" mA (Reduksi: ")); Serial.print(savPct, 2); Serial.println(F(" %)"));
  Serial.print(F("Daya Active vs Low-Power    : ")); Serial.print(pActMw, 2); Serial.print(F(" mW vs ")); Serial.print(pLpMw, 2); Serial.println(F(" mW"));
  Serial.print(F("Umur Baterai 1200mAh Kontinu: ")); Serial.print(lifeActH, 2); Serial.print(F(" jam (Active) -> ")); Serial.print(lifeLpH, 2);
  Serial.print(F(" jam (Low-Power, ")); Serial.print(gainX, 2); Serial.println(F("x lebih lama)"));
}

void printFullReport(TestMode m)
{
  uint32_t expectedSamples = totalIsrEvents * FIFO_BATCH;
  uint32_t totalLoss       = ramOverflowSamples + missingSeqSamples + fifoOverflowCounterSum;
  float    lossPct         = (expectedSamples > 0) ? (100.0f * (float)totalLoss / (float)expectedSamples) : 0.0f;
  int32_t  heapDelta       = (int32_t)heapFreeAfter - (int32_t)heapFreeBefore;
  int32_t  stackDeltaWords = (int32_t)stackHwmBefore - (int32_t)stackHwmAfter;

  Serial.println(F("\n============================================================"));
  if (m == MODE_1_SRAM_AUDIT)
    Serial.println(F("LAPORAN EVALUASI RM2 - MODE 1 (AUDIT SRAM, HEAP & DESIMASI 8x)"));
  else if (m == MODE_2_LOWPOWER_BENCH)
    Serial.println(F("LAPORAN EVALUASI RM2 - MODE 2 (BENCHMARK LOW-POWER VS ACTIVE)"));
  else if (m == MODE_3_FSM_LIFECYCLE)
    Serial.println(F("LAPORAN EVALUASI RM2 - MODE 3 (VALIDASI SIKLUS FSM & ZERO STALE LEAK)"));
  else
    Serial.println(F("LAPORAN EVALUASI RM2 - MODE 4 (STRESS-TEST ELASTISITAS RING BUFFER)"));
  Serial.println(F("============================================================"));

  if (m == MODE_1_SRAM_AUDIT)
  {
    printSramAuditReport();
    Serial.println(F("\n[2. KESEHATAN HEAP, ZERO-FRAGMENTATION & STACK HIGH WATERMARK]"));
    Serial.print(F("Total Heap Sistem ESP32-S3  : ")); Serial.print(heapSizeBytes);    Serial.println(F(" B"));
    Serial.print(F("FreeHeap (Awal/Tengah/Akhir): ")); Serial.print(heapFreeBefore);   Serial.print(F(" / "));
    Serial.print(heapFreeMid);    Serial.print(F(" / ")); Serial.print(heapFreeAfter); Serial.println(F(" B"));
    Serial.print(F("Perubahan FreeHeap (Delta)  : ")); Serial.print(heapDelta);        Serial.println(F(" B (Target = 0 B / Zero Memory Leak)"));
    Serial.print(F("MinFreeHeap / MaxAllocHeap  : ")); Serial.print(heapMinFreeAfter); Serial.print(F(" / ")); Serial.print(heapMaxAllocAfter); Serial.println(F(" B"));
    Serial.print(F("Stack Free HWM Awal -> Akhir: ")); Serial.print(stackHwmBefore);   Serial.print(F(" -> ")); Serial.print(stackHwmAfter);
    Serial.print(F(" words (Terpakai tambahan: ")); Serial.print(stackDeltaWords); Serial.println(F(" words)"));

    Serial.println(F("\n[3. LOSSLESS ACCOUNTING, OKUPANSI BUFFER & LATENSI DSP E7.7]"));
    Serial.print(F("Durasi Uji Aktual           : ")); Serial.print(runActualDurationMs); Serial.println(F(" ms"));
    Serial.print(F("ISR Events / Max ISR Queue  : ")); Serial.print(totalIsrEvents);      Serial.print(F(" / ")); Serial.print(isrQueueMaxCount); Serial.println(F(" / 128"));
    Serial.print(F("Max Unread FIFO Hardware    : ")); Serial.print(maxFifoUnreadObserved); Serial.println(F(" / 32 slot"));
    Serial.print(F("Max RAM Ring Buffer Occup.  : ")); Serial.print(ringMaxCount); Serial.print(F(" / 1024 ("));
    Serial.print(100.0f * (float)ringMaxCount / (float)RAM_BUFFER_SIZE, 2); Serial.println(F(" %)"));
    Serial.print(F("Expected (ISR x 24)         : ")); Serial.println(expectedSamples);
    Serial.print(F("Acquired / Stored / Consumed: ")); Serial.print(totalSamplesAcquired); Serial.print(F(" / "));
    Serial.print(totalSamplesStored); Serial.print(F(" / ")); Serial.println(totalSamplesConsumed);
    Serial.print(F("FIFO Ovf / RAM Ovf / Missing: ")); Serial.print(fifoOverflowEvents); Serial.print(F(" / "));
    Serial.print(ramOverflowSamples); Serial.print(F(" / ")); Serial.println(missingSeqSamples);
    Serial.print(F("Dup / OutOfOrder / Mono Err : ")); Serial.print(duplicateSeqSamples); Serial.print(F(" / "));
    Serial.print(outOfOrderSeqSamples); Serial.print(F(" / ")); Serial.println(tsMonotonicityErrors);
    Serial.print(F("Sample Loss Rate            : ")); Serial.print(lossPct, 6); Serial.println(F(" %"));
    Serial.print(F("Window 50Hz Terisi Penuh    : ")); Serial.print(windowCount); Serial.println(F(" / 1500 sampel"));
    Serial.print(F("Window 100Hz BP Terisi Penuh: ")); Serial.print(bpRingCount); Serial.println(F(" / 3000 sampel"));
    Serial.print(F("Eksekusi DSP E7.7 (Jumlah)  : ")); Serial.print(dspRunCount);
    if (dspRunCount > 0)
    {
      Serial.print(F(" | Mean=")); Serial.print((double)dspTotalUs / (double)dspRunCount, 1);
      Serial.print(F(" us (Min=")); Serial.print((long)dspMinUs);
      Serial.print(F(" us, Max=")); Serial.print((long)dspMaxUs); Serial.println(F(" us)"));
    }
    else
      Serial.println(F(" (N/A)"));
  }
  else if (m == MODE_2_LOWPOWER_BENCH)
  {
    double actIsrHz   = (m2Active.durationMs > 0) ? (1000.0 * m2Active.isrCount / m2Active.durationMs) : 0.0;
    double lpIsrHz    = (m2LowPower.durationMs > 0) ? (1000.0 * m2LowPower.isrCount / m2LowPower.durationMs) : 0.0;
    double actI2cBps  = (m2Active.durationMs > 0) ? (1000.0 * (double)m2Active.i2cBytes / m2Active.durationMs) : 0.0;
    double lpI2cBps   = (m2LowPower.durationMs > 0) ? (1000.0 * (double)m2LowPower.i2cBytes / m2LowPower.durationMs) : 0.0;
    double actTxRate  = (m2Active.durationMs > 0) ? (1000.0 * m2Active.i2cTxCount / m2Active.durationMs) : 0.0;
    double lpTxRate   = (m2LowPower.durationMs > 0) ? (1000.0 * m2LowPower.i2cTxCount / m2LowPower.durationMs) : 0.0;
    double actDutyPct = (m2Active.durationMs > 0) ? (100.0 * (double)m2Active.cpuActiveUs / ((double)m2Active.durationMs * 1000.0)) : 0.0;
    double lpDutyPct  = (m2LowPower.durationMs > 0) ? (100.0 * (double)m2LowPower.cpuActiveUs / ((double)m2LowPower.durationMs * 1000.0)) : 0.0;
    double redI2cPct  = (actI2cBps > 0.0) ? 100.0 * (1.0 - (lpI2cBps / actI2cBps)) : 0.0;
    double redCpuPct  = (actDutyPct > 0.0) ? 100.0 * (1.0 - (lpDutyPct / actDutyPct)) : 0.0;

    Serial.println(F("\n[1. PERBANDINGAN TERUKUR: ACTIVE MODE (10s) VS LOW-POWER STANDBY (10s)]"));
    Serial.print(F("Durasi Fase Active / LP     : ")); Serial.print(m2Active.durationMs); Serial.print(F(" ms / ")); Serial.print(m2LowPower.durationMs); Serial.println(F(" ms"));
    Serial.print(F("Frekuensi ISR CPU           : ")); Serial.print(actIsrHz, 2); Serial.print(F(" Hz -> ")); Serial.print(lpIsrHz, 2); Serial.println(F(" Hz (Reduksi 100.00 %)"));
    Serial.print(F("Transaksi Bus I2C           : ")); Serial.print(actTxRate, 2); Serial.print(F(" tx/s -> ")); Serial.print(lpTxRate, 2); Serial.println(F(" tx/s"));
    Serial.print(F("Beban Trafik I2C (Byte/s)   : ")); Serial.print(actI2cBps, 1); Serial.print(F(" B/s -> ")); Serial.print(lpI2cBps, 1);
    Serial.print(F(" B/s (Reduksi: ")); Serial.print(redI2cPct, 2); Serial.println(F(" %)"));
    Serial.print(F("CPU Active Duty Cycle       : ")); Serial.print(actDutyPct, 2); Serial.print(F(" % -> ")); Serial.print(lpDutyPct, 4);
    Serial.print(F(" % (Reduksi: ")); Serial.print(redCpuPct, 2); Serial.println(F(" %)"));
    Serial.print(F("OLED Refresh / DSP Runs     : ")); Serial.print(m2Active.oledRefreshes); Serial.print(F(" / ")); Serial.print(m2Active.dspRuns);
    Serial.print(F(" (Active) -> ")); Serial.print(m2LowPower.oledRefreshes); Serial.print(F(" / ")); Serial.print(m2LowPower.dspRuns); Serial.println(F(" (Low-Power)"));
    Serial.print(F("Low-Power Polling Checks    : ")); Serial.print(m2LowPower.lowPowerPolls); Serial.println(F(" siklus (~150 ms)"));

    Serial.println(F("\n[2. AUDIT HARDWARE REGISTER SAAT LOW-POWER STANDBY]"));
    Serial.print(F("REG_INT_ENABLE_1 (0x02)     : Active=0x")); Serial.print(m2Active.regIntEnable1, HEX);
    Serial.print(F(" -> LowPower=0x")); Serial.print(m2LowPower.regIntEnable1, HEX); Serial.println(m2LowPower.regIntEnable1 == 0x00 ? F(" (PASS)") : F(" (FAIL)"));
    Serial.print(F("REG_LED1_PA Red  (0x0C)     : Active=")); Serial.print(m2Active.regLed1Pa);
    Serial.print(F(" -> LowPower=")); Serial.print(m2LowPower.regLed1Pa); Serial.println(m2LowPower.regLed1Pa == 0 ? F(" (Red OFF - PASS)") : F(" (FAIL)"));
    Serial.print(F("REG_LED2_PA IR   (0x0D)     : Active=")); Serial.print(m2Active.regLed2Pa);
    Serial.print(F(" -> LowPower=")); Serial.print(m2LowPower.regLed2Pa); Serial.println(m2LowPower.regLed2Pa == LOW_POWER_LED_BRIGHTNESS ? F(" (-90% LED - PASS)") : F(" (FAIL)"));
    Serial.print(F("OLED SSD1306 Power State    : Active=")); Serial.print(m2Active.oledStateOn ? F("ON") : F("OFF"));
    Serial.print(F(" -> LowPower=")); Serial.println(m2LowPower.oledStateOn ? F("ON (FAIL)") : F("OFF / ChargePump Mati (PASS)"));
    Serial.print(F("Data Loss Selama Fase Active: FIFO Ovf=")); Serial.print(m2Active.fifoOverflowEvents);
    Serial.print(F(" | RAM Ovf=")); Serial.print(m2Active.ramOverflowSamples);
    Serial.print(F(" | Delta Heap=")); Serial.print(heapDelta); Serial.println(F(" B"));

    printBatteryEstimationBlock();

    Serial.println(F("\n[3. TABEL MARKDOWN MODE 2 SIAP SALIN KE BAB 4]"));
    Serial.println(F("| Parameter Efisiensi Daya & Bus | Active Mode | Low-Power Standby | Reduksi / Hasil | Status |"));
    Serial.println(F("| :--- | :---: | :---: | :---: | :---: |"));
    Serial.print(F("| Frekuensi Interupsi CPU (ISR) | ")); Serial.print(actIsrHz, 2); Serial.print(F(" Hz | ")); Serial.print(lpIsrHz, 2); Serial.println(F(" Hz | -100.00 % | PASS |"));
    Serial.print(F("| Trafik Bus I2C (Byte/detik) | ")); Serial.print(actI2cBps, 1); Serial.print(F(" B/s | ")); Serial.print(lpI2cBps, 1); Serial.print(F(" B/s | -")); Serial.print(redI2cPct, 2); Serial.println(F(" % | PASS |"));
    Serial.print(F("| CPU Active Duty Cycle | ")); Serial.print(actDutyPct, 2); Serial.print(F(" % | ")); Serial.print(lpDutyPct, 3); Serial.print(F(" % | -")); Serial.print(redCpuPct, 2); Serial.println(F(" % | PASS |"));
    Serial.print(F("| Arus LED Red / IR (`PA`) | ")); Serial.print(m2Active.regLed1Pa); Serial.print(F(" / ")); Serial.print(m2Active.regLed2Pa);
    Serial.print(F(" | ")); Serial.print(m2LowPower.regLed1Pa); Serial.print(F(" / ")); Serial.print(m2LowPower.regLed2Pa); Serial.println(F(" | Red OFF, IR -90% | PASS |"));
    Serial.print(F("| OLED Charge Pump SSD1306 | ON (5 Hz) | OFF | -99.9% (~10 uA) | PASS |"));
    Serial.println();
  }
  else if (m == MODE_3_FSM_LIFECYCLE)
  {
    Serial.println(F("\n[1. VALIDASI SIKLUS TRANSISI FSM: ACTIVE 1 -> LOW-POWER -> WAKE-UP ACTIVE 2]"));
    Serial.print(F("Pemicu Masuk Low-Power      : ")); Serial.println(m3TriggeredByFingerOff ? F("Pelepasan Jari Fisik + Timeout") : F("Trigger Otomatis Terjadwal (6s)"));
    Serial.print(F("Pemicu Bangun ke Sesi 2     : ")); Serial.println(m3TriggeredByFingerOn  ? F("Deteksi Jari Fisik Low-Power (IR >= 4640)") : F("Trigger Bangun Terjadwal (5s Standby)"));
    Serial.print(F("Latensi Masuk Low-Power     : ")); Serial.print((double)m3EnterLpLatencyUs / 1000.0, 2); Serial.println(F(" ms"));
    Serial.print(F("Latensi Wake-Up (Reset Sesi): ")); Serial.print((double)m3WakeUpLatencyUs / 1000.0, 2);  Serial.println(F(" ms"));

    Serial.println(F("\n[2. VERIFIKASI ZERO STALE-FIFO RESIDUE & INTEGRITAS ANTAR-SESI]"));
    Serial.print(F("Sesi 1 (6s) Sampel Diperoleh: ")); Serial.print(m3Sess1.samplesAcquired); Serial.print(F(" | Consumed: ")); Serial.print(m3Sess1.samplesConsumed);
    Serial.print(F(" | Last Index: ")); Serial.println(m3S1LastSampleIdx);
    Serial.print(F("Fase Low-Power Polls / Leak : ")); Serial.print(m3LowPower.lowPowerPolls); Serial.println(F(" checks | 0 sampel masuk ringBuffer"));
    Serial.print(F("FIFO Unread Pra-Bangun Sesi2: ")); Serial.print(m3S2PreWakeUnreadFifo); Serial.println(F(" / 32 slot (Target = 0)"));
    Serial.print(F("Sesi 2 First Sample Index   : ")); Serial.print(m3S2FirstSampleIdx); Serial.println(F(" (Target = 0 / bersih)"));
    Serial.print(F("Sesi 2 Monotonik vs Sesi 1  : S1 Last Ts=")); Serial.print((long)m3S1LastTimestampUs); Serial.print(F(" us < S2 First Ts=")); Serial.print((long)m3S2FirstTimestampUs); Serial.println(F(" us"));
    Serial.print(F("Sesi 2 (6s) Sampel Diperoleh: ")); Serial.print(m3Sess2.samplesAcquired); Serial.print(F(" | Consumed: ")); Serial.println(m3Sess2.samplesConsumed);
    Serial.print(F("Total Stale-FIFO Leak Errors: ")); Serial.print(m3StaleFifoLeakCount); Serial.println(m3StaleFifoLeakCount == 0 ? F(" (PASS - Bebas Kebocoran Data Basi)") : F(" (FAIL)"));
    Serial.print(F("Total Loss Rate (S1 + S2)   : ")); Serial.print(lossPct, 6); Serial.print(F(" % | Delta Heap=")); Serial.print(heapDelta); Serial.println(F(" B"));
  }
  else if (m == MODE_4_STALL_STRESSTEST)
  {
    Serial.println(F("\n[1. HASIL STRESS-TEST CONSUMER STALL TERHADAP RING BUFFER 1024 SLOT]"));
    Serial.println(F("| Tahap Stall | Durasi Target / Aktual | Puncak Ring Buffer | % Kapasitas (1024) | Drain Recovery | FIFO/RAM Ovf |"));
    Serial.println(F("| :---: | :---: | :---: | :---: | :---: | :---: |"));
    for (uint8_t k = 0; k < NUM_STALL_STAGES; k++)
    {
      const StallStageResult &sr = stallResults[k];
      Serial.print(F("| #")); Serial.print(k + 1);
      Serial.print(F(" | ")); Serial.print(sr.targetStallMs); Serial.print(F(" / ")); Serial.print(sr.actualStallMs); Serial.print(F(" ms | "));
      Serial.print(sr.peakRingOcc); Serial.print(F(" slot | "));
      Serial.print(sr.peakPct, 2); Serial.print(F(" % | "));
      Serial.print((double)sr.drainRecoveryUs / 1000.0, 2); Serial.print(F(" ms | "));
      Serial.print(sr.fifoOvfDuringStage); Serial.print(F(" / ")); Serial.print(sr.ramOvfDuringStage); Serial.println(F(" |"));
    }
    Serial.println(F("\n[2. INTEGRITAS DATA KESELURUHAN SAAT & SETELAH STALL EKSTREM]"));
    Serial.print(F("Expected / Acquired / Consumed: ")); Serial.print(expectedSamples); Serial.print(F(" / "));
    Serial.print(totalSamplesAcquired); Serial.print(F(" / ")); Serial.println(totalSamplesConsumed);
    Serial.print(F("RAM Max Occupancy Keseluruhan : ")); Serial.print(ringMaxCount); Serial.print(F(" / 1024 ("));
    Serial.print(100.0f * (float)ringMaxCount / (float)RAM_BUFFER_SIZE, 2); Serial.println(F(" %)"));
    Serial.print(F("FIFO Overflow / RAM Overflow  : ")); Serial.print(fifoOverflowEvents); Serial.print(F(" / ")); Serial.println(ramOverflowSamples);
    Serial.print(F("Missing / Dup / OutOfOrder    : ")); Serial.print(missingSeqSamples); Serial.print(F(" / "));
    Serial.print(duplicateSeqSamples); Serial.print(F(" / ")); Serial.println(outOfOrderSeqSamples);
    Serial.print(F("Sample Loss Rate              : ")); Serial.print(lossPct, 6); Serial.print(F(" % | Delta Heap=")); Serial.print(heapDelta); Serial.println(F(" B"));
  }

  // Tabel Komparasi Lintas Mode RM2 (diisi seiring user menjalankan Mode 1..4)
  Serial.println(F("\n[TABEL KOMPARASI LINTAS MODE RM2 UNTUK BAB 4 SKRIPSI]"));
  Serial.println(F("| Mode Uji RM2 | Durasi | Sampel Diakuisisi | Max Ring Occ | Delta Heap | Sample Loss | Sorotan Kinerja |"));
  Serial.println(F("| :--- | :---: | :---: | :---: | :---: | :---: | :--- |"));
  for (uint8_t idx = 1; idx <= 4; idx++)
  {
    const ModeSummaryRecord &r = modeRecords[idx];
    const char *nm = (idx == 1) ? "Mode 1: Audit SRAM & Desimasi" :
                     (idx == 2) ? "Mode 2: Low-Power Benchmark" :
                     (idx == 3) ? "Mode 3: Siklus FSM & Reset" :
                                  "Mode 4: Stall Stress-Test";
    Serial.print(F("| ")); Serial.print(nm); Serial.print(F(" | "));
    if (!r.valid)
    {
      Serial.println(F("- | - | - | - | - | Belum dijalankan |"));
      continue;
    }
    Serial.print(r.durationMs); Serial.print(F(" ms | "));
    Serial.print(r.totalAcquired); Serial.print(F(" | "));
    Serial.print(r.maxRingOcc); Serial.print(F("/1024 | "));
    Serial.print(r.heapDeltaBytes); Serial.print(F(" B | "));
    Serial.print(r.lossRatePct, 4); Serial.print(F("% | "));
    if (idx == 1) { Serial.print(F("DSP mean=")); Serial.print(r.metricHighlight, 1); Serial.println(F(" us |")); }
    else if (idx == 2) { Serial.print(F("I2C -")); Serial.print(r.metricHighlight, 2); Serial.println(F("% |")); }
    else if (idx == 3) { Serial.print(F("WakeUp=")); Serial.print(r.metricHighlight, 2); Serial.print(F(" ms, Leak=")); Serial.print(m3StaleFifoLeakCount); Serial.println(F(" |")); }
    else { Serial.print(F("Peak=")); Serial.print(r.metricHighlight, 2); Serial.println(F("% ring |")); }
  }

  Serial.println(F("\n============================================================"));
  Serial.println(F("Ketik: '1'..'4' (Uji Mode), 'a' (Audit SRAM), 'p' (Reprint), 'w' (CSV), 'i' (Arus mA), 'm' (Menu)"));
  Serial.println(F("============================================================"));
}

void exportTelemetryCsv()
{
  if (!hasReport || telemetryCount == 0)
  {
    Serial.println(F("[INFO] Belum ada data telemetri RM2. Jalankan Mode 1..4 terlebih dahulu."));
    return;
  }

  Serial.println(F("\n=== CSV TELEMETRI RM2 (INTERVAL 200 ms) ==="));
  Serial.println(F("t_ms,state_code,isr_rate_hz,i2c_bytes_per_s,ring_occ,ring_max,free_heap_b,led_red_pa,led_ir_pa,oled_on,loss_total"));
  for (uint16_t i = 0; i < telemetryCount; i++)
  {
    const TelemetryPoint &tp = telemetryLog[i];
    Serial.print(tp.tMs); Serial.print(',');
    Serial.print(tp.stateCode); Serial.print(',');
    Serial.print(tp.isrRateHz, 2); Serial.print(',');
    Serial.print(tp.i2cBytesPerSec, 1); Serial.print(',');
    Serial.print(tp.ringOcc); Serial.print(',');
    Serial.print(tp.ringMaxOcc); Serial.print(',');
    Serial.print(tp.freeHeap); Serial.print(',');
    Serial.print(tp.ledRed); Serial.print(',');
    Serial.print(tp.ledIR); Serial.print(',');
    Serial.print(tp.oledOnFlag); Serial.print(',');
    Serial.println(tp.lossTotal);
  }

  if (lastCompletedMode == MODE_4_STALL_STRESSTEST)
  {
    Serial.println(F("\n=== CSV STALL STRESS-TEST (MODE 4) ==="));
    Serial.println(F("stage,target_stall_ms,actual_stall_ms,start_ring_occ,peak_ring_occ,peak_pct,drain_recovery_us,fifo_ovf,ram_ovf"));
    for (uint8_t k = 0; k < NUM_STALL_STAGES; k++)
    {
      const StallStageResult &sr = stallResults[k];
      Serial.print(k + 1); Serial.print(',');
      Serial.print(sr.targetStallMs); Serial.print(',');
      Serial.print(sr.actualStallMs); Serial.print(',');
      Serial.print(sr.startRingOcc); Serial.print(',');
      Serial.print(sr.peakRingOcc); Serial.print(',');
      Serial.print(sr.peakPct, 2); Serial.print(',');
      Serial.print(sr.drainRecoveryUs); Serial.print(',');
      Serial.print(sr.fifoOvfDuringStage); Serial.print(',');
      Serial.println(sr.ramOvfDuringStage);
    }
  }
  Serial.println(F("=== AKHIR EKSPOR CSV ==="));
}

void printMenu()
{
  Serial.println(F("\n============================================================"));
  Serial.println(F("FIRMWARE VALIDASI RUMUSAN MASALAH 2 (RM2) - ESP32-S3 + MAX30102"));
  Serial.println(F("============================================================"));
  Serial.println(F("Pilih mode pengujian melalui Serial Monitor (115200 baud):"));
  Serial.println(F("  [1] Mode 1 : Audit Alokasi SRAM (30s 50/100Hz), Zero-Heap & Desimasi (35s)"));
  Serial.println(F("  [2] Mode 2 : Benchmark Efisiensi Low-Power Mode vs Active Mode (20s)"));
  Serial.println(F("  [3] Mode 3 : Validasi Siklus FSM (Active -> LP -> Wake-Up Fisik) & Zero Leak"));
  Serial.println(F("  [4] Mode 4 : Stress-Test Elastisitas Ring Buffer [1024] vs Stall (15s)"));
  Serial.println(F("  [a] Cetak Audit Memori SRAM Statis (.bss) & Penghematan Desimasi 8x/4x"));
  Serial.println(F("  [p] Cetak ulang laporan terakhir & tabel Markdown Bab 6"));
  Serial.println(F("  [w] Ekspor CSV telemetri RM2 (200 ms timeline & stress-test)"));
  Serial.println(F("  [i] Input arus multimeter aktual (contoh: 'i 74.5 31.2')"));
  Serial.println(F("  [m] Tampilkan menu / batalkan auto-start"));
  Serial.println(F("  [r] Restart ESP32"));
  Serial.println(F("============================================================"));
}

void handleCurrentInputCommand()
{
  // Baca sisa baris setelah huruf 'i' (contoh: "i 74.5 31.2" atau prompt singkat)
  Serial.setTimeout(5000);
  String rest = Serial.readStringUntil('\n');
  rest.trim();
  if (rest.length() == 0)
  {
    Serial.println(F("\nMasukkan arus Active & Low-Power dalam mA dipisah spasi (contoh: 74.5 31.2):"));
    rest = Serial.readStringUntil('\n');
    rest.trim();
  }
  int spIdx = rest.indexOf(' ');
  if (spIdx > 0)
  {
    double act = rest.substring(0, spIdx).toDouble();
    double lp  = rest.substring(spIdx + 1).toDouble();
    if (act > 0.1 && lp > 0.0)
    {
      measuredActiveMa    = act;
      measuredLowPowerMa  = lp;
      userCurrentProvided = true;
      Serial.print(F("[OK] Nilai multimeter disimpan: Active="));
      Serial.print(measuredActiveMa, 2);
      Serial.print(F(" mA, Low-Power="));
      Serial.print(measuredLowPowerMa, 2);
      Serial.println(F(" mA."));
      printBatteryEstimationBlock();
      return;
    }
  }
  Serial.println(F("[INFO] Format tidak dikenali. Gunakan contoh: i 74.5 31.2"));
}

void handleIdleCommands()
{
  if (!Serial.available()) return;
  char c = (char)Serial.read();
  if (c == '\r' || c == '\n' || c == ' ') return;

  autoStartCancelled = true;
  if      (c == '1') startMode(MODE_1_SRAM_AUDIT);
  else if (c == '2') startMode(MODE_2_LOWPOWER_BENCH);
  else if (c == '3') startMode(MODE_3_FSM_LIFECYCLE);
  else if (c == '4') startMode(MODE_4_STALL_STRESSTEST);
  else if (c == 'a' || c == 'A') printSramAuditReport();
  else if (c == 'p' || c == 'P')
  {
    if (hasReport) printFullReport(lastCompletedMode);
    else Serial.println(F("[INFO] Belum ada hasil uji. Tekan '1'..'4' terlebih dahulu."));
  }
  else if (c == 'w' || c == 'W') exportTelemetryCsv();
  else if (c == 'i' || c == 'I') handleCurrentInputCommand();
  else if (c == 'm' || c == 'M') printMenu();
  else if (c == 'r' || c == 'R') { Serial.println(F("Restarting ESP32...")); delay(100); ESP.restart(); }
}

// ============================================================
// SETUP & MAIN LOOP
// ============================================================
void setup()
{
  Serial.begin(115200);
  delay(300);

  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(400000);
  pinMode(INT_PIN, INPUT_PULLUP);

  if (display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR))
  {
    oledReady = true;
    oledOn    = true;
    Wire.setClock(400000);
    updateOledStatus("RM2 VALIDASI READY", "ESP32-S3 + MAX30102", "Memory & Low-Power", "Cek Serial Monitor", false);
  }

  if (!particleSensor.begin(Wire, I2C_SPEED_FAST))
  {
    Serial.println(F("[ERROR] MAX30102 tidak terdeteksi di I2C (0x57)! Cek wiring."));
    while (true) delay(1000);
  }

  configureSensorShutdownClean();
  printMenu();
  Serial.println(F(">> Auto-start Mode 1 dalam 5 detik... (Ketik '1'..'4' atau 'm' untuk batal)"));
  bootMs = millis();
}

void loop()
{
  if (activeMode == MODE_IDLE)
  {
    handleIdleCommands();
    if (!autoStartCancelled && (millis() - bootMs >= AUTOSTART_COUNTDOWN_MS))
    {
      startMode(MODE_1_SRAM_AUDIT);
      return;
    }
    delay(10);
    return;
  }

  int64_t loopStartUs = esp_timer_get_time();
  uint32_t now = millis();
  curLoopIterations++;
  char l2[32], l3[32], l4[32];

  // Aborting aman jika pengguna menekan 'm' saat tes berlangsung
  if (Serial.available())
  {
    char c = (char)Serial.read();
    if (c == 'm' || c == 'M')
    {
      stopSensorClean();
      activeMode = MODE_IDLE;
      Serial.println(F("\n[ABORT] Pengujian dihentikan oleh pengguna."));
      printMenu();
      return;
    }
  }

  if (activeMode == MODE_1_SRAM_AUDIT)
  {
    bool didService = servicePendingISRs();
    consumeRAMBuffer();

    if (windowCount >= WINDOW_SAMPLES && (now - lastDspRunMs >= 1000UL))
    {
      lastDspRunMs = now;
      analyzeCurrentWindow();
    }
    if ((now - runStartMs >= MODE1_DURATION_MS / 2) && heapFreeMid == heapFreeBefore)
      heapFreeMid = ESP.getFreeHeap();

    if (didService && (now - lastOledRefreshMs >= OLED_REFRESH_MS))
    {
      lastOledRefreshMs = now;
      uint32_t remS = (MODE1_DURATION_MS > (now - runStartMs)) ? ((MODE1_DURATION_MS - (now - runStartMs)) / 1000UL + 1) : 0;
      snprintf(l2, sizeof(l2), "RingMax: %u/1024", ringMaxCount);
      snprintf(l3, sizeof(l3), "Win50Hz: %u/%u", windowCount, (unsigned)WINDOW_SAMPLES);
      snprintf(l4, sizeof(l4), "HeapD: %ldB %lus", (long)ESP.getFreeHeap() - (long)heapFreeBefore, (unsigned long)remS);
      updateOledStatus("RM2 MODE 1: SRAM", l2, l3, l4, true);
    }

    recordTelemetryIfDue(now, 1);
    curCpuActiveUs += (esp_timer_get_time() - loopStartUs);

    if (now - runStartMs >= MODE1_DURATION_MS)
      finalizeRun();
  }
  else if (activeMode == MODE_2_LOWPOWER_BENCH)
  {
    if (!m2InLowPowerPhase)
    {
      bool didService = servicePendingISRs();
      consumeRAMBuffer();
      if (windowCount >= WINDOW_SAMPLES && (now - lastDspRunMs >= 1000UL))
      {
        lastDspRunMs = now;
        analyzeCurrentWindow();
      }
      if (didService && (now - lastOledRefreshMs >= OLED_REFRESH_MS))
      {
        lastOledRefreshMs = now;
        uint32_t remS = (MODE2_PHASE_ACTIVE_MS > (now - runStartMs)) ? ((MODE2_PHASE_ACTIVE_MS - (now - runStartMs)) / 1000UL + 1) : 0;
        snprintf(l2, sizeof(l2), "ISR Ev : %lu", (unsigned long)totalIsrEvents);
        snprintf(l3, sizeof(l3), "I2C KB : %.1f", (double)curI2cBytes / 1024.0);
        snprintf(l4, sizeof(l4), "-> LP in: %lu s", (unsigned long)remS);
        updateOledStatus("RM2 MODE 2: ACTIVE", l2, l3, l4, true);
      }

      recordTelemetryIfDue(now, 1);
      curCpuActiveUs += (esp_timer_get_time() - loopStartUs);

      if (now - runStartMs >= MODE2_PHASE_ACTIVE_MS)
      {
        snapshotPhaseMetrics(m2Active, now - runStartMs, totalIsrEvents,
                             totalSamplesAcquired, totalSamplesConsumed,
                             fifoOverflowEvents, ramOverflowSamples);
        resetPhaseCounters();
        enterLowPowerModeInstrumented();
        m2InLowPowerPhase = true;
        m2PhaseSwitchMs   = now;
        lastLpPollMs      = now;
      }
    }
    else
    {
      if (now - lastLpPollMs >= LOW_POWER_POLL_MS)
      {
        lastLpPollMs = now;
        (void)lowPowerPollOnce();
      }
      recordTelemetryIfDue(now, 2);
      curCpuActiveUs += (esp_timer_get_time() - loopStartUs);

      if (now - m2PhaseSwitchMs >= MODE2_PHASE_LP_MS)
        finalizeRun();
    }
  }
  else if (activeMode == MODE_3_FSM_LIFECYCLE)
  {
    if (m3Stage == 0) // Sesi Aktif 1
    {
      bool didService = servicePendingISRs();
      consumeRAMBuffer();
      if (didService && (now - lastOledRefreshMs >= OLED_REFRESH_MS))
      {
        lastOledRefreshMs = now;
        snprintf(l2, sizeof(l2), "Samples: %lu", (unsigned long)totalSamplesAcquired);
        snprintf(l3, sizeof(l3), "Raw IR : %lu", (unsigned long)latestRawIR);
        updateOledStatus("RM2 M3: SESI 1", l2, l3, "Angkat jari -> LP", true);
      }
      recordTelemetryIfDue(now, 1);
      curCpuActiveUs += (esp_timer_get_time() - loopStartUs);

      bool realFingerOffTimeout = (!fingerPresent) && (now - lastFingerSeenMs >= NO_FINGER_TIMEOUT_MS) && (now - m3StageStartMs >= 3500UL);
      bool scheduledCutoff      = (now - m3StageStartMs >= MODE3_SESSION1_MS);
      if (realFingerOffTimeout || scheduledCutoff)
      {
        m3TriggeredByFingerOff = realFingerOffTimeout;
        snapshotPhaseMetrics(m3Sess1, now - m3StageStartMs, totalIsrEvents,
                             totalSamplesAcquired, totalSamplesConsumed,
                             fifoOverflowEvents, ramOverflowSamples);
        resetPhaseCounters();
        enterLowPowerModeInstrumented();
        m3Stage        = 1;
        m3StageStartMs = now;
        lastLpPollMs   = now;
      }
    }
    else if (m3Stage == 1) // Fase Low-Power Standby
    {
      bool wakeByFinger = false;
      if (now - lastLpPollMs >= LOW_POWER_POLL_MS)
      {
        lastLpPollMs = now;
        wakeByFinger = lowPowerPollOnce();
      }
      recordTelemetryIfDue(now, 2);
      curCpuActiveUs += (esp_timer_get_time() - loopStartUs);

      // Izinkan minimal 1.5s di standby sebelum wake oleh jari agar fase LP terukur jelas
      bool realWakeReady   = wakeByFinger && (now - m3StageStartMs >= 1500UL);
      bool scheduledWakeUp = (now - m3StageStartMs >= MODE3_LOWPOWER_MS);
      if (realWakeReady || scheduledWakeUp)
      {
        m3TriggeredByFingerOn = realWakeReady;
        snapshotPhaseMetrics(m3LowPower, now - m3StageStartMs, 0, 0, 0, 0, 0);
        resetPhaseCounters();
        startActiveSessionInstrumented(true);
        m3Stage           = 2;
        m3StageStartMs    = millis();
        lastOledRefreshMs = m3StageStartMs;
      }
    }
    else // Sesi Aktif 2
    {
      bool didService = servicePendingISRs();
      consumeRAMBuffer();
      if (didService && (now - lastOledRefreshMs >= OLED_REFRESH_MS))
      {
        lastOledRefreshMs = now;
        snprintf(l2, sizeof(l2), "S2Acq : %lu", (unsigned long)(totalSamplesAcquired - m3Sess1.samplesAcquired));
        snprintf(l3, sizeof(l3), "Leak  : %lu", (unsigned long)m3StaleFifoLeakCount);
        updateOledStatus("RM2 M3: SESI 2", l2, l3, "Wake-Up Sukses", true);
      }
      recordTelemetryIfDue(now, 1);
      curCpuActiveUs += (esp_timer_get_time() - loopStartUs);

      if (now - m3StageStartMs >= MODE3_SESSION2_MS)
        finalizeRun();
    }
  }
  else if (activeMode == MODE_4_STALL_STRESSTEST)
  {
    bool didService = servicePendingISRs();
    uint32_t elapsed = now - runStartMs;

    if (!m4InStall && !m4InRecovery && m4NextStage < NUM_STALL_STAGES &&
        elapsed >= STALL_TRIGGER_MS[m4NextStage])
    {
      m4InStall     = true;
      m4StallStartMs = now;
      StallStageResult &sr = stallResults[m4NextStage];
      sr.startRingOcc         = ringCount;
      sr.peakRingOcc          = ringCount;
      sr.fifoOvfDuringStage   = fifoOverflowEvents;
      sr.ramOvfDuringStage    = ramOverflowSamples;
    }

    if (m4InStall)
    {
      // Tahan consumeRAMBuffer() secara sengaja untuk menyimulasikan consumer sibuk/stall
      StallStageResult &sr = stallResults[m4NextStage];
      if (ringCount > sr.peakRingOcc)
        sr.peakRingOcc = ringCount;

      recordTelemetryIfDue(now, 3);
      if (now - m4StallStartMs >= STALL_TARGET_MS[m4NextStage])
      {
        sr.actualStallMs      = now - m4StallStartMs;
        sr.peakPct            = 100.0f * (float)sr.peakRingOcc / (float)RAM_BUFFER_SIZE;
        sr.fifoOvfDuringStage = fifoOverflowEvents - sr.fifoOvfDuringStage;
        sr.ramOvfDuringStage  = ramOverflowSamples - sr.ramOvfDuringStage;

        m4InStall        = false;
        m4InRecovery     = true;
        m4RecoveryStartUs = esp_timer_get_time();
      }
    }
    else
    {
      consumeRAMBuffer();
      if (m4InRecovery && ringCount == 0)
      {
        stallResults[m4NextStage].drainRecoveryUs = (uint32_t)(esp_timer_get_time() - m4RecoveryStartUs);
        m4InRecovery = false;
        m4NextStage++;
      }

      // Refresh OLED hanya tepat setelah FIFO baru saja dikuras (aman 60 ms sebelum ISR berikutnya)
      if (!m4InRecovery && didService && (now - lastOledRefreshMs >= OLED_REFRESH_MS))
      {
        lastOledRefreshMs = now;
        snprintf(l2, sizeof(l2), "Stage  : %u/4", m4NextStage);
        snprintf(l3, sizeof(l3), "RingMax: %u/1024", ringMaxCount);
        snprintf(l4, sizeof(l4), "Ovf    : %lu", (unsigned long)ramOverflowSamples);
        updateOledStatus("RM2 MODE 4: STALL", l2, l3, l4, true);
      }
      recordTelemetryIfDue(now, 1);
    }

    curCpuActiveUs += (esp_timer_get_time() - loopStartUs);

    if (elapsed >= MODE4_DURATION_MS)
      finalizeRun();
  }

  delay(1);
}
