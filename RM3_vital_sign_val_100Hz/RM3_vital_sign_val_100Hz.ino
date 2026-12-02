// ============================================================
// RM4 HUMAN SUBJECT VALIDATION FIRMWARE (100 Hz BP PIPELINE)
// ESP32-S3 + MAX30102 + SSD1306 OLED
//
// Struktur program diadopsi dari Prototype_Final.ino
// (Spot-check 30 detik, OLED, Low Power, Finger Detection)
//
// PARAMETER PERCOBAAN (1x TRIAL PER KONDISI):
//   Normal        : N
//   After walking : W
//   After Running : R
//   Total = 3 trials per subject (1x trial per kondisi)
//
// ACQUISITION & PROCESSING DUAL PIPELINE:
//   MAX30102 Sampling Fisik: 400 Hz (Sample Rate = 400 Hz, Pulse Width = 411 us)
//      -> FIFO A_FULL (24 unread samples)
//      -> GPIO4 FALLING hardware interrupt
//      -> ISR timestamp (esp_timer_get_time)
//      -> FIFO batch read (24 samples/event) -> Ring RAM buffer
//      |
//      +---> [PIPELINE 1: BLOOD PRESSURE (NATIVE 100 Hz)]
//      |     -> Desimasi 4x (400 Hz / 4 = 100 Hz) via bpPush400()
//      |     -> Ring Buffer IR 30 detik = 3000 sampel @ 100 Hz
//      |     -> Inversi polaritas IR (puncak sistolik ke atas) & buang 2 detik awal (2800 sampel)
//      |     -> Zero-phase 2nd-order Butterworth (LPF 6 Hz + HPF 0.5 Hz @ 100 Hz, filtfilt)
//      |     -> Min-Max normalisasi (0..1)
//      |     -> Deteksi puncak & lembah adaptif (refractory 0.33s = 33 sampel)
//      |     -> Ekstraksi fitur beat-by-beat (HR, SV via Simpson, PW 50%, PVI)
//      |     -> Matriks 8x4 (8 segmen berurutan) -> Z-score
//      |     -> CAE (TFLite Micro) -> SBP & DBP (rata-rata 5 prediksi terakhir)
//      |
//      +---> [PIPELINE 2: HR, SpO2, & RESPIRATORY RATE (50 Hz)]
//            -> 2nd-order Butterworth LPF Fc=10 Hz @ 400 Hz
//            -> Desimasi 8x (400 Hz / 8 = 50 Hz)
//            -> Window 30 detik = 1500 sampel RED + IR @ 50 Hz
//            -> E7.7 Frozen Heart Rate & Robust Per-Beat Ratio-of-Ratios SpO2
//            -> DWT db2 L4 (65 features) + 1D CNN Full INT8 Respiratory Rate (RR)
// ============================================================

#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include "MAX30105.h"
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include "esp_sleep.h"
#include "esp_timer.h"

// ============================================================
// BP-CAE (estimasi SBP/DBP), versi PPG 100 Hz (Desimasi 4x) - lihat bp_cae.h
// ============================================================
#define BP_USE_INT8_MODEL 0   // 0 = float32 (hasil sama persis dengan Python), 1 = int8
#define BP_INVERT_IR      1   // IR MAX30102 dibalik agar puncak sistolik menghadap ke atas
#define BP_DEBUG_CSV      1   // cetak fitur & prediksi per segmen saat trial selesai
#include "bp_cae.h"

// ============================================================
// ML RESPIRATORY RATE CONFIGURATION (1D CNN Full INT8)
// Memerlukan library 'TensorFlowLite_ESP32' terinstal di Arduino IDE.
// Setel ke 1 untuk mengaktifkan model ML, atau 0 untuk menonaktifkan.
// ============================================================
#define ENABLE_ML_RESPIRATORY_RATE 1

#if ENABLE_ML_RESPIRATORY_RATE
  #include <algorithm>
  #include <stdint.h>
  #include <esp_heap_caps.h>
  #include <TensorFlowLite_ESP32.h>
  #include "tensorflow/lite/c/common.h"
  #include "tensorflow/lite/micro/all_ops_resolver.h"
  #include "tensorflow/lite/micro/micro_error_reporter.h"
  #include "tensorflow/lite/micro/micro_interpreter.h"
  #include "tensorflow/lite/schema/schema_generated.h"
  #include "model_data.h"
#endif

// ============================================================
// PIN CONFIGURATION
// ============================================================
#define I2C_SDA       8
#define I2C_SCL       9
#define INT_PIN       4

// ============================================================
// OLED CONFIGURATION
// ============================================================
#define OLED_WIDTH     128
#define OLED_HEIGHT     64
#define OLED_ADDR     0x3C

Adafruit_SSD1306 display(OLED_WIDTH, OLED_HEIGHT, &Wire, -1);
bool oledReady = false;
bool oledOn = true;

// ============================================================
// MAX30102 REGISTERS
// ============================================================
#define MAX30102_ADDR      0x57
#define REG_INT_STATUS_1   0x00
#define REG_INT_ENABLE_1   0x02
#define REG_FIFO_WR_PTR    0x04
#define REG_FIFO_OVF       0x05
#define REG_FIFO_RD_PTR    0x06
#define REG_FIFO_DATA      0x07
#define REG_FIFO_CONFIG    0x08
#define REG_MODE_CONFIG    0x09

// ============================================================
// ESTABLISHED ACQUISITION CONFIGURATION
// ============================================================
#define SAMPLE_RATE_HZ       400
#define SAMPLE_PERIOD_US     2500
#define FIFO_BATCH           24
#define EXPECTED_EVENT_US    60000
#define LED_BRIGHTNESS       40

// MAX30102 setup arguments used in the validated chain.
#define SENSOR_AVERAGING     1
#define SENSOR_LED_MODE      2
#define SENSOR_PULSE_WIDTH   411
#define SENSOR_ADC_RANGE     4096

// ============================================================
// ISR + RAM BUFFER
// ============================================================
#define ISR_QUEUE_SIZE       128
#define RAM_BUFFER_SIZE      1024

volatile int64_t isrTimestampQueue[ISR_QUEUE_SIZE];
volatile uint16_t isrQueueWrite = 0;
volatile uint16_t isrQueueRead = 0;
volatile uint16_t isrQueueCount = 0;
volatile uint32_t totalIsrEvents = 0;
volatile uint32_t isrQueueOverflow = 0;

struct PPGSample
{
  int64_t timestamp_us;
  uint32_t red;
  uint32_t ir;
  uint32_t sampleIndex;
};

PPGSample ringBuffer[RAM_BUFFER_SIZE];
uint16_t ringWrite = 0;
uint16_t ringRead = 0;
uint16_t ringCount = 0;
uint16_t ringMaxCount = 0;

uint32_t nextSampleIndex = 0;

uint32_t fifoReadFailures = 0;
uint32_t fifoOverflowEvents = 0;
uint32_t fifoOverflowCounterSum = 0;
uint32_t totalSamplesAcquired = 0;
uint32_t totalSamplesConsumed = 0;
uint32_t totalSamplesStored = 0;
uint32_t ramOverflowSamples = 0;

// ============================================================
// ISR TIMING / JITTER
// ============================================================
uint32_t timingIntervals = 0;
int64_t lastISRTime = 0;
double sumDeltaUs = 0.0;
double sumDeltaSqUs = 0.0;
int64_t minDeltaUs = 0;
int64_t maxDeltaUs = 0;
int64_t minJitterUs = 0;
int64_t maxJitterUs = 0;

// ============================================================
// RAW FINGER DETECTION
//
// Berdasarkan kalibrasi empiris enclosure prototype terbaru:
// - LED 40 (Active Mode)   : NO_FINGER_MAX =  7.518, FINGER_MIN = 137.948 (Midpoint = 72.733)
// - LED 4  (Low Power Mode): NO_FINGER_MAX =    527, FINGER_MIN =   8.754 (Midpoint =  4.640)
// ============================================================
#define FINGER_IR_THRESHOLD_ON       72000UL  // Schmitt trigger ON (aman di atas housing 7.518 & di bawah jari 137.948)
#define FINGER_IR_THRESHOLD_OFF      50000UL  // Schmitt trigger OFF (histeresis 22.000 count, aman di atas housing 7.518)
#define FINGER_OFF_CONFIRM_SAMPLES    20UL    // Debounce lepas jari: 50 ms @ 400 Hz
#define NO_FINGER_TIMEOUT_MS         3000UL   // Timeout tanpa jari -> masuk low power (3 detik)

#define LOW_POWER_LED_BRIGHTNESS         4
#define LOW_POWER_FINGER_IR_THRESHOLD  4640UL // Ambang bangun (aman di atas housing 527 & di bawah jari 8.754)
#define LOW_POWER_FINGER_CONFIRM_SAMPLES 20UL

uint32_t lastFingerSeenMs = 0;
bool fingerPresent = false;
uint32_t fingerOffDropSamples = 0;
uint32_t latestRawIR = 0;
uint32_t latestRawRed = 0;

// ============================================================
// 400 Hz -> 50 Hz PREPROCESSING
// ============================================================
#define DECIMATION_FACTOR        8
#define OUTPUT_RATE_HZ           50
#define FILTER_WARMUP_SAMPLES    5

const float COEF_B0 = 0.0055427172f;
const float COEF_B1 = 0.0110854344f;
const float COEF_B2 = 0.0055427172f;
const float COEF_A1 = -1.7786317778f;
const float COEF_A2 = 0.8008026467f;

class BiquadLowPass
{
public:
  float x1 = 0.0f;
  float x2 = 0.0f;
  float y1 = 0.0f;
  float y2 = 0.0f;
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

    float y =
      COEF_B0 * x +
      COEF_B1 * x1 +
      COEF_B2 * x2 -
      COEF_A1 * y1 -
      COEF_A2 * y2;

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
// 30-SECOND SPOT-CHECK WINDOW
// 30 seconds @ 50 Hz = 1500 samples.
// ============================================================
#define ML_WINDOW_SECONDS  30
#define WINDOW_SAMPLES     (OUTPUT_RATE_HZ * ML_WINDOW_SECONDS)

float windowRed[WINDOW_SAMPLES];
float windowIR[WINDOW_SAMPLES];
int64_t windowTs[WINDOW_SAMPLES];
uint32_t windowSampleIndex[WINDOW_SAMPLES];

uint16_t windowWrite = 0;
uint16_t windowCount = 0;

// Linearized copy used by E7.7 analysis.
static float analysisRed[WINDOW_SAMPLES];
static float analysisIR[WINDOW_SAMPLES];
static int64_t analysisTs[WINDOW_SAMPLES];

// ============================================================
// HR / SpO2 FILTERS @ 50 Hz
// Same coefficients used in E6E/E7.7.
// ============================================================
const float HR_HP_B0 = 0.93969291f;
const float HR_HP_B1 = -1.87938583f;
const float HR_HP_B2 = 0.93969291f;
const float HR_HP_A1 = -1.87574557f;
const float HR_HP_A2 = 0.88302609f;

const float HR_LP_B0 = 0.02785977f;
const float HR_LP_B1 = 0.05571953f;
const float HR_LP_B2 = 0.02785977f;
const float HR_LP_A1 = -1.47548044f;
const float HR_LP_A2 = 0.58691951f;

class BiquadGeneric
{
public:
  float b0, b1, b2, a1, a2;
  float x1 = 0.0f, x2 = 0.0f;
  float y1 = 0.0f, y2 = 0.0f;
  bool initialized = false;

  BiquadGeneric(float _b0, float _b1, float _b2,
                float _a1, float _a2)
    : b0(_b0), b1(_b1), b2(_b2), a1(_a1), a2(_a2) {}

  void prime(float inputValue, float outputValue)
  {
    x1 = x2 = inputValue;
    y1 = y2 = outputValue;
    initialized = true;
  }

  float process(float x)
  {
    if (!initialized) prime(x, 0.0f);

    float y =
      b0 * x + b1 * x1 + b2 * x2 -
      a1 * y1 - a2 * y2;

    x2 = x1;
    x1 = x;
    y2 = y1;
    y1 = y;
    return y;
  }
};

class MovingAverage5
{
public:
  float buf[5] = {0, 0, 0, 0, 0};
  uint8_t idx = 0;
  uint8_t count = 0;
  float sum = 0.0f;

  float process(float x)
  {
    if (count < 5)
    {
      buf[idx] = x;
      sum += x;
      count++;
      idx = (idx + 1) % 5;
      return sum / (float)count;
    }

    sum -= buf[idx];
    buf[idx] = x;
    sum += x;
    idx = (idx + 1) % 5;
    return sum / 5.0f;
  }
};

// ============================================================
// FROZEN E7.7 PARAMETERS FOR 30-SECOND SPOT CHECK
// ============================================================
#define E77_SOURCE_SKIP_SAMPLES        100   // 2 s @ 50 Hz
#define E77_BP_SETTLE_SAMPLES          100   // additional 2 s
#define E77_MIN_IBI_SAMPLES             20   // 400 ms
#define E77_MAX_IBI_SAMPLES             75   // 1500 ms
#define E77_REFRACTORY_SAMPLES          20   // 400 ms
#define E77_PEAK_HALF_WINDOW            12
#define E77_PROM_HALF_WINDOW             6
#define E77_PROM_FRACTION             0.08f
#define E77_PROM_FLOOR                  3.0f
#define E77_PEAK_THRESHOLD_FRACTION    0.10f
#define E77_MAX_PEAKS                  150   // menampung detak hingga 250 BPM pada durasi 30 detik
#define E77_MOVING_AVG_LENGTH            5
#define E77_PULSE_SEARCH_HALF_WINDOW     4
#define E77_AC_MIN_RATIO              0.25
#define E77_AC_MAX_RATIO              2.50
#define E77_MIN_R                     0.10
#define E77_MAX_R                     2.00
#define E77_MAD_MULTIPLIER             3.5
#define E77_MIN_R_DEVIATION            0.05
#define MIN_VALID_ROBUST_BEATS            5

static uint16_t e77Peaks[E77_MAX_PEAKS];
static float e77PeakAmp[E77_MAX_PEAKS];
static float e77BpIR[WINDOW_SAMPLES];
static float e77SmoothIR[WINDOW_SAMPLES];
static double e77R[E77_MAX_PEAKS];
static double e77Sp[E77_MAX_PEAKS];
static double e77Bpm[E77_MAX_PEAKS];
static double e77ACRed[E77_MAX_PEAKS];
static double e77ACIR[E77_MAX_PEAKS];
static double e77ScreenedR[E77_MAX_PEAKS];
static double e77ScreenedSp[E77_MAX_PEAKS];
static double e77ScreenedBpm[E77_MAX_PEAKS];
static double e77RobustR[E77_MAX_PEAKS];
static double e77RobustBpm[E77_MAX_PEAKS];
static double e77SortA[E77_MAX_PEAKS];
static double e77SortB[E77_MAX_PEAKS];
static double e77SortC[E77_MAX_PEAKS];

// ============================================================
// SPOT-CHECK & FINAL RESULT LOCK STATE
// ============================================================
bool resultValid = false;
double liveHR = NAN;
double liveSpO2 = NAN;
double liveRR = NAN;
uint16_t liveRobustBeats = 0;

// Hasil akhir terkunci setelah 30 detik valid
bool resultLocked = false;
double lockedHR = NAN;
double lockedSpO2 = NAN;
double lockedRR = NAN;
uint16_t lockedBeats = 0;
double lockedSBP = NAN;
double lockedDBP = NAN;
BPResult lockedBP = {false, NAN, NAN, 0, 0, 0, 0, false};

uint32_t lastAnalysisMs = 0;
uint32_t lastOledUpdateMs = 0;

// ============================================================
// LOW-POWER STATE
// ============================================================
bool lowPowerMode = false;
uint32_t lowPowerFingerHighSamples = 0;

// ============================================================
// RM4 HUMAN SUBJECT VALIDATION METADATA
// ============================================================
#define DEFAULT_SUBJECT_ID "S01"
#define RM4_TRIAL_COUNT 3

struct RM4SystemResult
{
  bool valid;
  double hrBpm;
  double spo2Pct;
  double rrBpm;
  uint16_t robustBeats;
  uint16_t screenedBeats;
  double meanR;
  double stdR;
  double perBeatSpO2Mean;
  double perBeatSpO2Std;
  uint16_t samples50Hz;
};

struct RM4ReferenceResult
{
  bool entered;
  double hrBpm;
  double spo2Pct;
  double sbp;
  double dbp;
  double rrBpm;
};

struct RM4SystemExtra
{
  double sbp;
  double dbp;
  double rrBpm;
};

struct RM4TrialMeta
{
  char condition[20];  // Normal, After walking, After Running
  uint8_t trialNumber;
  bool active;
};

char rm4SubjectId[16] = DEFAULT_SUBJECT_ID;

RM4SystemResult rm4System = {false, NAN, NAN, NAN, 0, 0, NAN, NAN, NAN, NAN, 0};
RM4ReferenceResult rm4Reference = {false, NAN, NAN, NAN, NAN, NAN};
RM4SystemExtra rm4SystemExtra = {NAN, NAN, NAN};
RM4TrialMeta rm4Meta = {{0}, 0, false};

bool rm4TrialRunning = false;
bool rm4WaitingForReference = false;
String rm4SerialLine;

// ============================================================
// SENSOR
// ============================================================
MAX30105 particleSensor;

// ============================================================
// FORWARD DECLARATIONS
// ============================================================
void resetFIFO();
void resetAcquisitionState();
void startSensorFromShutdown();
void attachSensorInterrupt();
void detachSensorInterrupt();
void servicePendingISRs();
void consumeRAMBuffer();
void processFilteredSample(const PPGSample &sample);
void analyzeCurrentWindow();
void updateOLED(bool force = false);
void enterLowPowerMode();
void lowPowerService();
void rm4FinishTrial();
void rm4PromptReference();

#if ENABLE_ML_RESPIRATORY_RATE
bool setupTFLite();
float estimateRespiratoryRate(const float* rawPpg50Hz);
#endif

// ============================================================
// DEBUG
// ============================================================
#define DEBUG_SERIAL 0

#if DEBUG_SERIAL
  #define DBG_PRINT(x)      Serial.print(x)
  #define DBG_PRINTLN(x)   Serial.println(x)
#else
  #define DBG_PRINT(x)
  #define DBG_PRINTLN(x)
#endif

// ============================================================
// RM4 HELPERS
// ============================================================
static void rm4ResetReference()
{
  rm4Reference.entered = false;
  rm4Reference.hrBpm = NAN;
  rm4Reference.spo2Pct = NAN;
  rm4Reference.sbp = NAN;
  rm4Reference.dbp = NAN;
  rm4Reference.rrBpm = NAN;
  rm4SystemExtra.sbp = NAN;
  rm4SystemExtra.dbp = NAN;
  rm4SystemExtra.rrBpm = NAN;
}

static bool rm4ValidNumber(double x)
{
  return isfinite(x) && x >= 0.0;
}

// Validasi command trial: N / W / R -> 1x trial per kondisi
static bool rm4ValidCommandTrial(const String &s, char &condition, uint8_t &trial)
{
  if (s.length() == 1)
  {
    condition = (char)toupper((unsigned char)s.charAt(0));
    if (condition == 'N' || condition == 'W' || condition == 'R')
    {
      trial = 1;
      return true;
    }
    return false;
  }
  if (s.length() == 2)
  {
    condition = (char)toupper((unsigned char)s.charAt(0));
    char t = s.charAt(1);
    if (condition != 'N' && condition != 'W' && condition != 'R') return false;
    if (t == '1')
    {
      trial = 1;
      return true;
    }
    return false;
  }
  return false;
}

static const char* rm4ConditionName(char conditionChar)
{
  switch (conditionChar)
  {
    case 'N': return "Normal";
    case 'W': return "After walking";
    case 'R': return "After Running";
    default:  return "Unknown";
  }
}

// ============================================================
// REGISTER ACCESS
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

  if (Wire.requestFrom((uint8_t)MAX30102_ADDR, (uint8_t)1) != 1)
    return 0xFF;

  return Wire.read();
}

// ============================================================
// ISR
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
}

// ============================================================
// FIFO / RAM
// ============================================================
void resetFIFO()
{
  writeRegister8(REG_FIFO_WR_PTR, 0x00);
  writeRegister8(REG_FIFO_OVF, 0x00);
  writeRegister8(REG_FIFO_RD_PTR, 0x00);
}

void resetWindow()
{
  bpReset();
  windowWrite = 0;
  windowCount = 0;
  for (uint16_t i = 0; i < WINDOW_SAMPLES; i++)
  {
    windowRed[i] = 0.0f;
    windowIR[i] = 0.0f;
    windowTs[i] = 0;
    windowSampleIndex[i] = 0;
  }
}

void resetFilters()
{
  redFilter.reset();
  irFilter.reset();
  warmupCount = 0;
  filterWarmupComplete = false;
  decimationPhase = 0;
}

void resetAcquisitionState()
{
  noInterrupts();
  isrQueueWrite = 0;
  isrQueueRead = 0;
  isrQueueCount = 0;
  isrQueueOverflow = 0;
  totalIsrEvents = 0;
  interrupts();

  ringWrite = 0;
  ringRead = 0;
  ringCount = 0;
  ringMaxCount = 0;

  nextSampleIndex = 0;
  fifoReadFailures = 0;
  fifoOverflowEvents = 0;
  fifoOverflowCounterSum = 0;
  totalSamplesAcquired = 0;
  totalSamplesConsumed = 0;
  totalSamplesStored = 0;
  ramOverflowSamples = 0;

  timingIntervals = 0;
  lastISRTime = 0;
  sumDeltaUs = 0.0;
  sumDeltaSqUs = 0.0;
  minDeltaUs = 0;
  maxDeltaUs = 0;
  minJitterUs = 0;
  maxJitterUs = 0;

  fingerPresent = false;
  lastFingerSeenMs = millis();
  lowPowerFingerHighSamples = 0;
  fingerOffDropSamples = 0;

  resetWindow();
  resetFilters();

  resultValid = false;
  liveHR = NAN;
  liveSpO2 = NAN;
  liveRobustBeats = 0;
  resultLocked = false;
  lockedHR = NAN;
  lockedSpO2 = NAN;
  lockedSBP = NAN;
  lockedDBP = NAN;
  lockedBP.valid = false;
  lastAnalysisMs = 0;
}

bool readOneFifoSample(uint32_t &red, uint32_t &ir)
{
  Wire.beginTransmission(MAX30102_ADDR);
  Wire.write(REG_FIFO_DATA);
  if (Wire.endTransmission(false) != 0)
    return false;

  if (Wire.requestFrom((uint8_t)MAX30102_ADDR, (uint8_t)6) != 6)
    return false;

  uint8_t redMSB = Wire.read();
  uint8_t redMID = Wire.read();
  uint8_t redLSB = Wire.read();
  uint8_t irMSB = Wire.read();
  uint8_t irMID = Wire.read();
  uint8_t irLSB = Wire.read();

  red = ((uint32_t)redMSB << 16) |
        ((uint32_t)redMID << 8) |
        redLSB;
  ir = ((uint32_t)irMSB << 16) |
       ((uint32_t)irMID << 8) |
       irLSB;

  red &= 0x3FFFF;
  ir  &= 0x3FFFF;
  return true;
}

uint8_t readFIFOBlock(uint32_t red[24], uint32_t ir[24])
{
  uint8_t n = 0;
  for (uint8_t i = 0; i < FIFO_BATCH; i++)
  {
    if (!readOneFifoSample(red[n], ir[n]))
      break;
    n++;
  }
  return n;
}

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
  if (ringCount == 0)
    return false;

  sample = ringBuffer[ringRead];
  ringRead = (ringRead + 1) % RAM_BUFFER_SIZE;
  ringCount--;
  totalSamplesConsumed++;
  return true;
}

// ============================================================
// SERVICE ONE ISR EVENT
// ============================================================
bool serviceOneISR(int64_t eventTimestamp)
{
  if (lastISRTime != 0)
  {
    int64_t dt = eventTimestamp - lastISRTime;
    if (dt > 0)
    {
      if (timingIntervals == 0)
      {
        minDeltaUs = dt;
        maxDeltaUs = dt;
        minJitterUs = dt - EXPECTED_EVENT_US;
        maxJitterUs = dt - EXPECTED_EVENT_US;
      }
      else
      {
        minDeltaUs = min(minDeltaUs, dt);
        maxDeltaUs = max(maxDeltaUs, dt);
        minJitterUs = min(minJitterUs, dt - EXPECTED_EVENT_US);
        maxJitterUs = max(maxJitterUs, dt - EXPECTED_EVENT_US);
      }

      sumDeltaUs += (double)dt;
      sumDeltaSqUs += (double)dt * (double)dt;
      timingIntervals++;
    }
  }
  lastISRTime = eventTimestamp;

  uint8_t ovf = readRegister8(REG_FIFO_OVF);
  if (ovf > 0)
  {
    fifoOverflowEvents++;
    fifoOverflowCounterSum += ovf;
  }

  uint32_t red[24];
  uint32_t ir[24];
  uint8_t samplesRead = readFIFOBlock(red, ir);

  // Selalu baca STATUS untuk membersihkan flag interupsi pada sensor
  readRegister8(REG_INT_STATUS_1);

  if (samplesRead != FIFO_BATCH)
  {
    fifoReadFailures++;
    return false;
  }

  totalSamplesAcquired += samplesRead;

  for (uint8_t i = 0; i < samplesRead; i++)
  {
    PPGSample s;
    s.timestamp_us = eventTimestamp -
                     (int64_t)(samplesRead - 1 - i) * SAMPLE_PERIOD_US;
    s.red = red[i];
    s.ir = ir[i];
    s.sampleIndex = nextSampleIndex++;
    pushRAM(s);
  }

  return true;
}

void servicePendingISRs()
{
  while (true)
  {
    int64_t ts = 0;
    bool available = false;

    noInterrupts();
    if (isrQueueCount > 0)
    {
      ts = isrTimestampQueue[isrQueueRead];
      isrQueueRead = (isrQueueRead + 1) % ISR_QUEUE_SIZE;
      isrQueueCount--;
      available = true;
    }
    interrupts();

    if (!available)
      break;

    serviceOneISR(ts);
  }

  // Safety watchdog (identik RM4_vital_sign_validation):
  // jika pin INT tertahan LOW dan antrean kosong, bersihkan flag status
  if (digitalRead(INT_PIN) == LOW && isrQueueCount == 0)
  {
    readRegister8(REG_INT_STATUS_1);
  }
}

// ============================================================
// PROCESSING
// ============================================================
uint32_t median5(uint32_t v[5])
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

void append50Hz(float filteredRed, float filteredIR, int64_t ts,
                uint32_t sampleIndex)
{
  windowRed[windowWrite] = filteredRed;
  windowIR[windowWrite] = filteredIR;
  windowTs[windowWrite] = ts;
  windowSampleIndex[windowWrite] = sampleIndex;

  windowWrite = (windowWrite + 1) % WINDOW_SAMPLES;
  if (windowCount < WINDOW_SAMPLES)
    windowCount++;
}

void processFilteredSample(const PPGSample &sample)
{
  if (resultLocked)
    return;

  if (!filterWarmupComplete)
  {
    warmupRed[warmupCount] = sample.red;
    warmupIR[warmupCount] = sample.ir;
    warmupCount++;

    if (warmupCount < FILTER_WARMUP_SAMPLES)
      return;

    uint32_t medRed = median5(warmupRed);
    uint32_t medIR = median5(warmupIR);
    redFilter.prime((float)medRed);
    irFilter.prime((float)medIR);
    filterWarmupComplete = true;

    decimationPhase = FILTER_WARMUP_SAMPLES % DECIMATION_FACTOR;
    return;
  }

  float filteredRed = redFilter.process((float)sample.red);
  float filteredIR = irFilter.process((float)sample.ir);

  if (!isfinite(filteredRed) || !isfinite(filteredIR))
    return;

  // Pipeline BP: Desimasi 4x (400 Hz -> 100 Hz) via bpPush400(), LPF 6 Hz & HPF 0.5 Hz di bp_cae.h
  bpPush400(filteredIR);

  if (decimationPhase == DECIMATION_FACTOR - 1)
  {
    decimationPhase = 0;
    append50Hz(filteredRed, filteredIR, sample.timestamp_us,
               sample.sampleIndex);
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
    latestRawIR = sample.ir;
    latestRawRed = sample.red;

    if (lowPowerMode)
    {
      // Continuous low-power finger check.
      if (sample.ir >= LOW_POWER_FINGER_IR_THRESHOLD)
      {
        if (lowPowerFingerHighSamples < LOW_POWER_FINGER_CONFIRM_SAMPLES)
          lowPowerFingerHighSamples++;
      }
      else
      {
        if (lowPowerFingerHighSamples > 0)
          lowPowerFingerHighSamples--;
      }

      continue;
    }

    // Active-mode finger detection dengan histeresis Schmitt Trigger + Debounce
    if (sample.ir >= FINGER_IR_THRESHOLD_ON)
    {
      fingerPresent = true;
      lastFingerSeenMs = millis();
      fingerOffDropSamples = 0;
    }
    else if (sample.ir < FINGER_IR_THRESHOLD_OFF)
    {
      if (fingerOffDropSamples < FINGER_OFF_CONFIRM_SAMPLES)
      {
        fingerOffDropSamples++;
      }
      else
      {
        fingerPresent = false;
        resultValid = false;
      }
    }
    else
    {
      fingerOffDropSamples = 0;
    }

    processFilteredSample(sample);
  }
}

// ============================================================
// E7.7 HELPERS
// ============================================================
static double medianInPlace(double *a, uint16_t n)
{
  if (n == 0) return NAN;
  for (uint16_t i = 1; i < n; i++)
  {
    double key = a[i];
    int j = (int)i - 1;
    while (j >= 0 && a[j] > key)
    {
      a[j + 1] = a[j];
      j--;
    }
    a[j + 1] = key;
  }

  return (n & 1) ? a[n / 2]
                 : 0.5 * (a[n / 2 - 1] + a[n / 2]);
}

static double medianAbsoluteDeviation(const double *values, uint16_t n,
                                      double median)
{
  if (n == 0) return NAN;
  for (uint16_t i = 0; i < n; i++)
    e77SortB[i] = fabs(values[i] - median);
  return medianInPlace(e77SortB, n);
}

static double proposalSpO2(double r)
{
  return -45.060 * r * r + 30.354 * r + 94.845;
}

static float localMin(const float *x, uint16_t lo, uint16_t hi)
{
  if (hi < lo) return x[lo];
  float best = x[lo];
  for (uint16_t i = lo + 1; i <= hi; i++)
    best = min(best, x[i]);
  return best;
}

static float localMax(const float *x, uint16_t lo, uint16_t hi)
{
  if (hi < lo) return x[lo];
  float best = x[lo];
  for (uint16_t i = lo + 1; i <= hi; i++)
    best = max(best, x[i]);
  return best;
}

static void buildContinuousBandpass(const float *irIn, uint16_t sourceStart,
                                    uint16_t n,
                                    float *bpIR, float *smoothIR)
{
  BiquadGeneric hp(HR_HP_B0, HR_HP_B1, HR_HP_B2,
                   HR_HP_A1, HR_HP_A2);
  BiquadGeneric lp(HR_LP_B0, HR_LP_B1, HR_LP_B2,
                   HR_LP_A1, HR_LP_A2);
  MovingAverage5 ma;

  double sum = 0.0;
  uint32_t count = 0;
  for (uint16_t i = sourceStart; i < n; i++)
  {
    sum += irIn[i];
    count++;
  }
  double dc = count ? sum / (double)count : 0.0;

  hp.prime(0.0f, 0.0f);
  lp.prime(0.0f, 0.0f);

  for (uint16_t i = 0; i < n; i++)
  {
    bpIR[i] = 0.0f;
    smoothIR[i] = 0.0f;
  }

  for (uint16_t i = sourceStart; i < n; i++)
  {
    float x = (float)((double)irIn[i] - dc);
    float y = lp.process(hp.process(x));
    bpIR[i] = isfinite(y) ? y : 0.0f;
    smoothIR[i] = ma.process(bpIR[i]);
  }
}

// ============================================================
// ML RESPIRATORY RATE ESTIMATION (1D CNN Full INT8)
// Model: 1D CNN trained on PPG features
// Feature extraction:
//   - Min-Max Normalization (0..1)
//   - 4th-order Butterworth SOS band-pass (0.15 - 4.0 Hz)
//   - DWT db2 Level 4 decomposition (A4, D4, D3, D2, D1)
//   - 13 statistical features per sub-band = 65 features
// Input tensor: [1, 65, 1] INT8
// Output tensor: scalar INT8 -> dequantized to Breaths Per Minute (BrPM)
// ============================================================
#define RR_FS                  50.0f
#define RR_INPUT_SAMPLES       1500   // 1500 = 30 detik
#define RR_WINDOW_SAMPLES      1000             // 1000 = 20 detik
#define RR_N_FEATURES          65
#define RR_MIN_OUTPUT          2.0f
#define RR_MAX_OUTPUT          60.0f

#if ENABLE_ML_RESPIRATORY_RATE

struct RRSOS {
  float b0, b1, b2;
  float a0, a1, a2;
};

static const RRSOS RR_SOS_COEFFS[4] = {
  {1.95515566e-03f, 3.91031132e-03f, 1.95515566e-03f, 1.0f, -1.25909641f, 4.13758442e-01f},
  {1.0f, 2.0f, 1.0f, 1.0f, -1.49994007f, 7.07377526e-01f},
  {1.0f, -2.0f, 1.0f, 1.0f, -1.96357620f, 9.63973690e-01f},
  {1.0f, -2.0f, 1.0f, 1.0f, -1.98607931f, 9.86439003e-01f}
};

#define RR_SOS_PADLEN 27

static const float RR_SOS_ZI[4][2] = {
  { 0.048610728346f, -0.018966905741f },
  { 0.924492046615f, -0.639168183132f },
  {-0.975057930620f,  0.975057930620f },
  {-0.000000000000f,  0.000000000000f }
};

static const float DB2_LO[4] = {
  -0.1294095226f,
   0.2241438680f,
   0.8365163037f,
   0.4829629131f
};

static const float DB2_HI[4] = {
  -0.4829629131f,
   0.8365163037f,
  -0.2241438680f,
  -0.1294095226f
};

static float rrDwtA1[1100];
static float rrDwtD1[1100];
static float rrDwtA2[600];
static float rrDwtD2[600];
static float rrDwtA3[350];
static float rrDwtD3[350];
static float rrDwtA4[200];
static float rrDwtD4[200];

// TFLite Micro instances
static tflite::MicroErrorReporter rrMicroErrorReporter;
static tflite::ErrorReporter* rrErrorReporter = &rrMicroErrorReporter;
static const tflite::Model* rrModel = nullptr;
static tflite::AllOpsResolver rrResolver;
static tflite::MicroInterpreter* rrInterpreter = nullptr;
static TfLiteTensor* rrInputTensor = nullptr;
static TfLiteTensor* rrOutputTensor = nullptr;
static uint8_t* rrTensorArena = nullptr;
static size_t rrActualArenaSize = 0;
bool rrTfliteReady = false;

// ============================================================
// PERFORMANCE MONITORING - RM3 & RM4
// ============================================================

// ---------- Last measurement ----------
static uint32_t rrLastInferenceUs = 0;
static uint32_t rrLastCnnStageUs = 0;
static uint32_t rrLastPreprocessUs = 0;
static uint32_t rrLastFeatureUs = 0;
static uint32_t rrLastTotalUs = 0;

// ---------- Memory measurement ----------
static size_t rrFreeHeapBefore = 0;
static size_t rrFreeHeapAfter = 0;

static size_t rrFreePsramBefore = 0;
static size_t rrFreePsramAfter = 0;

// ---------- Statistics ----------
static uint32_t rrMeasurementCount = 0;

static double rrInferenceSumUs = 0.0;
static double rrInferenceSumSqUs = 0.0;

static uint32_t rrInferenceMinUs = UINT32_MAX;
static uint32_t rrInferenceMaxUs = 0;

// Jumlah pengujian yang digunakan untuk statistik
#define RR_STATS_TARGET 10

static inline float rrClampFloat(float x, float lo, float hi) {
  if (x < lo) return lo;
  if (x > hi) return hi;
  return x;
}

static float rrMeanArray(const float* x, int n) {
  double s = 0.0;
  for (int i = 0; i < n; ++i) s += x[i];
  return (float)(s / (double)n);
}

static float rrVarianceArray(const float* x, int n, float mean) {
  double s = 0.0;
  for (int i = 0; i < n; ++i) {
    double d = (double)x[i] - (double)mean;
    s += d * d;
  }
  return (float)(s / (double)n);
}

static float rrStdArray(const float* x, int n, float mean) {
  float v = rrVarianceArray(x, n, mean);
  return sqrtf(fmaxf(v, 0.0f));
}

static void rrNormalize01(const float* input, float* output, int n) {
  float mn = input[0];
  float mx = input[0];
  for (int i = 1; i < n; ++i) {
    if (input[i] < mn) mn = input[i];
    if (input[i] > mx) mx = input[i];
  }
  float range = mx - mn;
  if (range == 0.0f) {
    for (int i = 0; i < n; ++i) output[i] = 0.0f;
    return;
  }
  for (int i = 0; i < n; ++i) {
    output[i] = (input[i] - mn) / range;
  }
}

static void rrSosFilterForwardZI(
    const float* x,
    float* y,
    int n,
    const struct RRSOS& s,
    float zi1,
    float zi2,
    float firstSample)
{
  float z1 = zi1 * firstSample;
  float z2 = zi2 * firstSample;

  const float a0 = s.a0;

  for (int i = 0; i < n; ++i)
  {
    float in = x[i];
    float out = (s.b0 / a0) * in + z1;
    z1 = (s.b1 / a0) * in - (s.a1 / a0) * out + z2;
    z2 = (s.b2 / a0) * in - (s.a2 / a0) * out;
    y[i] = out;
  }
}

static void rrSosFilterForwardBackward(float* signal, int n)
{
  const int pad = RR_SOS_PADLEN;
  const int paddedN = n + 2 * pad;

  static float padded[RR_INPUT_SAMPLES + 2 * RR_SOS_PADLEN];
  static float temp1[RR_INPUT_SAMPLES + 2 * RR_SOS_PADLEN];
  static float temp2[RR_INPUT_SAMPLES + 2 * RR_SOS_PADLEN];

  // ==========================================================
  // 1. Odd padding - sama seperti scipy.signal.sosfiltfilt
  // ==========================================================

  // Left padding
  for (int i = 0; i < pad; ++i)
  {
    padded[i] =
      2.0f * signal[0]
      - signal[pad - i];
  }

  // Original signal
  memcpy(
    &padded[pad],
    signal,
    sizeof(float) * n
  );

  // Right padding
  for (int i = 0; i < pad; ++i)
  {
    padded[pad + n + i] = 2.0f * signal[n - 1] - signal[n - 2 - i];
  }

  // ==========================================================
  // 2. Forward SOS cascade
  // ==========================================================

  memcpy(
    temp1,
    padded,
    sizeof(float) * paddedN
  );

  float* in = temp1;
  float* out = temp2;

  float firstSample = in[0];

  for (int stage = 0; stage < 4; ++stage)
  {
    rrSosFilterForwardZI(
      in,
      out,
      paddedN,
      RR_SOS_COEFFS[stage],
      RR_SOS_ZI[stage][0],
      RR_SOS_ZI[stage][1],
      firstSample
    );

    float* swap = in;
    in = out;
    out = swap;
  }

  // ==========================================================
  // 3. Reverse
  // ==========================================================

  for (int i = 0; i < paddedN; ++i)
  {
    temp2[i] = in[paddedN - 1 - i];
  }

  // ==========================================================
  // 4. Backward SOS cascade
  // ==========================================================

  in = temp2;
  out = temp1;

  firstSample = in[0];

  for (int stage = 0; stage < 4; ++stage)
  {
    rrSosFilterForwardZI(
      in,
      out,
      paddedN,
      RR_SOS_COEFFS[stage],
      RR_SOS_ZI[stage][0],
      RR_SOS_ZI[stage][1],
      firstSample
    );

    float* swap = in;
    in = out;
    out = swap;
  }

  // ==========================================================
  // 5. Reverse kembali + buang padding
  // ==========================================================

  for (int i = 0; i < n; ++i)
  {
    signal[i] = in[paddedN - 1 - (pad + i)];
  }
}

static int rrDwtOutputLength(int n) {
  return (n + 3) / 2;
}

static float rrSymSample(const float* x, int n, int idx) {
  if (n <= 1) return x[0];
  while (idx < 0 || idx >= n) {
    if (idx < 0) idx = -idx - 1;
    if (idx >= n) idx = 2 * n - 1 - idx;
  }
  return x[idx];
}

static int rrDwtDb2(
    const float* input,
    int n,
    float* approx,
    float* detail)
{
  int outN = rrDwtOutputLength(n);

  for (int k = 0; k < outN; ++k)
  {
    float a = 0.0f;
    float d = 0.0f;

    /*
     * PyWavelets:
     * db2 + symmetric
     *
     * Equivalent indexing:
     * sample index = 2*k + 1 - j
     */

    for (int j = 0; j < 4; ++j)
    {
      int idx = 2 * k + 1 - j;

      float sample =
        rrSymSample(input, n, idx);

      a += DB2_LO[j] * sample;
      d += DB2_HI[j] * sample;
    }

    approx[k] = a;
    detail[k] = d;
  }

  return outN;
}

static void rrDecomposeDWT4(const float* input, int n,
                            float*& A4, int& nA4,
                            float*& D4, int& nD4,
                            float*& D3, int& nD3,
                            float*& D2, int& nD2,
                            float*& D1, int& nD1) {
  int nA1 = rrDwtDb2(input, n, rrDwtA1, rrDwtD1);
  int nA2 = rrDwtDb2(rrDwtA1, nA1, rrDwtA2, rrDwtD2);
  int nA3 = rrDwtDb2(rrDwtA2, nA2, rrDwtA3, rrDwtD3);
  int nA4_local = rrDwtDb2(rrDwtA3, nA3, rrDwtA4, rrDwtD4);

  A4 = rrDwtA4; nA4 = nA4_local;
  D4 = rrDwtD4; nD4 = nA4_local;
  D3 = rrDwtD3; nD3 = nA3;
  D2 = rrDwtD2; nD2 = nA2;
  D1 = rrDwtD1; nD1 = nA1;
}

static float rrFeatureMean(const float* x, int n) {
  return rrMeanArray(x, n);
}

static float rrFeatureStd(const float* x, int n) {
  float m = rrFeatureMean(x, n);
  return rrStdArray(x, n, m);
}

static float rrFeatureVariance(const float* x, int n) {
  float m = rrFeatureMean(x, n);
  return rrVarianceArray(x, n, m);
}

static float rrFeatureMedian(const float* x, int n) {
  static float temp[1100];
  for (int i = 0; i < n; ++i) temp[i] = x[i];
  std::sort(temp, temp + n);
  if (n % 2 == 1) return temp[n / 2];
  return 0.5f * (temp[n / 2 - 1] + temp[n / 2]);
}

static float rrFeaturePercentile(const float* x, int n, float percentile) {
  static float temp[1100];
  for (int i = 0; i < n; ++i) temp[i] = x[i];
  std::sort(temp, temp + n);
  if (n == 1) return temp[0];
  float pos = (percentile / 100.0f) * (float)(n - 1);
  int lo = (int)floorf(pos);
  int hi = (int)ceilf(pos);
  float frac = pos - (float)lo;
  return temp[lo] + frac * (temp[hi] - temp[lo]);
}

static float rrFeatureMeanCross(const float* x, int n) {
  if (n < 2) return 0.0f;
  float m = rrFeatureMean(x, n);
  int count = 0;
  for (int i = 0; i < n - 1; ++i) {
    float a = x[i] - m;
    float b = x[i + 1] - m;
    if (a * b < 0.0f) count++;
  }
  return (float)count;
}

static float rrFeatureSkewness(const float* x, int n) {
  float m = rrFeatureMean(x, n);
  float s = rrFeatureStd(x, n);
  if (s == 0.0f) return 0.0f;
  double acc = 0.0;
  for (int i = 0; i < n; ++i) {
    double z = ((double)x[i] - (double)m) / (double)s;
    acc += z * z * z;
  }
  return (float)(acc / (double)n);
}

static float rrFeatureKurtosis(const float* x, int n) {
  float m = rrFeatureMean(x, n);
  float s = rrFeatureStd(x, n);
  if (s == 0.0f) return 0.0f;
  double acc = 0.0;
  for (int i = 0; i < n; ++i) {
    double d = (double)x[i] - (double)m;
    acc += d * d * d * d;
  }
  double fourthMoment = acc / (double)n;
  return (float)(fourthMoment / pow((double)s, 4.0) - 3.0);
}

static float rrFeatureRMS(const float* x, int n) {
  double acc = 0.0;
  for (int i = 0; i < n; ++i) {
    double v = x[i];
    acc += v * v;
  }
  return (float)sqrt(acc / (double)n);
}

static float rrFeatureEntropy(const float* x, int n) {
  if (n <= 0) return NAN;
  float mn = x[0];
  float mx = x[0];
  for (int i = 1; i < n; ++i) {
    if (x[i] < mn) mn = x[i];
    if (x[i] > mx) mx = x[i];
  }
  if (mx == mn) return 0.0f;
  int hist[32] = {0};
  float width = (mx - mn) / 32.0f;
  for (int i = 0; i < n; ++i) {
    int bin = (int)floorf((x[i] - mn) / width);
    if (bin < 0) bin = 0;
    if (bin >= 32) bin = 31;
    hist[bin]++;
  }
  float entropy = 0.0f;
  for (int b = 0; b < 32; ++b) {
    if (hist[b] == 0) continue;
    float p = (float)hist[b] / (float)n;
    entropy -= p * (logf(p) / logf(2.0f));
  }
  return entropy;
}

static void rrExtract13Features(const float* x, int n, float* out) {
  int k = 0;
  out[k++] = rrFeatureEntropy(x, n);
  out[k++] = rrFeatureMean(x, n);
  out[k++] = rrFeatureMedian(x, n);
  out[k++] = rrFeatureStd(x, n);
  out[k++] = rrFeatureVariance(x, n);
  out[k++] = rrFeatureMeanCross(x, n);
  out[k++] = rrFeaturePercentile(x, n, 5.0f);
  out[k++] = rrFeaturePercentile(x, n, 25.0f);
  out[k++] = rrFeaturePercentile(x, n, 75.0f);
  out[k++] = rrFeaturePercentile(x, n, 95.0f);
  out[k++] = rrFeatureSkewness(x, n);
  out[k++] = rrFeatureKurtosis(x, n);
  out[k++] = rrFeatureRMS(x, n);
}

static void rrExtract65Features(const float* filteredWindow, float* features) {
  float* A4; float* D4; float* D3; float* D2; float* D1;
  int nA4, nD4, nD3, nD2, nD1;
  rrDecomposeDWT4(filteredWindow, RR_WINDOW_SAMPLES, A4, nA4, D4, nD4, D3, nD3, D2, nD2, D1, nD1);
  rrExtract13Features(A4, nA4, &features[0]);
  rrExtract13Features(D4, nD4, &features[13]);
  rrExtract13Features(D3, nD3, &features[26]);
  rrExtract13Features(D2, nD2, &features[39]);
  rrExtract13Features(D1, nD1, &features[52]);
}

static bool rrSetModelInput(const float* features) {
  if (rrInputTensor == nullptr) return false;
  if (rrInputTensor->type != kTfLiteInt8) return false;
  const float scale = rrInputTensor->params.scale;
  const int zero = rrInputTensor->params.zero_point;
  if (!(scale > 0.0f)) return false;
  for (int i = 0; i < RR_N_FEATURES; ++i) {
    if (!isfinite(features[i])) return false;
    int q = (int)lroundf(features[i] / scale) + zero;
    if (q < -128) q = -128;
    if (q > 127) q = 127;
    rrInputTensor->data.int8[i] = (int8_t)q;
  }
  return true;
}

static float rrGetModelOutput() {
  if (rrOutputTensor == nullptr) return NAN;
  if (rrOutputTensor->type != kTfLiteInt8) return NAN;
  return ((float)rrOutputTensor->data.int8[0] -
          (float)rrOutputTensor->params.zero_point) *
         rrOutputTensor->params.scale;
}

// ============================================================
// MEMORY INFORMATION
// ============================================================

static void rrPrintMemoryInfo(const char* label)
{
  Serial.println();
  Serial.println(F("------------------------------------------------------------"));
  Serial.print(F("[MEMORY] "));
  Serial.println(label);
  Serial.println(F("------------------------------------------------------------"));

  // Internal/free heap
  size_t freeHeap = ESP.getFreeHeap();
  size_t minFreeHeap = ESP.getMinFreeHeap();

  Serial.print(F("Free Heap          : "));
  Serial.print(freeHeap);
  Serial.print(F(" bytes ("));
  Serial.print(freeHeap / 1024.0f, 2);
  Serial.println(F(" KB)"));

  Serial.print(F("Minimum Free Heap  : "));
  Serial.print(minFreeHeap);
  Serial.print(F(" bytes ("));
  Serial.print(minFreeHeap / 1024.0f, 2);
  Serial.println(F(" KB)"));

  // Internal RAM
  size_t freeInternal = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);

  Serial.print(F("Free Internal RAM  : "));
  Serial.print(freeInternal);
  Serial.print(F(" bytes ("));
  Serial.print(freeInternal / 1024.0f, 2);
  Serial.println(F(" KB)"));

  // PSRAM
  if (psramFound())
  {
    size_t freePsram = ESP.getFreePsram();

    Serial.print(F("Free PSRAM         : "));
    Serial.print(freePsram);
    Serial.print(F(" bytes ("));
    Serial.print(freePsram / 1024.0f, 2);
    Serial.println(F(" KB)"));

    size_t freeSpiram = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);

    Serial.print(F("Free SPIRAM        : "));
    Serial.print(freeSpiram);
    Serial.print(F(" bytes ("));
    Serial.print(freeSpiram / 1024.0f, 2);
    Serial.println(F(" KB)"));
  }
  else
  {
    Serial.println(F("PSRAM              : Tidak tersedia"));
  }

  Serial.println(F("------------------------------------------------------------"));
}

// ============================================================
// INFERENCE TIME STATISTICS
// ============================================================

static void rrUpdateInferenceStatistics(uint32_t inferenceUs)
{
  rrMeasurementCount++;

  rrInferenceSumUs += (double)inferenceUs;

  rrInferenceSumSqUs +=
      (double)inferenceUs * (double)inferenceUs;

  if (inferenceUs < rrInferenceMinUs)
    rrInferenceMinUs = inferenceUs;

  if (inferenceUs > rrInferenceMaxUs)
    rrInferenceMaxUs = inferenceUs;
}


// ============================================================
// PRINT INFERENCE STATISTICS
// ============================================================

static void rrPrintInferenceStatistics()
{
  if (rrMeasurementCount == 0)
  {
    Serial.println(F("[RM3] Belum ada data inference."));
    return;
  }

  double meanUs =
      rrInferenceSumUs / (double)rrMeasurementCount;

  double variance =
      (rrInferenceSumSqUs / (double)rrMeasurementCount)
      - (meanUs * meanUs);

  if (variance < 0.0)
    variance = 0.0;

  double stdUs = sqrt(variance);

  Serial.println();
  Serial.println(F("============================================================"));
  Serial.println(F("       RM3 - STATISTIK CNN INFERENCE TIME"));
  Serial.println(F("============================================================"));

  Serial.print(F("Jumlah pengujian       : "));
  Serial.println(rrMeasurementCount);

  Serial.print(F("Inference minimum      : "));
  Serial.print(rrInferenceMinUs / 1000.0, 3);
  Serial.println(F(" ms"));

  Serial.print(F("Inference maksimum     : "));
  Serial.print(rrInferenceMaxUs / 1000.0, 3);
  Serial.println(F(" ms"));

  Serial.print(F("Inference rata-rata    : "));
  Serial.print(meanUs / 1000.0, 3);
  Serial.println(F(" ms"));

  Serial.print(F("Standar deviasi        : "));
  Serial.print(stdUs / 1000.0, 3);
  Serial.println(F(" ms"));

  Serial.println(F("============================================================"));
}

// ============================================================
// RUN 1D CNN + MEASURE INFERENCE TIME
// ============================================================

static float rrRunCNN(const float* features)
{
  if (rrInterpreter == nullptr)
  {
    Serial.println(F("[ML RR] ERROR: interpreter is NULL."));
    return NAN;
  }

  // ----------------------------------------------------------
  // Memory sebelum inference
  // ----------------------------------------------------------

  rrFreeHeapBefore = ESP.getFreeHeap();

  if (psramFound())
    rrFreePsramBefore = ESP.getFreePsram();
  else
    rrFreePsramBefore = 0;


  // ----------------------------------------------------------
  // CNN stage timer
  // ----------------------------------------------------------

  uint32_t cnnStartUs = micros();


  // ----------------------------------------------------------
  // 1. Float -> INT8
  // ----------------------------------------------------------

  uint32_t inputStartUs = micros();

  if (!rrSetModelInput(features))
  {
    Serial.println(F("[ML RR] ERROR: unable to set model input."));
    return NAN;
  }

  uint32_t inputEndUs = micros();

  uint32_t inputQuantizationUs =
      inputEndUs - inputStartUs;


  // ----------------------------------------------------------
  // 2. TensorFlow Lite Micro inference
  // ----------------------------------------------------------

  uint32_t inferenceStartUs = micros();

  TfLiteStatus status = rrInterpreter->Invoke();

  uint32_t inferenceEndUs = micros();

  rrLastInferenceUs =
      inferenceEndUs - inferenceStartUs;


  // ----------------------------------------------------------
  // Check inference
  // ----------------------------------------------------------

  if (status != kTfLiteOk)
  {
    Serial.println(F("[ML RR] ERROR: TFLite Invoke failed."));
    return NAN;
  }


  // ----------------------------------------------------------
  // 3. INT8 -> Float output
  // ----------------------------------------------------------

  uint32_t outputStartUs = micros();

  float rr = rrGetModelOutput();

  uint32_t outputEndUs = micros();

  uint32_t outputDequantizationUs =
      outputEndUs - outputStartUs;


  if (!isfinite(rr))
    return NAN;


  // ----------------------------------------------------------
  // Total CNN stage
  // ----------------------------------------------------------

  uint32_t cnnEndUs = micros();

  rrLastCnnStageUs =
      cnnEndUs - cnnStartUs;


  // ----------------------------------------------------------
  // Memory setelah inference
  // ----------------------------------------------------------

  rrFreeHeapAfter = ESP.getFreeHeap();

  if (psramFound())
    rrFreePsramAfter = ESP.getFreePsram();
  else
    rrFreePsramAfter = 0;


  // ----------------------------------------------------------
  // Update statistics
  // ----------------------------------------------------------

  rrUpdateInferenceStatistics(rrLastInferenceUs);


  // ----------------------------------------------------------
  // Debug output
  // ----------------------------------------------------------

  Serial.println();
  Serial.println(F("---------------- CNN PERFORMANCE ----------------"));

  Serial.print(F("Input quantization : "));
  Serial.print(inputQuantizationUs / 1000.0, 3);
  Serial.println(F(" ms"));

  Serial.print(F("CNN Invoke         : "));
  Serial.print(rrLastInferenceUs / 1000.0, 3);
  Serial.println(F(" ms"));

  Serial.print(F("Output conversion  : "));
  Serial.print(outputDequantizationUs / 1000.0, 3);
  Serial.println(F(" ms"));

  Serial.print(F("Total CNN stage    : "));
  Serial.print(rrLastCnnStageUs / 1000.0, 3);
  Serial.println(F(" ms"));

  Serial.print(F("Free Heap before   : "));
  Serial.print(rrFreeHeapBefore / 1024.0, 2);
  Serial.println(F(" KB"));

  Serial.print(F("Free Heap after    : "));
  Serial.print(rrFreeHeapAfter / 1024.0, 2);
  Serial.println(F(" KB"));

  if (psramFound())
  {
    Serial.print(F("Free PSRAM before  : "));
    Serial.print(rrFreePsramBefore / 1024.0, 2);
    Serial.println(F(" KB"));

    Serial.print(F("Free PSRAM after   : "));
    Serial.print(rrFreePsramAfter / 1024.0, 2);
    Serial.println(F(" KB"));
  }

  Serial.println(F("--------------------------------------------------"));


  return rrClampFloat(
      rr,
      RR_MIN_OUTPUT,
      RR_MAX_OUTPUT
  );
}

// ============================================================
// ESTIMATE RESPIRATORY RATE
// WITH FULL PERFORMANCE MEASUREMENT
// ============================================================

float estimateRespiratoryRate(const float* rawPpg50Hz)
{
  static float normalized[RR_INPUT_SAMPLES];
  static float filtered[RR_INPUT_SAMPLES];
  static float filteredWindow[RR_WINDOW_SAMPLES];
  static float features[RR_N_FEATURES];

  if (!rrTfliteReady || rrInterpreter == nullptr)
    return NAN;


  // ==========================================================
  // TOTAL PROCESSING TIMER
  // ==========================================================

  uint32_t totalStartUs = micros();


  // ==========================================================
  // A. NORMALIZATION
  // ==========================================================

  uint32_t normalizationStartUs = micros();

  rrNormalize01(
    rawPpg50Hz,
    normalized,
    RR_INPUT_SAMPLES
  );

  uint32_t normalizationEndUs = micros();

  uint32_t normalizationUs =
      normalizationEndUs - normalizationStartUs;


  // ==========================================================
  // B. BUTTERWORTH FILTER
  // ==========================================================

  uint32_t filterStartUs = micros();

  memcpy(
    filtered,
    normalized,
    sizeof(float) * RR_INPUT_SAMPLES
  );

  rrSosFilterForwardBackward(
    filtered,
    RR_INPUT_SAMPLES
  );

  uint32_t filterEndUs = micros();

  uint32_t filterUs = filterEndUs - filterStartUs;

  // ==========================================================
  // C. Windowing
  // ==========================================================
  uint32_t windowStartUs = micros();

  memcpy(
    filteredWindow,
    &filtered[200],
    RR_WINDOW_SAMPLES * sizeof(float)
  );

  uint32_t windowEndUs = micros();

  uint32_t windowUs = windowEndUs - windowStartUs;

  // ==========================================================
  // D. DWT + 65 FEATURES
  // ==========================================================

  uint32_t featureStartUs = micros();

  rrExtract65Features(
    filteredWindow,
    features
  );

  uint32_t featureEndUs = micros();

  rrLastFeatureUs = featureEndUs - featureStartUs;
  
  // ==========================================================
  // E. CNN INT8
  // ==========================================================

  float estRR = rrRunCNN(features);

  // ==========================================================
  // TOTAL TIME
  // ==========================================================

  uint32_t totalEndUs = micros();
  rrLastTotalUs =  totalEndUs - totalStartUs;

  // Preprocessing = normalization + filtering + windowing
  rrLastPreprocessUs = normalizationUs + filterUs + windowUs;

  // ==========================================================
  // PRINT FULL TIMING
  // ==========================================================

  Serial.println();
  Serial.println(F("============================================================"));
  Serial.println(F("             RR PROCESSING PERFORMANCE"));
  Serial.println(F("============================================================"));

  Serial.print(F("Input samples       : "));
  Serial.println(RR_INPUT_SAMPLES);

  Serial.print(F("Input duration      : "));
  Serial.print(
      (float)RR_INPUT_SAMPLES / RR_FS,
      1
  );
  Serial.println(F(" s"));

  Serial.print(F("CNN window          : "));
  Serial.println(RR_WINDOW_SAMPLES);

  Serial.print(F("CNN window duration : "));
  Serial.print(
      (float)RR_WINDOW_SAMPLES / RR_FS,
      1
  );
  Serial.println(F(" s"));

  Serial.println();

  Serial.print(F("Normalization       : "));
  Serial.print(normalizationUs / 1000.0, 3);
  Serial.println(F(" ms"));

  Serial.print(F("Butterworth         : "));
  Serial.print(filterUs / 1000.0, 3);
  Serial.println(F(" ms"));

  Serial.print(F("Window extraction   : "));
  Serial.print(windowUs / 1000.0, 3);
  Serial.println(F(" ms"));

  Serial.print(F("DWT + 65 features  : "));
  Serial.print(rrLastFeatureUs / 1000.0, 3);
  Serial.println(F(" ms"));

  Serial.print(F("CNN inference       : "));
  Serial.print(rrLastInferenceUs / 1000.0, 3);
  Serial.println(F(" ms"));

  Serial.print(F("Total CNN stage     : "));
  Serial.print(rrLastCnnStageUs / 1000.0, 3);
  Serial.println(F(" ms"));

  Serial.print(F("Total RR processing : "));
  Serial.print(rrLastTotalUs / 1000.0, 3);
  Serial.println(F(" ms"));

  Serial.println(F("============================================================"));

  // ==========================================================
  // MEMORY RESULT
  // ==========================================================

  Serial.println();
  Serial.println(F("============================================================"));
  Serial.println(F("                  RM4 - MEMORY"));
  Serial.println(F("============================================================"));

  Serial.print(F("Tensor arena capacity : "));
  Serial.print(rrActualArenaSize);
  Serial.print(F(" bytes ("));
  Serial.print(rrActualArenaSize / 1024.0, 2);
  Serial.println(F(" KB)"));

  Serial.print(F("Free Heap before CNN  : "));
  Serial.print(rrFreeHeapBefore);
  Serial.print(F(" bytes ("));
  Serial.print(rrFreeHeapBefore / 1024.0, 2);
  Serial.println(F(" KB)"));

  Serial.print(F("Free Heap after CNN   : "));
  Serial.print(rrFreeHeapAfter);
  Serial.print(F(" bytes ("));
  Serial.print(rrFreeHeapAfter / 1024.0, 2);
  Serial.println(F(" KB)"));

  Serial.print(F("Heap difference       : "));
  
  if (rrFreeHeapBefore >= rrFreeHeapAfter)
  {
    Serial.print(
        rrFreeHeapBefore - rrFreeHeapAfter
    );
    Serial.println(F(" bytes used"));
  }
  else
  {
    Serial.print(
        rrFreeHeapAfter - rrFreeHeapBefore
    );
    Serial.println(F(" bytes increased"));
  }


  if (psramFound())
  {
    Serial.print(F("Free PSRAM before CNN : "));
    Serial.print(rrFreePsramBefore);
    Serial.print(F(" bytes ("));
    Serial.print(rrFreePsramBefore / 1024.0, 2);
    Serial.println(F(" KB)"));

    Serial.print(F("Free PSRAM after CNN  : "));
    Serial.print(rrFreePsramAfter);
    Serial.print(F(" bytes ("));
    Serial.print(rrFreePsramAfter / 1024.0, 2);
    Serial.println(F(" KB)"));
  }

  Serial.println(F("============================================================"));


  // ==========================================================
  // RR RESULT
  // ==========================================================

  Serial.println();
  Serial.println(F("============================================================"));
  Serial.println(F("                HASIL ESTIMASI RR"));
  Serial.println(F("============================================================"));

  Serial.print(F("Respiratory Rate : "));

  if (isfinite(estRR))
  {
    Serial.print(estRR, 2);
    Serial.println(F(" BrPM"));
  }
  else
  {
    Serial.println(F("INVALID"));
  }

  Serial.println(F("============================================================"));


  // ==========================================================
  // PRINT STATISTICS EVERY 10 MEASUREMENTS
  // ==========================================================

  if (rrMeasurementCount >= RR_STATS_TARGET)
  {
    rrPrintInferenceStatistics();
  }
  return estRR;
}

bool setupTFLite() {
  // Allocate tensor arena. Prefer PSRAM if available, fallback to internal RAM.
  const size_t arenaSizes[] = {1024 * 1024, 256 * 1024, 128 * 1024, 64 * 1024};
  
  if (psramFound()) {
    for (size_t sz : arenaSizes) {
      rrTensorArena = (uint8_t*)heap_caps_malloc(sz, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
      if (rrTensorArena != nullptr) {
        rrActualArenaSize = sz;
        Serial.print(F("[ML RR] Tensor arena allocated in PSRAM: "));
        Serial.print((int)(sz / 1024));
        Serial.println(F(" KB"));
        break;
      }
    }
  }

  // Fallback to internal RAM if PSRAM not available or failed
  if (rrTensorArena == nullptr) {
    const size_t internalSizes[] = {48 * 1024, 32 * 1024};
    for (size_t sz : internalSizes) {
      rrTensorArena = (uint8_t*)heap_caps_malloc(sz, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
      if (rrTensorArena != nullptr) {
        rrActualArenaSize = sz;
        Serial.print(F("[ML RR] Tensor arena allocated in Internal RAM: "));
        Serial.print((int)(sz / 1024));
        Serial.println(F(" KB"));
        break;
      }
    }
  }

  if (rrTensorArena == nullptr) {
    Serial.println(F("[ML RR] ERROR: Failed to allocate tensor arena (PSRAM and Internal RAM full)."));
    return false;
  }

  rrModel = tflite::GetModel(model_data);
  if (rrModel == nullptr) {
    Serial.println(F("[ML RR] ERROR: GetModel() failed."));
    heap_caps_free(rrTensorArena);
    rrTensorArena = nullptr;
    return false;
  }

  if (rrModel->version() != TFLITE_SCHEMA_VERSION) {
    Serial.print(F("[ML RR] ERROR: model schema mismatch. Got: "));
    Serial.print(rrModel->version());
    Serial.print(F(", expected: "));
    Serial.println(TFLITE_SCHEMA_VERSION);
    heap_caps_free(rrTensorArena);
    rrTensorArena = nullptr;
    return false;
  }

  rrInterpreter = new tflite::MicroInterpreter(
    rrModel,
    rrResolver,
    rrTensorArena,
    rrActualArenaSize,
    rrErrorReporter
  );

  TfLiteStatus status = rrInterpreter->AllocateTensors();
  if (status != kTfLiteOk) {
    Serial.println(F("[ML RR] ERROR: AllocateTensors() failed. Arena size might be insufficient."));
    delete rrInterpreter;
    rrInterpreter = nullptr;
    heap_caps_free(rrTensorArena);
    rrTensorArena = nullptr;
    return false;
  }

  rrInputTensor = rrInterpreter->input(0);
  rrOutputTensor = rrInterpreter->output(0);

  if (rrInputTensor == nullptr || rrOutputTensor == nullptr ||
      rrInputTensor->type != kTfLiteInt8 || rrOutputTensor->type != kTfLiteInt8) {
    Serial.println(F("[ML RR] ERROR: model is not INT8 input/output."));
    return false;
  }

  if (rrInputTensor->dims == nullptr ||
      rrInputTensor->dims->size != 3 ||
      rrInputTensor->dims->data[0] != 1 ||
      rrInputTensor->dims->data[1] != RR_N_FEATURES ||
      rrInputTensor->dims->data[2] != 1) {
    Serial.println(F("[ML RR] ERROR: unexpected model input shape; expected [1, 65, 1]."));
    return false;
  }

  Serial.println(F("[ML RR] TFLite 1D CNN Full INT8 model loaded successfully!"));

  // ============================================================
  // RM4 - INITIAL MEMORY INFORMATION
  // ============================================================

  Serial.println();
  Serial.println(F("============================================================"));
  Serial.println(F("             TFLITE MEMORY CONFIGURATION"));
  Serial.println(F("============================================================"));

  Serial.print(F("Tensor arena capacity : "));
  Serial.print(rrActualArenaSize);
  Serial.print(F(" bytes ("));
  Serial.print(rrActualArenaSize / 1024.0, 2);
  Serial.println(F(" KB)"));

  Serial.print(F("Model data size       : "));
  Serial.print(sizeof(model_data));
  Serial.print(F(" bytes ("));
  Serial.print(sizeof(model_data) / 1024.0, 2);
  Serial.println(F(" KB)"));

  Serial.print(F("Free Heap             : "));
  Serial.print(ESP.getFreeHeap());
  Serial.print(F(" bytes ("));
  Serial.print(ESP.getFreeHeap() / 1024.0, 2);
  Serial.println(F(" KB)"));

  Serial.print(F("Free Internal RAM     : "));
  Serial.print(
      heap_caps_get_free_size(MALLOC_CAP_INTERNAL)
  );
  Serial.print(F(" bytes ("));
  Serial.print(
      heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024.0,
      2
  );
  Serial.println(F(" KB)"));

  if (psramFound())
  {
    Serial.print(F("Free PSRAM            : "));
    Serial.print(ESP.getFreePsram());
    Serial.print(F(" bytes ("));
    Serial.print(ESP.getFreePsram() / 1024.0, 2);
    Serial.println(F(" KB)"));
  }

  Serial.println(F("============================================================"));

  return true;
}

#else
// Stub definitions when ENABLE_ML_RESPIRATORY_RATE == 0
bool rrTfliteReady = false;
float estimateRespiratoryRate(const float* rawPpg50Hz) { (void)rawPpg50Hz; return NAN; }
bool setupTFLite() { return false; }
#endif

// ============================================================
// ANALYZE WINDOW WITH FROZEN E7.7 LOGIC
// ============================================================
void analyzeCurrentWindow()
{
  if (windowCount < WINDOW_SAMPLES)
    return;

  // Linearize circular window: oldest -> newest.
  uint16_t start = windowWrite; // next write position = oldest
  for (uint16_t i = 0; i < WINDOW_SAMPLES; i++)
  {
    uint16_t idx = (start + i) % WINDOW_SAMPLES;
    analysisRed[i] = windowRed[idx];
    analysisIR[i] = windowIR[idx];
    analysisTs[i] = windowTs[idx];
  }

  const uint16_t sourceStart = E77_SOURCE_SKIP_SAMPLES;
  const uint16_t analysisStart = sourceStart + E77_BP_SETTLE_SAMPLES;
  const uint16_t analysisEnd = WINDOW_SAMPLES;

  if (analysisEnd <= analysisStart + 20)
    return;

  buildContinuousBandpass(analysisIR, sourceStart, WINDOW_SAMPLES,
                          e77BpIR, e77SmoothIR);

  float bpMin = e77SmoothIR[analysisStart];
  float bpMax = e77SmoothIR[analysisStart];
  for (uint16_t i = analysisStart + 1; i < analysisEnd; i++)
  {
    bpMin = min(bpMin, e77SmoothIR[i]);
    bpMax = max(bpMax, e77SmoothIR[i]);
  }

  float dynamicRange = bpMax - bpMin;
  if (!(dynamicRange > 0.0f) || !isfinite(dynamicRange))
  {
    resultValid = false;
    return;
  }

  float threshold = bpMin + E77_PEAK_THRESHOLD_FRACTION * dynamicRange;
  float prominence = max(E77_PROM_FLOOR,
                         E77_PROM_FRACTION * dynamicRange);

  uint16_t peakCount = 0;

  for (uint16_t i = analysisStart + E77_PEAK_HALF_WINDOW;
       i + E77_PEAK_HALF_WINDOW < analysisEnd &&
       peakCount < E77_MAX_PEAKS; i++)
  {
    float y = e77SmoothIR[i];
    if (y < threshold) continue;

    bool isLocalMax = true;
    for (uint8_t k = 1; k <= E77_PEAK_HALF_WINDOW; k++)
    {
      if (y <= e77SmoothIR[i - k] || y < e77SmoothIR[i + k])
      {
        isLocalMax = false;
        break;
      }
    }
    if (!isLocalMax) continue;

    uint16_t plo = (i > E77_PROM_HALF_WINDOW) ?
                   i - E77_PROM_HALF_WINDOW : analysisStart;
    if (plo < analysisStart) plo = analysisStart;
    uint16_t phi = min((uint16_t)(i + E77_PROM_HALF_WINDOW),
                       (uint16_t)(analysisEnd - 1));

    float localLow = e77SmoothIR[plo];
    for (uint16_t j = plo + 1; j <= phi; j++)
      localLow = min(localLow, e77SmoothIR[j]);

    if ((y - localLow) < prominence)
      continue;

    if (peakCount == 0)
    {
      e77Peaks[peakCount] = i;
      e77PeakAmp[peakCount] = y;
      peakCount++;
    }
    else
    {
      uint16_t distance = i - e77Peaks[peakCount - 1];
      if (distance < E77_REFRACTORY_SAMPLES)
      {
        if (y > e77PeakAmp[peakCount - 1])
        {
          e77Peaks[peakCount - 1] = i;
          e77PeakAmp[peakCount - 1] = y;
        }
      }
      else
      {
        e77Peaks[peakCount] = i;
        e77PeakAmp[peakCount] = y;
        peakCount++;
      }
    }
  }

  uint16_t candidateBeats = 0;
  for (uint16_t k = 1; k < peakCount &&
                          candidateBeats < E77_MAX_PEAKS; k++)
  {
    uint16_t prev = e77Peaks[k - 1];
    uint16_t curr = e77Peaks[k];
    uint16_t ibiSamples = curr - prev;

    if (ibiSamples < E77_MIN_IBI_SAMPLES ||
        ibiSamples > E77_MAX_IBI_SAMPLES)
      continue;

    double ibiMs = (double)ibiSamples * 20.0;
    double bpm = 60000.0 / ibiMs;

    float valleyRed = localMin(analysisRed, prev, curr);
    float valleyIR = localMin(analysisIR, prev, curr);

    uint16_t peakLo = (curr > E77_PULSE_SEARCH_HALF_WINDOW) ?
                      curr - E77_PULSE_SEARCH_HALF_WINDOW : analysisStart;
    uint16_t peakHi = min((uint16_t)(curr + E77_PULSE_SEARCH_HALF_WINDOW),
                          (uint16_t)(analysisEnd - 1));

    float peakRed = localMax(analysisRed, peakLo, peakHi);
    float peakIR = localMax(analysisIR, peakLo, peakHi);

    double acRed = (double)peakRed - valleyRed;
    double acIR = (double)peakIR - valleyIR;

    double sumRed = 0.0;
    double sumIR = 0.0;
    uint32_t n = 0;
    for (uint16_t i = prev; i <= curr; i++)
    {
      sumRed += analysisRed[i];
      sumIR += analysisIR[i];
      n++;
    }

    double dcRed = n ? sumRed / (double)n : 0.0;
    double dcIR = n ? sumIR / (double)n : 0.0;

    bool valid = isfinite(acRed) && isfinite(acIR) &&
                 isfinite(dcRed) && isfinite(dcIR) &&
                 acRed > 0.0 && acIR > 0.0 &&
                 dcRed > 1.0 && dcIR > 1.0;

    if (!valid)
      continue;

    double r = (acRed / dcRed) / (acIR / dcIR);
    if (!isfinite(r) || r <= E77_MIN_R || r >= E77_MAX_R)
      continue;

    e77R[candidateBeats] = r;
    e77Sp[candidateBeats] = proposalSpO2(r);
    e77Bpm[candidateBeats] = bpm;
    e77ACRed[candidateBeats] = acRed;
    e77ACIR[candidateBeats] = acIR;
    candidateBeats++;
  }

  if (candidateBeats < MIN_VALID_ROBUST_BEATS)
  {
    resultValid = false;
    return;
  }

  // E7.7 AC quality screen
  for (uint16_t i = 0; i < candidateBeats; i++)
  {
    e77SortA[i] = e77ACRed[i];
    e77SortB[i] = e77ACIR[i];
  }
  double medianACRed = medianInPlace(e77SortA, candidateBeats);
  double medianACIR = medianInPlace(e77SortB, candidateBeats);

  uint16_t screenedBeats = 0;
  for (uint16_t i = 0; i < candidateBeats; i++)
  {
    bool keep =
      e77ACRed[i] >= medianACRed * E77_AC_MIN_RATIO &&
      e77ACRed[i] <= medianACRed * E77_AC_MAX_RATIO &&
      e77ACIR[i] >= medianACIR * E77_AC_MIN_RATIO &&
      e77ACIR[i] <= medianACIR * E77_AC_MAX_RATIO;

    if (keep)
    {
      e77ScreenedR[screenedBeats] = e77R[i];
      e77ScreenedSp[screenedBeats] = e77Sp[i];
      e77ScreenedBpm[screenedBeats] = e77Bpm[i];
      screenedBeats++;
    }
  }

  if (screenedBeats < MIN_VALID_ROBUST_BEATS)
  {
    resultValid = false;
    return;
  }

  // E7.7 median + MAD rejection on R
  for (uint16_t i = 0; i < screenedBeats; i++)
  {
    e77SortA[i] = e77ScreenedR[i];
    e77SortB[i] = e77ScreenedR[i];
  }

  double medianR = medianInPlace(e77SortA, screenedBeats);
  double madR = medianAbsoluteDeviation(e77ScreenedR,
                                        screenedBeats,
                                        medianR);
  double robustThreshold = max((double)E77_MIN_R_DEVIATION,
                               (double)E77_MAD_MULTIPLIER * madR);

  uint16_t robustBeats = 0;
  for (uint16_t i = 0; i < screenedBeats; i++)
  {
    if (fabs(e77ScreenedR[i] - medianR) <= robustThreshold)
    {
      e77RobustR[robustBeats] = e77ScreenedR[i];
      e77RobustBpm[robustBeats] = e77ScreenedBpm[i];
      robustBeats++;
    }
  }

  if (robustBeats < MIN_VALID_ROBUST_BEATS)
  {
    resultValid = false;
    return;
  }

  double sumR = 0.0;
  double sumBpm = 0.0;
  for (uint16_t i = 0; i < robustBeats; i++)
  {
    sumR += e77RobustR[i];
    sumBpm += e77RobustBpm[i];
  }

  double robustMeanR = sumR / (double)robustBeats;
  double robustMeanBpm = sumBpm / (double)robustBeats;
  double robustSpO2 = proposalSpO2(robustMeanR);

  if (!isfinite(robustMeanBpm) || !isfinite(robustSpO2))
  {
    resultValid = false;
    return;
  }

  liveHR = robustMeanBpm;
  liveSpO2 = robustSpO2;
  liveRobustBeats = robustBeats;
  resultValid = true;

  // Kunci hasil akhir spot-check 30 detik pertama yang valid
  if (!resultLocked)
  {
    lockedHR = liveHR;
    lockedSpO2 = liveSpO2;
    lockedBeats = liveRobustBeats;

    #if ENABLE_ML_RESPIRATORY_RATE
    if (rrTfliteReady)
    {
      Serial.println(F("\n>>> [ML RR] Menjalankan Estimasi Respiratory Rate (1D CNN INT8)..."));
      // Gunakan 1000 sampel terakhir (20 detik terakhir dari window 30 detik yang stabil)
      const float* rrPpgInput = analysisIR;
      float estRR = estimateRespiratoryRate(rrPpgInput);
      if (isfinite(estRR))
      {
        lockedRR = estRR;
        liveRR = estRR;
        Serial.print(F(">>> Resp. Rate : ")); Serial.print(lockedRR, 1); Serial.println(F(" BrPM (ML 1D CNN)"));
      }
      else
      {
        lockedRR = NAN;
        Serial.println(F(">>> Resp. Rate : ERROR / Gagal Estimasi"));
      }
    }
    #endif

    // ---------------- BP-CAE (Native 100 Hz) ----------------
    Serial.println(F("\n>>> [BP] Menjalankan estimasi SBP/DBP (CAE Native 100 Hz)..."));
    lockedBP = bpEstimate(nullptr); // Menggunakan buffer 3.000 sampel 100 Hz (bpRing) dari bpPush400
    lockedSBP = lockedBP.valid ? lockedBP.sbp : NAN;
    lockedDBP = lockedBP.valid ? lockedBP.dbp : NAN;
    rm4SystemExtra.sbp = lockedSBP;
    rm4SystemExtra.dbp = lockedDBP;
    bpPrintResult(lockedBP);

    resultLocked = true;

    Serial.println(F("\n========================================================"));
    Serial.println(F(">>> [SELESAI] Hasil Akhir 30 Detik Berhasil Didapatkan & Dikunci! <<<"));
    Serial.print(F(">>> Heart Rate : ")); Serial.print((int)round(lockedHR)); Serial.println(F(" BPM"));
    Serial.print(F(">>> SpO2       : ")); Serial.print(lockedSpO2, 1); Serial.println(F(" %"));
    if (isfinite(lockedRR))
    {
      Serial.print(F(">>> Resp. Rate : ")); Serial.print(lockedRR, 1); Serial.println(F(" BrPM"));
    }
    Serial.print(F(">>> Detak Valid: ")); Serial.print(lockedBeats); Serial.println(F(" beat"));
    if (isfinite(lockedSBP))
    {
      Serial.print(F(">>> SBP / DBP  : ")); Serial.print(lockedSBP, 0); Serial.print(F(" / "));
      Serial.print(lockedDBP, 0); Serial.println(F(" mmHg (CAE)"));
    }

    if (rm4TrialRunning)
    {
      Serial.println(F("Nilai dikunci di layar OLED. Trial akan selesai otomatis."));

      // Populate RM4 system result
      rm4System.valid = true;
      rm4System.hrBpm = lockedHR;
      rm4System.spo2Pct = lockedSpO2;
      rm4System.rrBpm = lockedRR;
      rm4System.robustBeats = robustBeats;
      rm4System.screenedBeats = screenedBeats;
      rm4System.samples50Hz = windowCount;
      rm4System.meanR = robustMeanR;

      // Calculate R std
      double sumR2 = 0.0;
      for (uint16_t i = 0; i < robustBeats; i++)
      {
        double d = e77RobustR[i] - robustMeanR;
        sumR2 += d * d;
      }
      rm4System.stdR = robustBeats > 1 ? sqrt(sumR2 / (robustBeats - 1)) : 0.0;

      // Calculate per-beat SpO2 stats
      double spSum = 0.0, spSum2 = 0.0;
      for (uint16_t i = 0; i < robustBeats; i++)
      {
        double sp = proposalSpO2(e77RobustR[i]);
        spSum += sp;
        spSum2 += sp * sp;
      }
      rm4System.perBeatSpO2Mean = spSum / robustBeats;
      double varSp = max(0.0, spSum2 / robustBeats - rm4System.perBeatSpO2Mean * rm4System.perBeatSpO2Mean);
      rm4System.perBeatSpO2Std = sqrt(varSp);
    }
    else
    {
      Serial.println(F("Nilai dikunci di layar OLED sampai jari dicabut."));
    }
    Serial.println(F("========================================================\n"));
  }
}

// ============================================================
// SENSOR START/STOP
// ============================================================
bool isrAttached = false;

void detachSensorInterrupt()
{
  if (isrAttached)
  {
    detachInterrupt(digitalPinToInterrupt(INT_PIN));
    isrAttached = false;
  }
}

void attachSensorInterrupt()
{
  if (!isrAttached)
  {
    attachInterrupt(digitalPinToInterrupt(INT_PIN),
                    max30102ISR,
                    FALLING);
    isrAttached = true;
  }
}

void setActiveLedBrightness()
{
  particleSensor.setPulseAmplitudeRed(LED_BRIGHTNESS);
  particleSensor.setPulseAmplitudeIR(LED_BRIGHTNESS);
}

void setLowPowerLedBrightness()
{
  particleSensor.setPulseAmplitudeRed(LOW_POWER_LED_BRIGHTNESS);
  particleSensor.setPulseAmplitudeIR(LOW_POWER_LED_BRIGHTNESS);
}

// Urutan wake identik dengan RM4_vital_sign_validation (terbukti ISR berjalan)
void startSensorFromShutdown()
{
  // Same validated sensor configuration.
  particleSensor.setup(
    LED_BRIGHTNESS,
    SENSOR_AVERAGING,
    SENSOR_LED_MODE,
    SAMPLE_RATE_HZ,
    SENSOR_PULSE_WIDTH,
    SENSOR_ADC_RANGE
  );

  delay(10);

  // Shutdown sementara selama konfigurasi FIFO/interrupt
  writeRegister8(REG_MODE_CONFIG,
                 readRegister8(REG_MODE_CONFIG) | 0x80);
  delay(5);

  writeRegister8(REG_INT_ENABLE_1, 0x00);
  writeRegister8(REG_FIFO_CONFIG, 0x18); // Rollover Enable + A_FULL 24
  resetFIFO();

  noInterrupts();
  isrQueueWrite = 0;
  isrQueueRead = 0;
  isrQueueCount = 0;
  interrupts();

  attachSensorInterrupt();
  writeRegister8(REG_INT_ENABLE_1, 0x80); // A_FULL
  readRegister8(REG_INT_STATUS_1);        // clear startup state once
  resetFIFO();

  // Keluar dari shutdown -> sampling 400 Hz dimulai
  uint8_t mode = readRegister8(REG_MODE_CONFIG);
  mode &= (uint8_t)~0x80;
  writeRegister8(REG_MODE_CONFIG, mode);
  delay(10);

  setActiveLedBrightness();
}

void startActiveSession()
{
  // 1. Bangunkan layar OLED
  if (oledReady)
  {
    display.ssd1306_command(SSD1306_DISPLAYON);
    oledOn = true;
    display.dim(false);
  }

  // 2. Reset antrean data & window buffer
  resetAcquisitionState();

  // 3. Inisialisasi ulang silikon sensor MAX30102
  startSensorFromShutdown();

  lowPowerMode = false;
  lowPowerFingerHighSamples = 0;
  fingerOffDropSamples = 0;
  fingerPresent = true;
  lastFingerSeenMs = millis();

  updateOLED(true);
  Serial.println(F(">>> [ACTIVE] Sistem Siap: 400 Hz, ISR Aktif, OLED Menyala <<<\n"));
}

// ============================================================
// OLED
// ============================================================
void oledPower(bool on)
{
  if (!oledReady) return;
  display.ssd1306_command(on ? SSD1306_DISPLAYON : SSD1306_DISPLAYOFF);
  oledOn = on;
}

void drawCentered(const char *txt, uint8_t size, int16_t y)
{
  int16_t x1, y1;
  uint16_t w, h;
  display.setTextSize(size);
  display.getTextBounds(txt, 0, y, &x1, &y1, &w, &h);
  int16_t x = (OLED_WIDTH - (int16_t)w) / 2;
  display.setCursor(x, y);
  display.print(txt);
}

static float getDisplayHR()
{
  if (isfinite(lockedHR)) return (float)lockedHR;
  if (rm4System.valid && isfinite(rm4System.hrBpm)) return (float)rm4System.hrBpm;
  return NAN;
}

static float getDisplaySpO2()
{
  if (isfinite(lockedSpO2)) return (float)lockedSpO2;
  if (rm4System.valid && isfinite(rm4System.spo2Pct)) return (float)rm4System.spo2Pct;
  return NAN;
}

static float getDisplaySBP()
{
  if (isfinite(lockedSBP)) return (float)lockedSBP;
  if (isfinite(rm4SystemExtra.sbp)) return (float)rm4SystemExtra.sbp;
  return NAN;
}

static float getDisplayDBP()
{
  if (isfinite(lockedDBP)) return (float)lockedDBP;
  if (isfinite(rm4SystemExtra.dbp)) return (float)rm4SystemExtra.dbp;
  return NAN;
}

static float getDisplayRR()
{
  if (isfinite(lockedRR)) return (float)lockedRR;
  if (rm4System.valid && isfinite(rm4System.rrBpm)) return (float)rm4System.rrBpm;
  if (isfinite(rm4SystemExtra.rrBpm)) return (float)rm4SystemExtra.rrBpm;
  return NAN;
}

void drawAlternatingVitalSigns(bool showPage2, const char *footerText)
{
  // --- HEADER (y: 2..12) ---
  display.setTextSize(1);
  display.setCursor(2, 2);
  if (rm4TrialRunning || rm4WaitingForReference)
  {
    display.print(rm4Meta.condition);
    display.print(" #");
    display.print(rm4Meta.trialNumber);
  }
  else
  {
    display.print("Pulse Oximeter");
  }
  display.drawFastHLine(0, 12, 128, SSD1306_WHITE);

  float hr = getDisplayHR();
  float spo2 = getDisplaySpO2();
  float sbp = getDisplaySBP();
  float dbp = getDisplayDBP();
  float rr = getDisplayRR();

  if (!showPage2)
  {
    // ==========================================
    // PAGE 1: HEART RATE & SpO2 (div y: 16..49)
    // ==========================================
    // Line 1: Heart Rate (y: 16..31)
    display.setTextSize(2);
    display.setCursor(4, 16);
    display.print("HR  :");
    if (isfinite(hr))
    {
      int hrVal = (int)lround(hr);
      if (hrVal < 100) display.print(" ");
      display.print(hrVal);
    }
    else
    {
      display.print(" --");
    }
    display.setTextSize(1);
    display.setCursor(96, 22);
    display.print(" BPM");

    // Line 2: SpO2 (y: 34..49)
    display.setTextSize(2);
    display.setCursor(4, 34);
    display.print("SpO2:");
    if (isfinite(spo2))
    {
      int spVal = (int)lround(spo2);
      if (spVal < 100) display.print(" ");
      display.print(spVal);
    }
    else
    {
      display.print(" --");
    }
    display.setTextSize(1);
    display.setCursor(96, 40);
    display.print(" %");
  }
  else
  {
    // ==========================================
    // PAGE 2: BLOOD PRESSURE & RR (div y: 16..49)
    // ==========================================
    // Line 1: Blood Pressure (y: 16..31)
    if (isfinite(sbp) && isfinite(dbp))
    {
      int sVal = (int)lround(sbp);
      int dVal = (int)lround(dbp);
      if (sVal >= 100 && dVal >= 100)
      {
        display.setTextSize(1);
        display.setCursor(2, 21);
        display.print("BP:");
        display.setTextSize(2);
        display.setCursor(22, 16);
        display.print(sVal);
        display.print('/');
        display.print(dVal);
        display.setTextSize(1);
        display.setCursor(104, 21);
        display.print("mmHg");
      }
      else
      {
        display.setTextSize(2);
        display.setCursor(2, 16);
        display.print("BP");
        display.setCursor(28, 16);
        if (sVal < 100) display.print(" ");
        display.print(sVal);
        display.print('/');
        display.print(dVal);
        display.setTextSize(1);
        display.setCursor(102, 22);
        display.print("mmHg");
      }
    }
    else
    {
      display.setTextSize(2);
      display.setCursor(2, 16);
      display.print("BP");
      display.setCursor(28, 16);
      display.print(" --/--");
      display.setTextSize(1);
      display.setCursor(102, 22);
      display.print("mmHg");
    }

    // Line 2: Respiratory Rate (y: 34..49)
    display.setTextSize(2);
    display.setCursor(4, 34);
    display.print("RR  :");
    if (isfinite(rr))
    {
      int rrVal = (int)lround(rr);
      if (rrVal < 10) display.print("  ");
      else if (rrVal < 100) display.print(" ");
      display.print(rrVal);
    }
    else
    {
      display.print(" --");
    }
    display.setTextSize(1);
    display.setCursor(96, 40);
    display.print(" BrPM");
  }

  // --- FOOTER (y: 51..63) ---
  display.drawFastHLine(0, 51, 128, SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(2, 54);
  if (footerText != nullptr)
  {
    display.print(footerText);
  }
  display.setCursor(98, 54);
  display.print(showPage2 ? "[2/2]" : "[1/2]");
}

void updateOLED(bool force)
{
  if (!oledReady) return;

  uint32_t now = millis();
  if (!force && (now - lastOledUpdateMs < 200))
    return;
  lastOledUpdateMs = now;

  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);

  // Mekanisme berganti tampilan tiap 3 detik (3000 ms)
  bool showPage2 = ((now / 3000) % 2) == 1;

  if (lowPowerMode)
  {
    if (rm4WaitingForReference)
    {
      // Tampilkan hasil akhir bergantian tiap 3 detik saat menunggu input referensi
      drawAlternatingVitalSigns(showPage2, "Ketik REF di PC");
    }
    else
    {
      drawCentered("STANDBY", 2, 4);
      display.drawFastHLine(14, 24, 100, SSD1306_WHITE);

      if (rm4TrialRunning)
      {
        // Menunggu jari di awal trial
        display.setTextSize(1);
        display.setCursor(4, 30);
        display.print("Trial: ");
        display.print(rm4Meta.condition);
        display.print(" #");
        display.print(rm4Meta.trialNumber);
        drawCentered("Tempelkan Jari", 1, 44);
        drawCentered("Untuk Mengukur", 1, 54);
      }
      else
      {
        drawCentered("Kirim Perintah", 1, 30);
        drawCentered("Trial via Serial", 1, 42);
        drawCentered("N / W / R", 1, 54);
      }
    }
    display.display();
    return;
  }

  // ACTIVE MODE: Jika hasil sudah terkunci (pengukuran 30s selesai)
  if (resultLocked)
  {
    const char *footerMsg = fingerPresent ? "[OK] Cabut Jari" : "Jari Lepas";
    drawAlternatingVitalSigns(showPage2, footerMsg);
    display.display();
    return;
  }

  // ACTIVE MODE: Proses pengukuran berjalan (0..30s)
  // --- HEADER (y: 2..12) ---
  display.setTextSize(1);
  display.setCursor(4, 2);
  if (rm4TrialRunning)
  {
    display.print(rm4Meta.condition);
    display.print(" #");
    display.print(rm4Meta.trialNumber);
  }
  else
  {
    display.print("Pulse Oximeter");
  }
  display.drawFastHLine(0, 12, 128, SSD1306_WHITE);

  // --- LINE 1: HEART RATE (y: 16..31) ---
  display.setTextSize(2);
  display.setCursor(4, 16);
  display.print("HR  :");
  display.print(" --");
  display.setTextSize(1);
  display.setCursor(96, 22);
  display.print(" BPM");

  // --- LINE 2: SpO2 (y: 34..49) ---
  display.setTextSize(2);
  display.setCursor(4, 34);
  display.print("SpO2:");
  display.print(" --");
  display.setTextSize(1);
  display.setCursor(96, 40);
  display.print(" %");

  // --- LINE 3: STATUS & PROGRESS (y: 53..62) ---
  display.drawFastHLine(0, 51, 128, SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(4, 54);

  if (!fingerPresent)
  {
    uint32_t elapsed = now - lastFingerSeenMs;
    uint32_t remSec = (elapsed < NO_FINGER_TIMEOUT_MS) ? ((NO_FINGER_TIMEOUT_MS - elapsed) / 1000 + 1) : 0;
    display.print("Jari Lepas -> Off ");
    display.print(remSec);
    display.print("s");
  }
  else if (windowCount < WINDOW_SAMPLES)
  {
    display.print((float)windowCount / OUTPUT_RATE_HZ, 1);
    display.print("/30s");

    // Mini progress bar di kanan layar
    display.drawRect(74, 54, 50, 8, SSD1306_WHITE);
    int fillW = ((uint32_t)windowCount * 46) / WINDOW_SAMPLES;
    if (fillW > 0)
    {
      if (fillW > 46) fillW = 46;
      display.fillRect(76, 56, fillW, 4, SSD1306_WHITE);
    }
  }
  else
  {
    display.print("Stabilisasi Sinyal...");
  }

  display.display();
}

// ============================================================
// LOW POWER
// ============================================================
void enterLowPowerMode()
{
  if (lowPowerMode) return;

  // Jika trial berjalan dan hasil sudah terkunci, finalisasi trial sebelum buffer window di-reset!
  if (rm4TrialRunning && rm4System.valid)
  {
    rm4FinishTrial();
  }

  lowPowerMode = true;
  lowPowerFingerHighSamples = 0;
  fingerPresent = false;
  fingerOffDropSamples = 0;
  latestRawIR = 0;
  latestRawRed = 0;

  // Hapus konteks pengukuran lama untuk sesi berikutnya HANYA jika TIDAK sedang menunggu referensi
  resultValid = false;
  liveHR = NAN;
  liveSpO2 = NAN;
  liveRobustBeats = 0;
  if (!rm4WaitingForReference)
  {
    resultLocked = false;
    lockedHR = NAN;
    lockedSpO2 = NAN;
    lockedRR = NAN;
    lockedBeats = 0;
    lockedSBP = NAN;
    lockedDBP = NAN;
    lockedBP.valid = false;
  }
  resetWindow();
  resetFilters();

  // 1. Matikan ISR hardware
  detachSensorInterrupt();

  // 2. Kontrol layar OLED: jika menunggu input referensi, biarkan OLED menyala
  if (oledReady)
  {
    if (rm4WaitingForReference)
    {
      if (!oledOn)
      {
        display.ssd1306_command(SSD1306_DISPLAYON);
        oledOn = true;
      }
      updateOLED(true);
    }
    else
    {
      display.clearDisplay();
      display.display();
      display.ssd1306_command(SSD1306_DISPLAYOFF);
      oledOn = false;
    }
  }

  // 3. Sensor masuk mode siaga hemat daya
  particleSensor.setPulseAmplitudeRed(0);
  particleSensor.setPulseAmplitudeIR(LOW_POWER_LED_BRIGHTNESS);

  // Nonaktifkan interupsi sensor & bersihkan FIFO
  writeRegister8(REG_INT_ENABLE_1, 0x00);
  writeRegister8(REG_FIFO_CONFIG, 0x18);
  resetFIFO();
  readRegister8(REG_INT_STATUS_1);
  particleSensor.clearFIFO();

  ringWrite = 0;
  ringRead = 0;
  ringCount = 0;

  Serial.println(F("\n>>> [POWER] Masuk LOW POWER: SENSOR STANDBY <<<"));
}

void lowPowerService()
{
  static uint32_t lastCheckMs = 0;
  uint32_t now = millis();

  if (now - lastCheckMs < 150)
    return;
  lastCheckMs = now;

  // Baca sampel terbaru dari sensor
  particleSensor.check();
  uint32_t irVal = particleSensor.getIR();
  latestRawIR = irVal;

  if (irVal < 200 || irVal > 262143)
  {
    particleSensor.clearFIFO();
    return;
  }

  // Jika jari terdeteksi:
  if (irVal >= LOW_POWER_FINGER_IR_THRESHOLD)
  {
    lowPowerFingerHighSamples++;
    if (lowPowerFingerHighSamples >= 2)
    {
      Serial.println(F("\n>>> [WAKEUP] Jari Terdeteksi! Membangunkan Sistem ke ACTIVE MODE... <<<"));
      startActiveSession();
    }
  }
  else
  {
    lowPowerFingerHighSamples = 0;
  }
}

// ============================================================
// RM4 TRIAL MANAGEMENT
// ============================================================
void rm4StartTrial(char condition, uint8_t trialNumber)
{
  if (rm4TrialRunning || rm4WaitingForReference)
  {
    Serial.println(F("Trial / referensi sebelumnya masih aktif."));
    return;
  }

  memset(&rm4Meta, 0, sizeof(rm4Meta));
  strncpy(rm4Meta.condition, rm4ConditionName(condition),
          sizeof(rm4Meta.condition) - 1);
  rm4Meta.trialNumber = trialNumber;
  rm4Meta.active = true;

  rm4ResetReference();
  rm4System.valid = false;
  rm4System.hrBpm = NAN;
  rm4System.spo2Pct = NAN;
  rm4System.robustBeats = 0;
  rm4System.screenedBeats = 0;
  rm4System.meanR = NAN;
  rm4System.stdR = NAN;
  rm4System.perBeatSpO2Mean = NAN;
  rm4System.perBeatSpO2Std = NAN;

  resultLocked = false;
  lockedHR = NAN;
  lockedSpO2 = NAN;
  lockedRR = NAN;
  lockedBeats = 0;
  lockedSBP = NAN;
  lockedDBP = NAN;
  lockedBP.valid = false;

  rm4TrialRunning = true;

  Serial.println();
  Serial.println(F("============================================================"));
  Serial.printf("RM4 TRIAL START | SUBJECT=%s | CONDITION=%s | TRIAL=%u\n",
                rm4SubjectId, rm4Meta.condition, rm4Meta.trialNumber);
  Serial.println(F("============================================================"));
  Serial.println(F("Durasi akuisisi : 30 s"));
  Serial.println(F("Sampling Sensor : 400 Hz"));
  Serial.println(F("Pipeline HR/SpO2: Desimasi 8x -> 50 Hz (1500 sampel)"));
  Serial.println(F("Pipeline BP     : Desimasi 4x -> 100 Hz (3000 sampel)"));
  Serial.printf("Model BP        : CAE (Ali et al. 2023), PPG %d Hz\n", BP_FS);
  Serial.println(F("============================================================"));
  Serial.println(F("Tempelkan jari untuk memulai pengukuran...\n"));

  // Jika sudah di active mode, reset dan lanjutkan
  // Jika di low power, bangunkan saat jari ditempel
  if (!lowPowerMode)
  {
    resetAcquisitionState();
  }

  if (oledReady && !oledOn)
  {
    display.ssd1306_command(SSD1306_DISPLAYON);
    oledOn = true;
  }

  updateOLED(true);
}

void rm4EmitWaveformCSV()
{
  // Linearize the circular window for CSV output
  uint16_t oldestIdx = windowWrite; // next write = oldest
  uint16_t numSamples = windowCount;

  Serial.println(F("TRIAL_WAVEFORM_CSV_BEGIN"));
  Serial.println(F("subject_id,condition,trial,sample_index,timestamp_us,filtered_red,filtered_ir"));
  for (uint16_t i = 0; i < numSamples; i++)
  {
    uint16_t idx = (oldestIdx + i) % WINDOW_SAMPLES;
    Serial.print(rm4SubjectId); Serial.print(',');
    Serial.print(rm4Meta.condition); Serial.print(',');
    Serial.print(rm4Meta.trialNumber); Serial.print(',');
    Serial.print(windowSampleIndex[idx]); Serial.print(',');
    Serial.print((long long)windowTs[idx]); Serial.print(',');
    Serial.print(windowRed[idx], 6); Serial.print(',');
    Serial.println(windowIR[idx], 6);
  }
  Serial.println(F("TRIAL_WAVEFORM_CSV_END"));
}

void rm4EmitSummaryCSV()
{
  auto printNum = [](double v)
  {
    if (isfinite(v)) Serial.print(v, 4);
    else Serial.print("NA");
  };

  double hrErr = (rm4System.valid && rm4ValidNumber(rm4Reference.hrBpm))
                 ? fabs(rm4System.hrBpm - rm4Reference.hrBpm) : NAN;
  double spErr = (rm4System.valid && rm4ValidNumber(rm4Reference.spo2Pct))
                 ? fabs(rm4System.spo2Pct - rm4Reference.spo2Pct) : NAN;
  double sbpErr = (rm4ValidNumber(rm4SystemExtra.sbp) && rm4ValidNumber(rm4Reference.sbp))
                  ? fabs(rm4SystemExtra.sbp - rm4Reference.sbp) : NAN;
  double dbpErr = (rm4ValidNumber(rm4SystemExtra.dbp) && rm4ValidNumber(rm4Reference.dbp))
                  ? fabs(rm4SystemExtra.dbp - rm4Reference.dbp) : NAN;
  double sysRR = isfinite(rm4System.rrBpm) ? rm4System.rrBpm : rm4SystemExtra.rrBpm;
  double rrErr = (rm4ValidNumber(sysRR) && rm4ValidNumber(rm4Reference.rrBpm))
                 ? fabs(sysRR - rm4Reference.rrBpm) : NAN;

  Serial.println(F("TRIAL_SUMMARY_CSV"));
  Serial.println(F("subject_id,condition,trial,system_hr_bpm,ref_hr_bpm,hr_abs_error_bpm,system_spo2_pct,ref_spo2_pct,spo2_abs_error_pct,system_sbp,ref_sbp,sbp_abs_error,system_dbp,ref_dbp,dbp_abs_error,system_rr_bpm,ref_rr_bpm,rr_abs_error_bpm,robust_beats,screened_beats,mean_R,std_R,perbeat_spo2_mean,perbeat_spo2_std,samples_50hz"));

  Serial.print(rm4SubjectId); Serial.print(',');
  Serial.print(rm4Meta.condition); Serial.print(',');
  Serial.print(rm4Meta.trialNumber); Serial.print(',');
  printNum(rm4System.hrBpm); Serial.print(',');
  printNum(rm4Reference.hrBpm); Serial.print(',');
  printNum(hrErr); Serial.print(',');
  printNum(rm4System.spo2Pct); Serial.print(',');
  printNum(rm4Reference.spo2Pct); Serial.print(',');
  printNum(spErr); Serial.print(',');
  printNum(rm4SystemExtra.sbp); Serial.print(',');
  printNum(rm4Reference.sbp); Serial.print(',');
  printNum(sbpErr); Serial.print(',');
  printNum(rm4SystemExtra.dbp); Serial.print(',');
  printNum(rm4Reference.dbp); Serial.print(',');
  printNum(dbpErr); Serial.print(',');
  printNum(sysRR); Serial.print(',');
  printNum(rm4Reference.rrBpm); Serial.print(',');
  printNum(rrErr); Serial.print(',');
  Serial.print(rm4System.robustBeats); Serial.print(',');
  Serial.print(rm4System.screenedBeats); Serial.print(',');
  printNum(rm4System.meanR); Serial.print(',');
  printNum(rm4System.stdR); Serial.print(',');
  printNum(rm4System.perBeatSpO2Mean); Serial.print(',');
  printNum(rm4System.perBeatSpO2Std); Serial.print(',');
  Serial.println(rm4System.samples50Hz > 0 ? rm4System.samples50Hz : windowCount);
  Serial.println(F("TRIAL_SUMMARY_CSV_END"));
}

void rm4FinishTrial()
{
  rm4TrialRunning = false;

  Serial.println();
  Serial.println(F("============================================================"));
  Serial.println(F("RM4 ACQUISITION COMPLETE"));
  Serial.println(F("============================================================"));
  Serial.print(F("50 Hz samples acquired : "));
  Serial.println(windowCount);

  // Emit CSV waveform data
  rm4EmitWaveformCSV();
  bpEmitDebugCSV(rm4SubjectId, rm4Meta.condition, rm4Meta.trialNumber);

  // Print system result
  Serial.println();
  Serial.println(F("============================================================"));
  Serial.println(F("RM4 SYSTEM RESULT"));
  Serial.println(F("============================================================"));
  if (rm4System.valid)
  {
    Serial.print(F("HR       : ")); Serial.println(rm4System.hrBpm, 3);
    Serial.print(F("SpO2     : ")); Serial.println(rm4System.spo2Pct, 4);
    if (isfinite(rm4System.rrBpm))
    {
      Serial.print(F("RR (ML)  : ")); Serial.print(rm4System.rrBpm, 2); Serial.println(F(" BrPM"));
    }
    else
    {
      Serial.println(F("RR (ML)  : NA"));
    }
    Serial.print(F("SBP/DBP  : "));
    if (isfinite(rm4SystemExtra.sbp))
    {
      Serial.print(rm4SystemExtra.sbp, 2); Serial.print(F(" / "));
      Serial.print(rm4SystemExtra.dbp, 2); Serial.println(F(" mmHg (CAE)"));
    }
    else Serial.println(F("NA"));
    Serial.print(F("Beats    : ")); Serial.println(rm4System.robustBeats);
    Serial.print(F("Mean R   : ")); Serial.println(rm4System.meanR, 8);
    Serial.print(F("Std R    : ")); Serial.println(rm4System.stdR, 8);
  }
  else
  {
    Serial.println(F("HR/SpO2 result INVALID"));
  }
  Serial.println(F("============================================================"));

  rm4WaitingForReference = true;
  rm4PromptReference();
}

void rm4PromptReference()
{
  Serial.println();
  Serial.println(F("============================================================"));
  Serial.println(F("ENTER REFERENCE VALUES"));
  Serial.println(F("============================================================"));
  Serial.println(F("REF,HR,SpO2,SBP,DBP,RR"));
  Serial.println(F("Gunakan -1 jika parameter tidak tersedia."));
  Serial.println(F("Contoh: REF,88,98,120,78,16"));
  Serial.println();
  Serial.println(F("HR/SpO2  : pulse oximeter"));
  Serial.println(F("SBP/DBP  : validated cuff BP monitor"));
  Serial.println(F("RR       : appropriate respiratory reference"));
  Serial.println(F("============================================================"));

  // Nyalakan OLED untuk menampilkan status REF input
  if (oledReady && !oledOn)
  {
    display.ssd1306_command(SSD1306_DISPLAYON);
    oledOn = true;
  }
  updateOLED(true);
}

bool rm4ParseReference(const String &line)
{
  double hr, sp, sbp, dbp, rr;
  int n = sscanf(line.c_str(), "REF,%lf,%lf,%lf,%lf,%lf", &hr, &sp, &sbp, &dbp, &rr);
  if (n != 5) return false;

  rm4Reference.entered = true;
  rm4Reference.hrBpm = hr >= 0.0 ? hr : NAN;
  rm4Reference.spo2Pct = sp >= 0.0 ? sp : NAN;
  rm4Reference.sbp = sbp >= 0.0 ? sbp : NAN;
  rm4Reference.dbp = dbp >= 0.0 ? dbp : NAN;
  rm4Reference.rrBpm = rr >= 0.0 ? rr : NAN;
  return true;
}

bool rm4ParseSystemExtra(const String &line)
{
  double sbp, dbp, rr;
  int n = sscanf(line.c_str(), "SYS,%lf,%lf,%lf", &sbp, &dbp, &rr);
  if (n != 3) return false;
  rm4SystemExtra.sbp = sbp >= 0.0 ? sbp : NAN;
  rm4SystemExtra.dbp = dbp >= 0.0 ? dbp : NAN;
  rm4SystemExtra.rrBpm = rr >= 0.0 ? rr : NAN;
  return true;
}

void rm4HandleCommand(String line)
{
  line.trim();
  if (!line.length()) return;

  // Set subject ID
  if (line.startsWith("ID,"))
  {
    String id = line.substring(3);
    id.trim();
    if (id.length() == 0 || id.length() >= sizeof(rm4SubjectId))
    {
      Serial.println(F("ID tidak valid. Gunakan ID,S01 (max 15 karakter)."));
      return;
    }
    id.toCharArray(rm4SubjectId, sizeof(rm4SubjectId));
    Serial.print(F("Subject ID diset ke: "));
    Serial.println(rm4SubjectId);
    return;
  }

  // Help command
  if (line.equalsIgnoreCase("HELP"))
  {
    Serial.println(F("==================== HELP RM4 (1x TRIAL PER KONDISI) ===================="));
    Serial.println(F("N           = trial Normal"));
    Serial.println(F("W           = trial After walking"));
    Serial.println(F("R           = trial After Running"));
    Serial.println(F("ID,S01      = set subject ID tanpa re-upload"));
    Serial.println(F("REF,hr,spo2,sbp,dbp,rr = referensi"));
    Serial.println(F("SYS,sbp,dbp,rr = optional system BP/RR"));
    Serial.println(F("CANCEL      = batalkan input referensi -> kembali ke STANDBY"));
    Serial.println(F("BPTEST      = uji mandiri model BP (sinyal MIMIC II 100 Hz)"));
    Serial.println(F("BPINFO      = info model BP & memori"));
    Serial.println(F("WAKE        = bangunkan sistem manual"));
    Serial.println(F("RESET       = software reset ESP32 (bisa dipanggil kapan saja)"));
    Serial.println(F("=========================================================================="));
    return;
  }

  if (line.equalsIgnoreCase("BPTEST")) { bpSelfTest(); return; }
  if (line.equalsIgnoreCase("BPINFO")) { bpPrintInfo(); return; }

  // Software reset: RESET (selalu bisa dipanggil kapan saja, termasuk saat input referensi)
  if (line.equalsIgnoreCase("RESET"))
  {
    Serial.println(F("Software reset requested..."));
    Serial.flush();
    delay(50);
    ESP.restart();
    return;
  }

  // Handle reference entry when waiting
  if (rm4WaitingForReference)
  {
    // Batal / Lewati input referensi -> kembali ke mode STANDBY tanpa reboot
    if (line.equalsIgnoreCase("CANCEL") || line.equalsIgnoreCase("SKIP") ||
        line.equalsIgnoreCase("BATAL")  || line.equalsIgnoreCase("ABORT"))
    {
      Serial.println(F("\n[RM4] Input referensi dibatalkan. Kembali ke mode STANDBY."));
      rm4WaitingForReference = false;
      rm4TrialRunning = false;
      rm4Meta.active = false;
      resultLocked = false;
      lockedHR = NAN;
      lockedSpO2 = NAN;
      lockedRR = NAN;
      lockedSBP = NAN;
      lockedDBP = NAN;
      lockedBP.valid = false;
      enterLowPowerMode();
      return;
    }

    if (rm4ParseSystemExtra(line))
    {
      Serial.println(F("System BP/RR tersimpan. Masukkan REF,... untuk generate baris final."));
      return;
    }

    if (rm4ParseReference(line))
    {
      rm4EmitSummaryCSV();
      rm4WaitingForReference = false;
      rm4Meta.active = false;
      resultLocked = false;
      lockedHR = NAN;
      lockedSpO2 = NAN;
      lockedRR = NAN;
      lockedSBP = NAN;
      lockedDBP = NAN;
      lockedBP.valid = false;

      Serial.println(F("Referensi tersimpan. Siap untuk trial berikutnya."));
      Serial.println();

      // Matikan OLED setelah referensi selesai
      if (oledReady)
      {
        display.clearDisplay();
        display.display();
        display.ssd1306_command(SSD1306_DISPLAYOFF);
        oledOn = false;
      }
      return;
    }

    // Jika pengguna langsung mengirim perintah trial baru (N / W / R),
    // batalkan referensi lama dan langsung mulai trial baru!
    char nextCond;
    uint8_t nextTr;
    if (rm4ValidCommandTrial(line, nextCond, nextTr))
    {
      Serial.println(F("\n[RM4] Melewati input referensi sebelumnya. Memulai trial baru..."));
      rm4WaitingForReference = false;
      rm4TrialRunning = false;
      rm4Meta.active = false;
      rm4StartTrial(nextCond, nextTr);
      return;
    }

    Serial.println(F("Tidak valid. Gunakan REF,hr,spo2,sbp,dbp,rr atau ketik CANCEL / RESET"));
    return;
  }

  // Trial commands: N, W, R
  char condition;
  uint8_t trial;
  if (rm4ValidCommandTrial(line, condition, trial))
  {
    rm4StartTrial(condition, trial);
    return;
  }

  // Manual wake: WAKE
  if (line.equalsIgnoreCase("WAKE"))
  {
    Serial.println(F("\n[CMD] Membangunkan / Reset Sesi Pengukuran..."));
    startActiveSession();
    return;
  }

  // Backward compatibility warning jika user mengetik D/J/L
  char condChar = (char)toupper((unsigned char)line.charAt(0));
  if (line.length() >= 1 && (condChar == 'D' || condChar == 'J' || condChar == 'L'))
  {
    Serial.println(F("Perintah trial diperbarui! Cukup ketik huruf:"));
    Serial.println(F("  N untuk Normal"));
    Serial.println(F("  W untuk After walking"));
    Serial.println(F("  R untuk After Running"));
    return;
  }

  Serial.println(F("Perintah tidak dikenal. Ketik HELP."));
}

void rm4ServiceSerial()
{
  while (Serial.available())
  {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r')
    {
      if (rm4SerialLine.length())
      {
        rm4HandleCommand(rm4SerialLine);
        rm4SerialLine = "";
      }
    }
    else
    {
      rm4SerialLine += c;
      if (rm4SerialLine.length() > 100) rm4SerialLine = "";
    }
  }
}

// ============================================================
// SETUP
// ============================================================
void setup()
{
  Serial.begin(115200);
  delay(200);

  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(400000);

  // OLED shares the same I2C bus: MAX30102 = 0x57, OLED = 0x3C.
  if (display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR))
  {
    oledReady = true;
    oledOn = true;
    display.clearDisplay();
    display.setTextColor(SSD1306_WHITE);
    drawCentered("RM4 Validation", 1, 16);
    drawCentered("Initializing...", 1, 32);
    display.display();
  }

  pinMode(INT_PIN, INPUT_PULLUP);

  if (!particleSensor.begin(Wire, I2C_SPEED_FAST))
  {
    if (oledReady)
    {
      display.clearDisplay();
      display.setTextColor(SSD1306_WHITE);
      drawCentered("MAX30102", 2, 10);
      drawCentered("NOT FOUND", 2, 34);
      display.display();
    }

    Serial.println(F("MAX30102 NOT FOUND!"));
    while (true)
      delay(1000);
  }

  // Use the validated active configuration.
  particleSensor.setup(
    LED_BRIGHTNESS,
    SENSOR_AVERAGING,
    SENSOR_LED_MODE,
    SAMPLE_RATE_HZ,
    SENSOR_PULSE_WIDTH,
    SENSOR_ADC_RANGE
  );

  delay(20);

  #if ENABLE_ML_RESPIRATORY_RATE
  Serial.println(F("[ML RR] Mempersiapkan model 1D CNN INT8..."));
  rrTfliteReady = setupTFLite();
  if (rrTfliteReady) {
    Serial.println(F("[ML RR] Model siap digunakan."));
  } else {
    Serial.println(F("[ML RR] Gagal memuat model. Estimasi RR otomatis dinonaktifkan."));
  }
  #endif

  Serial.println(F("[BP] Mempersiapkan model CAE SBP/DBP..."));
  if (!bpSetup())
    Serial.println(F("[BP] Gagal memuat model BP. Estimasi SBP/DBP dinonaktifkan."));

  // Setup sensor lalu langsung masuk low-power untuk menunggu perintah trial
  resetAcquisitionState();

  Serial.println();
  Serial.println(F("================================================"));
  Serial.println(F("RM4 HUMAN SUBJECT VALIDATION FIRMWARE"));
  Serial.println(F("================================================"));
  Serial.println(F("Struktur    : Prototype_Final (OLED, Low Power, 30s Spot-Check)"));
  Serial.println(F("Algoritma   : E7.7 Frozen HR + Robust SpO2"));
  #if ENABLE_ML_RESPIRATORY_RATE
  Serial.println(F("Model RR    : 1D CNN Full INT8 (DWT db2 L4, 65 Features)"));
  #else
  Serial.println(F("Model RR    : Nonaktif (ENABLE_ML_RESPIRATORY_RATE = 0)"));
  #endif
  Serial.println(F("Pipeline HR/SpO2/RR : MAX30102 400 Hz -> LPF 10 Hz -> Dec x8 -> 50 Hz (1500 sampel)"));
  Serial.println(F("Pipeline BP         : MAX30102 400 Hz -> Dec x4 -> 100 Hz (3000 sampel) -> Bandpass 0.5-6 Hz"));
  Serial.printf("Model BP            : CAE (Ali et al. 2023), PPG %d Hz, 4 fitur, matriks 8x4\n", BP_FS);
  Serial.println();
  Serial.print(F("Subject ID  : ")); Serial.println(rm4SubjectId);
  Serial.println();
  Serial.println(F("PERINTAH TRIAL (1x Trial per Kondisi):"));
  Serial.println(F("  N = Normal"));
  Serial.println(F("  W = After walking"));
  Serial.println(F("  R = After Running"));
  Serial.println();
  Serial.println(F("PERINTAH LAIN:"));
  Serial.println(F("  ID,S01     = set subject ID"));
  Serial.println(F("  REF,...    = masukkan referensi (setelah trial selesai)"));
  Serial.println(F("  CANCEL     = batalkan input referensi -> kembali ke STANDBY"));
  Serial.println(F("  SYS,...    = optional system BP/RR"));
  Serial.println(F("  WAKE       = bangunkan sistem manual"));
  Serial.println(F("  RESET      = software reset ESP32 (bisa dipanggil kapan saja)"));
  Serial.println(F("  BPTEST     = uji mandiri model BP"));
  Serial.println(F("  BPINFO     = info model BP"));
  Serial.println(F("  HELP       = tampilkan bantuan"));
  Serial.println();
  Serial.println(F("Lakukan persiapan subjek, lalu kirim perintah trial."));
  Serial.println(F("================================================"));
  Serial.println();

  // Mulai di low-power mode: menunggu perintah trial
  lowPowerMode = true;
  detachSensorInterrupt();
  particleSensor.setPulseAmplitudeRed(0);
  particleSensor.setPulseAmplitudeIR(LOW_POWER_LED_BRIGHTNESS);
  writeRegister8(REG_INT_ENABLE_1, 0x00);
  writeRegister8(REG_FIFO_CONFIG, 0x18);
  resetFIFO();
  readRegister8(REG_INT_STATUS_1);
  particleSensor.clearFIFO();

  // Tampilkan OLED standby
  if (oledReady)
  {
    display.clearDisplay();
    display.setTextColor(SSD1306_WHITE);
    drawCentered("STANDBY", 2, 4);
    display.drawFastHLine(14, 24, 100, SSD1306_WHITE);
    drawCentered("Kirim Perintah", 1, 30);
    drawCentered("Trial via Serial", 1, 42);
    drawCentered("N / W / R", 1, 54);
    display.display();
  }
}

// ============================================================
// MAIN LOOP
// ============================================================
void loop()
{
  uint32_t now = millis();

  // Serial commands always responsive
  rm4ServiceSerial();

  if (lowPowerMode)
  {
    // Hanya cek jari jika trial berjalan (menunggu jari ditempel)
    if (rm4TrialRunning)
    {
      lowPowerService();
    }
    // Jika menunggu referensi, hanya update OLED
    else if (rm4WaitingForReference)
    {
      updateOLED(false);
    }
    // Idle: tidak perlu melakukan apa-apa selain handle serial
  }
  else
  {
    servicePendingISRs();
    consumeRAMBuffer();

    // Masuk mode low power HANYA jika jari terlepas selama > 3 detik
    if (!fingerPresent)
    {
      if (now - lastFingerSeenMs >= NO_FINGER_TIMEOUT_MS)
      {
        enterLowPowerMode();
        return;
      }
    }
    else
    {
      lastFingerSeenMs = now;
    }

    // Evaluasi algoritma E7.7 hanya jika buffer 30 detik telah penuh dan hasil BELUM dikunci
    if (!resultLocked && windowCount >= WINDOW_SAMPLES &&
        (now - lastAnalysisMs >= 1000UL))
    {
      lastAnalysisMs = now;
      analyzeCurrentWindow();
    }

    updateOLED(false);
  }

  // Serial monitor telemetry setiap 500 ms
  static uint32_t lastDiagMs = 0;
  static bool standbyPromptPrinted = false;
  static bool refPromptPrinted = false;

  if (now - lastDiagMs >= 500)
  {
    lastDiagMs = now;
    if (lowPowerMode)
    {
      if (rm4WaitingForReference)
      {
        standbyPromptPrinted = false;
        // Cetak hanya satu kali saat menunggu input referensi agar tidak membanjiri Serial Monitor
        if (!refPromptPrinted)
        {
          Serial.print(F("[RM4] Menunggu Referensi | Trial: "));
          Serial.print(rm4Meta.condition);
          Serial.print(F(" #")); Serial.println(rm4Meta.trialNumber);
          refPromptPrinted = true;
        }
      }
      else
      {
        refPromptPrinted = false;
        if (rm4TrialRunning)
        {
          standbyPromptPrinted = false;
          Serial.print(F("[RM4] Trial: ")); Serial.print(rm4Meta.condition);
          Serial.print(F(" #")); Serial.print(rm4Meta.trialNumber);
          Serial.print(F(" | Raw IR: ")); Serial.print(latestRawIR);
          Serial.println(F(" | Menunggu Jari..."));
        }
        else
        {
          // Cetak hanya satu kali saat standby agar tidak membanjiri Serial Monitor
          if (!standbyPromptPrinted)
          {
            Serial.println(F("[RM4] STANDBY | Menunggu Perintah Trial... (ketik HELP)"));
            standbyPromptPrinted = true;
          }
        }
      }
    }
    else
    {
      standbyPromptPrinted = false;
      refPromptPrinted = false;
      if (resultLocked)
      {
        Serial.print(F("[RM4] SELESAI | "));
        if (rm4TrialRunning)
        {
          Serial.print(rm4Meta.condition);
          Serial.print(F(" #")); Serial.print(rm4Meta.trialNumber);
          Serial.print(F(" | "));
        }
        Serial.print(F("HR: ")); Serial.print((int)round(lockedHR));
        Serial.print(F(" BPM | SpO2: ")); Serial.print(lockedSpO2, 1);
        Serial.print(F("%"));
        if (isfinite(lockedRR))
        {
          Serial.print(F(" | RR: ")); Serial.print(lockedRR, 1);
          Serial.print(F(" BrPM"));
        }
        if (isfinite(lockedSBP))
        {
          Serial.print(F(" | BP: ")); Serial.print((int)lround(lockedSBP));
          Serial.print('/'); Serial.print((int)lround(lockedDBP));
        }
        Serial.print(F(" | Beats: ")); Serial.print(lockedBeats);
        Serial.println(F(" | Cabut Jari..."));
      }
      else if (!fingerPresent)
      {
        uint32_t elapsed = now - lastFingerSeenMs;
        uint32_t remSec = (elapsed < NO_FINGER_TIMEOUT_MS) ? ((NO_FINGER_TIMEOUT_MS - elapsed) / 1000 + 1) : 0;
        Serial.print(F("[RM4] JARI LEPAS (Off: "));
        Serial.print(remSec);
        Serial.print(F("s) | Raw IR: "));
        Serial.println(latestRawIR);
      }
      else
      {
        Serial.print(F("[RM4] MENGUKUR | "));
        if (rm4TrialRunning)
        {
          Serial.print(rm4Meta.condition);
          Serial.print(F(" #")); Serial.print(rm4Meta.trialNumber);
          Serial.print(F(" | "));
        }
        Serial.print(F("Progress: "));
        Serial.print((float)windowCount / OUTPUT_RATE_HZ, 1);
        Serial.print(F("/30.0s ("));
        Serial.print(((uint32_t)windowCount * 100) / WINDOW_SAMPLES);
        Serial.print(F("%) | Raw IR: "));
        Serial.print(latestRawIR);
        Serial.print(F(" | ISRs: "));
        Serial.println(totalIsrEvents);
      }
    }
  }

  delay(1);
}
