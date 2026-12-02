// ============================================================
// BP-CAE: ESTIMASI SBP / DBP DARI PPG (ESP32-S3 + MAX30102) - 100 HZ NATIVE
// Replikasi Ali et al., "Convolutional Autoencoder for Real-Time PPG Based
// Blood Pressure Monitoring Using TinyML", ICM 2023.
// Disesuaikan untuk pipeline 100 Hz (desimasi x4 dari 400 Hz fisik).
//
// Alur:
//   jendela IR 30 s (BP_FS=100 Hz, 3000 sampel) -> dikali -1 (IR MAX30102 terbalik)
//   -> buang 2 s awal (200 sampel) -> kurangi rata-rata
//   -> Butterworth orde 2 LPF 6 Hz + HPF 0,5 Hz, dua arah (= scipy filtfilt @ 100 Hz)
//   -> min-max 0..1 -> deteksi puncak (adaptive threshold 60% rentang lokal 2 s = 200 sampel,
//      refrakter 0,33 s = 33 sampel) -> lembah di antara puncak
//   -> segmen lembah-puncak-lembah -> fitur HR, SV (Simpson), PW (1/2 amplitudo), PVI
//   -> matriks 8x4 (8 segmen berurutan) -> Z-score -> CAE (TFLite Micro)
//   -> SBP/DBP akhir = rata-rata 5 prediksi berturut-turut terakhir
// ============================================================
#pragma once

#include <Arduino.h>
#include <math.h>
#include <esp_heap_caps.h>
#include <TensorFlowLite_ESP32.h>
#include "tensorflow/lite/c/common.h"
#include "tensorflow/lite/micro/all_ops_resolver.h"
#include "tensorflow/lite/micro/micro_error_reporter.h"
#include "tensorflow/lite/micro/micro_interpreter.h"
#include "tensorflow/lite/schema/schema_generated.h"

#include "bp_cae_config.h"
#include "cae_bp_model.h"
#include "bp_selftest.h"

// 0 = model float32, 1 = model int8
#ifndef BP_USE_INT8_MODEL
#define BP_USE_INT8_MODEL 0
#endif

// 1 = sinyal IR dibalik (MAX30102: puncak sistolik = lembah IR)
#ifndef BP_INVERT_IR
#define BP_INVERT_IR 1
#endif

// 1 = cetak CSV fitur per segmen & prediksi saat trial selesai
#ifndef BP_DEBUG_CSV
#define BP_DEBUG_CSV 1
#endif

#define BP_N_WINDOW   (BP_FS * BP_WINDOW_SECONDS)                 // 3000 sampel @ 100 Hz
#define BP_N_USED     (BP_FS * (BP_WINDOW_SECONDS - BP_SKIP_SECONDS)) // 2800 sampel @ 100 Hz
#define BP_PADLEN     9                                           // scipy filtfilt: 3*max(len(a),len(b))
#define BP_MAX_PEAKS  256                                         // menampung puncak @ 100 Hz
#define BP_N_FEAT     4

struct BPResult
{
  bool valid;
  float sbp;            // mmHg, rata-rata BP_N_AVG prediksi terakhir
  float dbp;
  uint16_t nSegments;
  uint16_t nMatrices;
  uint32_t preprocessUs;
  uint32_t inferenceUs;
  bool polarityWarning;
};

// State Buffers
static float *bpRing = nullptr;          // jendela cadangan bila streaming ring dipakai
static uint16_t bpRingWrite = 0;
static uint16_t bpRingCount = 0;
static uint32_t bpN400 = 0;

static float *bpX = nullptr;             // sinyal yang diproses (BP_N_USED = 2800)
static float *bpExt = nullptr;           // buffer filtfilt (BP_N_USED + 2*pad)
static uint16_t bpPeaks[BP_MAX_PEAKS];
static uint16_t bpValleys[BP_MAX_PEAKS];
static float bpFeat[BP_MAX_PEAKS][BP_N_FEAT];
static float bpPred[BP_MAX_PEAKS][2];
static uint16_t bpNSeg = 0, bpNMat = 0;

static tflite::MicroErrorReporter bpMicroErrorReporter;
static tflite::AllOpsResolver bpResolver;
static tflite::MicroInterpreter *bpInterpreter = nullptr;
static TfLiteTensor *bpIn = nullptr;
static TfLiteTensor *bpOut = nullptr;
static uint8_t *bpArena = nullptr;
static size_t bpArenaSize = 0;
static bool bpReady = false;

#if BP_USE_INT8_MODEL
  #define BP_MODEL_DATA cae_bp_model_int8
  #define BP_MODEL_NAME "CAE int8"
#else
  #define BP_MODEL_DATA cae_bp_model_f32
  #define BP_MODEL_NAME "CAE float32"
#endif

static void *bpAlloc(size_t bytes)
{
  void *p = nullptr;
  if (psramFound()) p = heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (p == nullptr) p = heap_caps_malloc(bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  return p;
}

void bpReset()
{
  bpRingWrite = 0;
  bpRingCount = 0;
  bpN400 = 0;
}

// Desimasi integer 4x (400 Hz -> 100 Hz) langsung pada stream 400 Hz
void bpPush400(float ir)
{
  if (bpRing == nullptr) return;
  // Ambil setiap sampel ke-4 (fasa 3)
  if ((bpN400 % 4) == 3)
  {
    bpRing[bpRingWrite] = ir;
    bpRingWrite = (bpRingWrite + 1) % BP_N_WINDOW;
    if (bpRingCount < BP_N_WINDOW) bpRingCount++;
  }
  bpN400++;
}

// ------------------------------------------------------------ DSP (identik scipy)
static void bpLfilter(const float *b, const float *a, const float *zi,
                      float *y, int n, float x0)
{
  float z0 = zi[0] * x0, z1 = zi[1] * x0;
  for (int i = 0; i < n; i++)
  {
    float xi = y[i];
    float yi = b[0] * xi + z0;
    z0 = b[1] * xi - a[1] * yi + z1;
    z1 = b[2] * xi - a[2] * yi;
    y[i] = yi;
  }
}

static void bpFiltfilt(const float *b, const float *a, const float *zi,
                       float *x, int n)
{
  const int p = BP_PADLEN;
  float x0 = x[0], xN = x[n - 1];

  for (int i = 0; i < p; i++)     bpExt[i] = 2.0f * x0 - x[p - i];
  for (int i = 0; i < n; i++)     bpExt[p + i] = x[i];
  for (int i = 0; i < p; i++)     bpExt[p + n + i] = 2.0f * xN - x[n - 2 - i];

  int total = n + 2 * p;
  bpLfilter(b, a, zi, bpExt, total, bpExt[0]);

  for (int i = 0; i < total / 2; i++)
  {
    float t = bpExt[i];
    bpExt[i] = bpExt[total - 1 - i];
    bpExt[total - 1 - i] = t;
  }

  bpLfilter(b, a, zi, bpExt, total, bpExt[0]);

  for (int i = 0; i < total / 2; i++)
  {
    float t = bpExt[i];
    bpExt[i] = bpExt[total - 1 - i];
    bpExt[total - 1 - i] = t;
  }

  for (int i = 0; i < n; i++) x[i] = bpExt[p + i];
}

static float bpSimpson(const float *x, int i0, int i1)
{
  int n = i1 - i0 + 1;
  if (n < 2) return 0.0f;
  float sum = 0.0f;
  for (int i = i0; i + 2 <= i1; i += 2)
    sum += x[i] + 4.0f * x[i + 1] + x[i + 2];
  sum *= (1.0f / (3.0f * (float)BP_FS));
  if ((n % 2) == 0)
    sum += 0.5f * (x[i1 - 1] + x[i1]) / (float)BP_FS;
  return sum;
}

static float bpHalfWidth(const float *x, int v0, int p, int v1)
{
  float level = x[v0] + 0.5f * (x[p] - x[v0]);
  int i = -1, j = -1;
  for (int k = p; k >= v0; k--) if (x[k] < level) { i = k; break; }
  for (int k = p; k <= v1; k++) if (x[k] < level) { j = k; break; }
  if (i < 0 || j < 0) return NAN;
  float tl = i + (level - x[i]) / (x[i + 1] - x[i]);
  float tr = (j - 1) + (x[j - 1] - level) / (x[j - 1] - x[j]);
  return (tr - tl) / (float)BP_FS;
}

static uint16_t bpDetectPeaks(const float *x, int n)
{
  const int w = 2 * BP_FS;                // jendela rentang lokal 2 s (200 sampel @ 100 Hz)
  const float refr = BP_REFRACTORY_S * BP_FS; // 0.33 * 100 = 33 sampel
  uint16_t np = 0;
  for (int i = 1; i < n - 1; i++)
  {
    if (!(x[i] > x[i - 1] && x[i] >= x[i + 1])) continue;
    int lo_i = i - w / 2;      if (lo_i < 0) lo_i = 0;
    int hi_i = i + w - w / 2 - 1; if (hi_i > n - 1) hi_i = n - 1;
    float lo = x[lo_i], hi = x[lo_i];
    for (int k = lo_i + 1; k <= hi_i; k++) { if (x[k] < lo) lo = x[k]; if (x[k] > hi) hi = x[k]; }
    if (x[i] < lo + BP_THR_FRAC * (hi - lo)) continue;
    if (np > 0 && (float)(i - bpPeaks[np - 1]) < refr)
    {
      if (x[i] > x[bpPeaks[np - 1]]) bpPeaks[np - 1] = i;
    }
    else if (np < BP_MAX_PEAKS)
    {
      bpPeaks[np++] = i;
    }
  }
  return np;
}

// ------------------------------------------------------------ setup model
bool bpSetup()
{
  bpRing = (float *)bpAlloc(sizeof(float) * BP_N_WINDOW);
  bpX = (float *)bpAlloc(sizeof(float) * BP_N_USED);
  bpExt = (float *)bpAlloc(sizeof(float) * (BP_N_USED + 2 * BP_PADLEN));
  if (!bpRing || !bpX || !bpExt)
  {
    Serial.println(F("[BP] ERROR: alokasi buffer gagal."));
    return false;
  }

  const size_t sizes[] = {64 * 1024, 48 * 1024, 32 * 1024, 24 * 1024, 16 * 1024};
  for (size_t sz : sizes)
  {
    bpArena = (uint8_t *)bpAlloc(sz);
    if (bpArena) { bpArenaSize = sz; break; }
  }
  if (!bpArena) { Serial.println(F("[BP] ERROR: tensor arena gagal dialokasikan.")); return false; }

  const tflite::Model *model = tflite::GetModel(BP_MODEL_DATA);
  if (model == nullptr || model->version() != TFLITE_SCHEMA_VERSION)
  {
    Serial.println(F("[BP] ERROR: model TFLite tidak valid / versi schema berbeda."));
    return false;
  }
  bpInterpreter = new tflite::MicroInterpreter(model, bpResolver, bpArena, bpArenaSize, &bpMicroErrorReporter);
  if (bpInterpreter->AllocateTensors() != kTfLiteOk)
  {
    Serial.println(F("[BP] ERROR: AllocateTensors() gagal."));
    return false;
  }
  bpIn = bpInterpreter->input(0);
  bpOut = bpInterpreter->output(0);
  if (bpIn->dims->size != 4 || bpIn->dims->data[1] != BP_N_SEG || bpIn->dims->data[2] != BP_N_FEAT ||
      bpOut->dims->data[bpOut->dims->size - 1] != 2)
  {
    Serial.println(F("[BP] ERROR: bentuk input/output model tidak sesuai."));
    return false;
  }
  bpReset();
  bpReady = true;

  Serial.print(F("[BP] Model ")); Serial.print(F(BP_MODEL_NAME));
  Serial.print(F(" siap | Native PPG ")); Serial.print(BP_FS); Serial.print(F(" Hz | model "));
  Serial.print(sizeof(BP_MODEL_DATA) / 1024.0f, 1); Serial.print(F(" KB | arena "));
  Serial.print(bpArenaSize / 1024); Serial.println(F(" KB"));
  return true;
}

static bool bpRunModel(const float feat[][BP_N_FEAT], float out[2])
{
  for (int r = 0; r < BP_N_SEG; r++)
    for (int c = 0; c < BP_N_FEAT; c++)
    {
      float z = (feat[r][c] - BP_FEAT_MEAN[c]) / BP_FEAT_SCALE[c];
      int idx = r * BP_N_FEAT + c;
      if (bpIn->type == kTfLiteInt8)
      {
        int q = (int)lroundf(z / bpIn->params.scale) + bpIn->params.zero_point;
        bpIn->data.int8[idx] = (int8_t)(q < -128 ? -128 : (q > 127 ? 127 : q));
      }
      else bpIn->data.f[idx] = z;
    }
  if (bpInterpreter->Invoke() != kTfLiteOk) return false;
  for (int k = 0; k < 2; k++)
    out[k] = (bpOut->type == kTfLiteInt8)
             ? ((float)bpOut->data.int8[k] - bpOut->params.zero_point) * bpOut->params.scale
             : bpOut->data.f[k];
  return true;
}

// ------------------------------------------------------------ estimasi BP
BPResult bpEstimate(const float *window100Hz, const float *raw = nullptr)
{
  BPResult r = {false, NAN, NAN, 0, 0, 0, 0, false};
  bpNSeg = bpNMat = 0;
  if (!bpReady) return r;

  uint32_t t0 = micros();
  const int skip = BP_FS * BP_SKIP_SECONDS; // 200 sampel @ 100 Hz
  const int n = BP_N_USED;                  // 2800 sampel @ 100 Hz

  if (raw == nullptr)
  {
    if (window100Hz != nullptr)
    {
      raw = window100Hz;
    }
    else
    {
      if (bpRingCount < BP_N_USED)
      {
        Serial.printf("[BP] Buffer 100 Hz belum cukup (%u/%d sampel).\n", bpRingCount, BP_N_USED);
        return r;
      }
      Serial.printf("[BP] Mengambil %d sampel terbaru dari ring buffer (terkumpul %u/%d sampel)...\n",
                    n, bpRingCount, BP_N_WINDOW);
      // Ambil n (2800) sampel terbaru dari circular ring buffer (lewatkan settling/transien awal)
      int startIndex = (bpRingWrite - n + BP_N_WINDOW) % BP_N_WINDOW;
      for (int i = 0; i < n; i++)
        bpX[i] = bpRing[(startIndex + i) % BP_N_WINDOW];
    }
  }
  if (raw != nullptr)
    for (int i = 0; i < n; i++) bpX[i] = raw[skip + i];

  double mean = 0.0;
  for (int i = 0; i < n; i++)
  {
#if BP_INVERT_IR
    bpX[i] = -bpX[i];
#endif
    mean += bpX[i];
  }
  mean /= n;
  for (int i = 0; i < n; i++) bpX[i] -= (float)mean;

  // Filter Butterworth 2 arah @ 100 Hz
  bpFiltfilt(BP_LP_B, BP_LP_A, BP_LP_ZI, bpX, n);
  bpFiltfilt(BP_HP_B, BP_HP_A, BP_HP_ZI, bpX, n);

  // Min-max normalization
  float mn = bpX[0], mx = bpX[0];
  for (int i = 1; i < n; i++) { if (bpX[i] < mn) mn = bpX[i]; if (bpX[i] > mx) mx = bpX[i]; }
  if (!(mx > mn)) return r;
  for (int i = 0; i < n; i++) bpX[i] = (bpX[i] - mn) / (mx - mn);

  // Peak & valley detection
  uint16_t np = bpDetectPeaks(bpX, n);
  if (np < 3) return r;
  for (int k = 0; k + 1 < np; k++)
  {
    int p0 = bpPeaks[k], p1 = bpPeaks[k + 1], best = p0;
    for (int i = p0 + 1; i < p1; i++) if (bpX[i] < bpX[best]) best = i;
    bpValleys[k] = best;
  }
  uint16_t nv = np - 1;

  // Feature extraction per denyut
  uint16_t segCount = 0;
  for (int k = 1; k + 1 < nv; k++)
  {
    int v0 = bpValleys[k - 1], p = bpPeaks[k], v1 = bpValleys[k];
    if (!(v0 < p && p < v1)) continue;

    float ibiS = (float)(v1 - v0) / (float)BP_FS;
    if (ibiS <= 0.0f) continue;
    float hr = 60.0f / ibiS;

    float sv = bpSimpson(bpX, v0, v1);
    float pw = bpHalfWidth(bpX, v0, p, v1);
    if (!isfinite(pw)) continue;
    float pvi = (hr > 0.0f) ? (pw / (60.0f / hr)) : 0.0f;

    if (hr < 30.0f || hr > 220.0f) continue;

    bpFeat[segCount][0] = hr;
    bpFeat[segCount][1] = sv;
    bpFeat[segCount][2] = pw;
    bpFeat[segCount][3] = pvi;
    segCount++;
    if (segCount >= BP_MAX_PEAKS) break;
  }
  bpNSeg = segCount;
  r.nSegments = segCount;
  if (segCount < BP_N_SEG) return r;

  r.preprocessUs = micros() - t0;

  // Inferensi TinyML Model
  uint32_t tInf0 = micros();
  uint16_t nMat = segCount - BP_N_SEG + 1;
  bpNMat = nMat;
  r.nMatrices = nMat;

  for (uint16_t m = 0; m < nMat; m++)
  {
    float sub[BP_N_SEG][BP_N_FEAT];
    for (int rIdx = 0; rIdx < BP_N_SEG; rIdx++)
      for (int cIdx = 0; cIdx < BP_N_FEAT; cIdx++)
        sub[rIdx][cIdx] = bpFeat[m + rIdx][cIdx];
    bpRunModel(sub, bpPred[m]);
  }
  r.inferenceUs = micros() - tInf0;

  int navg = (nMat < BP_N_AVG) ? nMat : BP_N_AVG;
  float sumS = 0.0f, sumD = 0.0f;
  for (int i = nMat - navg; i < nMat; i++)
  {
    sumS += bpPred[i][0];
    sumD += bpPred[i][1];
  }
  r.sbp = sumS / (float)navg;
  r.dbp = sumD / (float)navg;
  r.valid = isfinite(r.sbp) && isfinite(r.dbp);

  return r;
}

void bpPrintResult(const BPResult &r)
{
  if (!r.valid)
  {
    Serial.println(F("[BP] Estimasi SBP/DBP gagal (segmen/kualitas denyut tidak mencukupi)."));
    return;
  }
  Serial.print(F("[BP-100Hz] SBP: ")); Serial.print(r.sbp, 1);
  Serial.print(F(" mmHg | DBP: ")); Serial.print(r.dbp, 1);
  Serial.print(F(" mmHg | Segmen: ")); Serial.print(r.nSegments);
  Serial.print(F(" | Preprocess: ")); Serial.print(r.preprocessUs / 1000.0f, 1); Serial.print(F(" ms"));
  Serial.print(F(" | Inferensi: ")); Serial.print(r.inferenceUs / 1000.0f, 1); Serial.println(F(" ms"));
}

// CSV fitur per segmen + prediksi per matriks (untuk analisis skripsi)
void bpEmitDebugCSV(const char *subject, const char *condition, uint8_t trial)
{
#if BP_DEBUG_CSV
  Serial.println(F("TRIAL_BP_CSV_BEGIN"));
  Serial.println(F("subject_id,condition,trial,segment,HR,SV,PW,PVI,matrix_end_segment,pred_sbp,pred_dbp"));
  for (int k = 0; k < bpNSeg; k++)
  {
    Serial.printf("%s,%s,%u,%d,%.4f,%.6f,%.6f,%.6f,", subject, condition, trial, k,
                  bpFeat[k][0], bpFeat[k][1], bpFeat[k][2], bpFeat[k][3]);
    int m = k - (BP_N_SEG - 1);           // matriks yang berakhir di segmen ini
    if (m >= 0 && m < bpNMat) Serial.printf("%d,%.2f,%.2f\n", k, bpPred[m][0], bpPred[m][1]);
    else Serial.println(F("NA,NA,NA"));
  }
  Serial.println(F("TRIAL_BP_CSV_END"));
#else
  (void)subject; (void)condition; (void)trial;
#endif
}

// Uji mandiri: sinyal MIMIC II 30 s (dikali -1) -> verifikasi pipeline TinyML
void bpSelfTest()
{
  Serial.println(F("\n================ BP SELF-TEST ================"));
  if (!bpReady) { Serial.println(F("Model BP belum siap.")); return; }
  BPResult r = bpEstimate(nullptr, BP_SELFTEST_SIGNAL);
  bpPrintResult(r);
#if BP_USE_INT8_MODEL
  const float expS = BP_SELFTEST_SBP_INT8, expD = BP_SELFTEST_DBP_INT8;
#else
  const float expS = BP_SELFTEST_SBP_F32, expD = BP_SELFTEST_DBP_F32;
#endif
  Serial.printf("Harapan (Python): segmen %d | SBP %.2f / DBP %.2f mmHg\n", BP_SELFTEST_N_SEGMENTS, expS, expD);
  Serial.printf("Fitur segmen 0  : alat [%.3f %.4f %.4f %.4f] | Python [%.3f %.4f %.4f %.4f]\n",
                bpFeat[0][0], bpFeat[0][1], bpFeat[0][2], bpFeat[0][3],
                BP_SELFTEST_FEAT0[0], BP_SELFTEST_FEAT0[1], BP_SELFTEST_FEAT0[2], BP_SELFTEST_FEAT0[3]);
  bool ok = r.valid && r.nSegments == BP_SELFTEST_N_SEGMENTS &&
            fabsf(r.sbp - expS) < 1.0f && fabsf(r.dbp - expD) < 1.0f;
  Serial.println(ok ? F("HASIL: LULUS (pipeline alat = Python)") : F("HASIL: GAGAL - laporkan output ini"));
  Serial.println(F("=============================================="));
}

void bpPrintInfo()
{
  Serial.println(F("================ BP-CAE INFO ================"));
  Serial.print(F("Model        : ")); Serial.println(F(BP_MODEL_NAME));
  Serial.print(F("Ukuran model : ")); Serial.print(sizeof(BP_MODEL_DATA)); Serial.println(F(" bytes"));
  Serial.print(F("Arena        : ")); Serial.print(bpArenaSize); Serial.print(F(" bytes, terpakai "));
  Serial.println(bpInterpreter ? bpInterpreter->arena_used_bytes() : 0);
  Serial.print(F("PPG          : ")); Serial.print(BP_FS); Serial.print(F(" Hz, jendela "));
  Serial.print(BP_WINDOW_SECONDS); Serial.print(F(" s (2 s awal dibuang), polaritas IR dibalik = "));
  Serial.println(BP_INVERT_IR);
  Serial.print(F("Free heap    : ")); Serial.print(ESP.getFreeHeap() / 1024.0f, 1); Serial.println(F(" KB"));
  if (psramFound()) { Serial.print(F("Free PSRAM   : ")); Serial.print(ESP.getFreePsram() / 1024.0f, 1); Serial.println(F(" KB")); }
  Serial.println(F("=============================================="));
}
