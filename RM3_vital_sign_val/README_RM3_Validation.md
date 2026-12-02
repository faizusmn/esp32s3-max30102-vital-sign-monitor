# Dokumentasi Firmware Validasi Rumusan Masalah 3 (RM3)

**Berkas Firmware**: [`RM3_vital_sign_val.ino`](./RM3_vital_sign_val.ino)  
**Skrip Analisis**: [`analyze_rm3_bab6.py`](./analyze_rm3_bab6.py)  
**Berkas Header TinyML**: [`model_data.h`](./model_data.h), [`bp_cae.h`](./bp_cae.h), [`bp_cae_config.h`](./bp_cae_config.h), [`cae_bp_model.h`](./cae_bp_model.h), [`bp_selftest.h`](./bp_selftest.h)  
**Target Platform**: ESP32-S3 + GY-MAX30102 + OLED SSD1306 (128×64, I²C `0x3C`)  
**Tujuan**: Menghasilkan data primer pengujian validasi tanda vital pada **5 subjek manusia sehat (`S01`–`S05`)** terhadap instrumen acuan medis (*Pulse Oximeter* Omicron dan Tensimeter Digital Omron) guna menjawab **Rumusan Masalah 3 (RM3)** — mencakup akurasi ekstraksi langsung **Heart Rate (HR)** dan **$\text{SpO}_2$** serta validasi luaran integrasi model *TinyML* **Respiratory Rate (RR)** dan **Blood Pressure (SBP/DBP)** dari sinyal PPG sistem akuisisi.

---

## 1. Arsitektur Dual-Pipeline *Multi-Rate*

Struktur inti `RM3_vital_sign_val.ino` diadopsi langsung dari [`Prototype_Final.ino`](../Prototype_Final/Prototype_Final.ino) (akuisisi FIFO 400 Hz berbasis ISR + *hardware timestamping*, OLED fase *frozen*, deteksi jari *Schmitt trigger*, dan *low-power standby*) dengan penambahan instrumentasi pencatatan sesi pengujian subjek dan ekspor log CSV:

```mermaid
flowchart TD
    S["GY-MAX30102 (400 Hz, 18-bit, 411 µs)\nFIFO A_FULL = 24 -> Pin INT (GPIO4)"] --> ISR["ISR max30102ISR() (IRAM_ATTR)\nesp_timer_get_time() (1 µs)"]
    ISR --> RB["I²C Burst Read 24 Sampel\n-> ringBuffer[1024] (.bss)"]
    RB --> P50["Jalur 50 Hz (Desimasi 8×)\nLPF Butterworth 10 Hz -> 1.500 Sampel (30 dtk)"]
    RB --> P100["Jalur 100 Hz (Desimasi 4×)\nbpPush400() -> 3.000 Sampel (30 dtk)"]
    P50 --> HR["Ekstraksi Langsung HR & SpO2\n(Bandpass 0,7–3,0 Hz, Puncak Sistolik, Rasio R, MAD)"]
    P50 --> RR["TinyML 1D-CNN INT8 (TFLite Micro)\n65 Fitur DWT db2 Level-4 (1.000 Sampel) -> RR (BrPM)"]
    P100 --> BP["TinyML CAE (TFLite Micro)\nSkip 2 dtk (2.800 Sampel), Inversi IR, Zero-Phase 0,5–6 Hz,\nMatriks Fitur 8×4 (HR, SV, PW, PVI) -> SBP & DBP (mmHg)"]
    HR --> OUT["Kunci Hasil OLED SSD1306 (2 Halaman)\n+ Ekspor Log Evaluasi CSV Serial (115200 baud)"]
    RR --> OUT
    BP --> OUT
```

---

## 2. Protokol Pengujian Subjek Manusia (`S01`–`S05`)

Pengujian melibatkan **5 subjek manusia sehat** (rentang usia 20–22 tahun; 1 laki-laki dan 4 perempuan) melalui dua skema protokol simultan berdurasi *spot-check* **30 detik per percobaan** (dengan 2 detik awal dibuang sebagai *settling exclusion*):

| Protokol | Parameter yang Dievaluasi | Instrumen Acuan (*Ground Truth*) | Kondisi & Jumlah Percobaan | Total Sampel ($N$) |
| :--- | :--- | :--- | :--- | :---: |
| **Protokol A** | HR (BPM), $\text{SpO}_2$ (%), RR (BrPM) | *Pulse Oximeter* **Omicron** (jari telunjuk kiri, simultan dengan purwarupa pada jari telunjuk kanan) | 3 kondisi aktivitas per subjek: **Normal** (`N`), **After Walking** (`W`), **After Running** (`R`) | `15` percobaan (`5 × 3`) |
| **Protokol B** | Tekanan Darah Sistolik (**SBP**) & Diastolik (**DBP**, mmHg) | Tensimeter Digital **Omron** (manset lengan kiri, simultan dengan purwarupa pada jari telunjuk kanan) | 3 kali pengulangan per subjek pada kondisi **Normal** (duduk tenang) | `15` percobaan (`5 × 3`) |

---

## 3. Konfigurasi Kompilasi (Arduino IDE)

- **Board**: `ESP32S3 Dev Module` (`esp32` by Espressif Systems)
- **USB CDC On Boot**: `Enabled`
- **CPU Frequency**: `240 MHz (WiFi)`
- **Partition Scheme**: `Huge APP (3MB No OTA/1MB SPIFFS)` *(wajib karena memuat bobot dua model TFLite Micro: `model_data.h` & `cae_bp_model.h`)*
- **Pustaka Diperlukan**:
  - `SparkFun MAX3010x Pulse and Proximity Sensor Library` (`MAX30105.h`)
  - `Adafruit GFX Library` & `Adafruit SSD1306`
  - `TensorFlowLite_ESP32`
- **Opsi Makro Utama pada Firmware**:
  - `#define ENABLE_ML_RESPIRATORY_RATE 1` (mengaktifkan inferensi 1D-CNN INT8 RR)
  - `#define BP_USE_INT8_MODEL 0` (`float32` presisi penuh sesuai referensi pelatihan Python)
  - `#define BP_INVERT_IR 1` (inversi polaritas IR MAX30102 agar puncak sistolik menghadap ke atas)
  - `#define BP_DEBUG_CSV 1` (mencetak fitur segmen $8 \times 4$ dan prediksi per segmen ke Serial Monitor)

---

## 4. Metrik Evaluasi Statistik (`analyze_rm3_bab6.py`)

Seluruh pasangan data keluaran purwarupa dan instrumen acuan dievaluasi menggunakan [`analyze_rm3_bab6.py`](./analyze_rm3_bab6.py) berdasarkan metrik statistik medis berikut:
1. ***Mean Absolute Error* (MAE)**: Rata-rata galat mutlak dalam satuan asli (BPM, %, BrPM, mmHg).
2. ***Root Mean Squared Error* (RMSE) / $A_{\text{rms}}$**: Sensitivitas terhadap galat besar dan evaluasi terhadap tolok ukur acuan awal **ISO 80601-2-61** untuk $\text{SpO}_2$ ($A_{\text{rms}} \le 4,0\%$).
3. ***Mean Absolute Percentage Error* (MAPE) & Akurasi ($100\% - \text{MAPE}$)**: Perbandingan performa proporsional lintas parameter.
4. **Bias (*Mean Signed Error*), SD Galat, & 95% *Bland-Altman Limits of Agreement* (LoA = $\text{Bias} \pm 1,96 \times \text{SD}$)**.
5. **Koefisien Korelasi Pearson ($r$)**.

### Ringkasan Hasil Validasi Aktual (Bab 6.3 Skripsi)

| Parameter | Protokol ($N$) | MAE | RMSE / $A_{\text{rms}}$ | MAPE (%) | Akurasi (%) | Pearson $r$ |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **Heart Rate (HR)** | Protokol A (15) | 1,49 BPM | 1,81 BPM | 1,38% | **98,62%** | **0,997** |
| **$\text{SpO}_2$** | Protokol A (15) | 1,24% | **1,45%** | 1,26% | **98,74%** | 0,312 |
| **Respiratory Rate (RR)** | Protokol A (15) | 1,79 BrPM | 2,37 BrPM | 9,93% | **90,07%** | **0,836** |
| **Diastolic BP (DBP)** | Protokol B (15) | 9,45 mmHg | 10,82 mmHg | 13,22% | **86,78%** | −0,773 |
| **Systolic BP (SBP)** | Protokol B (15) | 29,03 mmHg | 32,40 mmHg | 29,89% | **70,11%** | −0,325 |

---

## 5. Prosedur Pengambilan Data (Bab 6.3 Skripsi)

1. Buka [`RM3_vital_sign_val.ino`](./RM3_vital_sign_val.ino) di **Arduino IDE**, atur *Partition Scheme* ke `Huge APP`, lalu klik **Upload** ke ESP32-S3.
2. Buka **Serial Monitor** (`115200` baud).
3. Pasang jari telunjuk kanan subjek pada purwarupa secara diam tanpa tekanan berlebih serta pasang instrumen acuan (*Pulse Oximeter* Omicron untuk Protokol A atau manset Tensimeter Digital Omron pada lengan kiri untuk Protokol B).
4. Tunggu akuisisi *spot-check* 30 detik (layar OLED dalam fase *frozen* `MEMBACA...`) diikuti fase inferensi `PROSES...` hingga hasil akhir terkunci pada layar OLED (2 halaman bergantian tiap 3 detik) dan tercetak pada Serial Monitor.
5. Catat nilai acuan instrumen medis secara simultan dan olah keseluruhan rekap data menggunakan [`analyze_rm3_bab6.py`](./analyze_rm3_bab6.py).
