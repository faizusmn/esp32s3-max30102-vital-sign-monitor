# Portable Non-Invasive Vital Sign Monitor (ESP32-S3 + GY-MAX30102)

Repositori kode sumber *low-level firmware* dan skrip analisis pengujian untuk skripsi:

> **Implementasi Akuisisi Sinyal PPG Berbasis Sensor Optik GY-MAX30102 pada Mikrokontroler ESP32-S3 untuk Sistem Portabel Pemantauan Tanda Vital**
>
> **Penulis**: Ibadurahman Faiz Usman (NIM `235150301111032`)  
> **Program Studi**: Teknik Komputer, Fakultas Ilmu Komputer (FILKOM), Universitas Brawijaya

---

## Ringkasan Arsitektur Sistem

Sistem ini mengimplementasikan rantai akuisisi sinyal *Photoplethysmogram* (PPG) deterministik berkecepatan fisik **400 Hz** (ADC 18-bit, *pulse width* 411 µs) dari sensor optik **GY-MAX30102** ke mikrokontroler **ESP32-S3** dengan fitur utama:

- **Deterministic FIFO + Hardware Timestamping**: Interupsi eksternal aktif-rendah (`GPIO4`, `FIFO_A_FULL = 24` dari 32 slot, *safety margin* 8 slot / 20 ms) memicu `max30102ISR()` (`IRAM_ATTR`) untuk langsung mencatat `esp_timer_get_time()` beresolusi **1 µs** ke antrean statis `isrTimestampQueue[128]` sebelum transaksi *I²C Burst Read* dijalankan di *consumer loop*.
- **Zero Dynamic Heap Allocation (`.bss` Static SRAM)**: Seluruh struktur data akuisisi, *ring buffer* (`ringBuffer[1024]`), jendela *multi-rate*, dan *tensor arena* dialokasikan secara statis pada segmen `.bss` (`139,23 KB` total, `ΔHeap = 0 B`).
- **In-Flight Multi-Rate DSP Pipeline**:
  - **Jalur 50 Hz (Desimasi 8×)**: LPF *Butterworth* orde-2 ($F_c = 10\text{ Hz}$) → 1.500 sampel (30 detik) untuk ekstraksi langsung **Heart Rate (HR)** & **$\text{SpO}_2$** (deteksi puncak sistolik + skrining konsistensi AC + penolakan *outlier* MAD) serta integrasi model *TinyML* **1D-CNN INT8** (65 fitur DWT `db2` Level-4) untuk **Respiratory Rate (RR)**.
  - **Jalur 100 Hz (Desimasi 4×)**: 3.000 sampel (30 detik) → *settling exclusion* 2 detik (2.800 sampel) → inversi IR + filter *zero-phase* 0,5–6 Hz + normalisasi *min-max* + matriks fitur $8 \times 4$ untuk integrasi model *TinyML* **Convolutional Autoencoder (CAE)** untuk estimasi **SBP & DBP**.
- **Adaptive FSM Low-Power Standby & OLED Frozen**: Deteksi jari *Schmitt trigger* histeresis (`ON ≥ 72.000`, `OFF < 50.000`), reset progres instan saat jari terlepas, layar OLED fase *frozen* (`MEMBACA...`) selama 30 detik agar bus I²C bebas kontensi, serta transisi otomatis ke *Low-Power Standby Mode* (`OLED OFF`, `LED Red = 0`, `LED IR = 4 / −90%`, `INT OFF`, *polling* 150 ms, dan *clean silicon FIFO reset* saat bangun pada `IR ≥ 4.640`).

---

## Pemetaan Pin Perangkat Keras

| Modul Perangkat Keras | Pin Modul | Pin ESP32-S3 | Keterangan |
| :--- | :---: | :---: | :--- |
| **GY-MAX30102** (`0x57`) | `VIN` / `GND` | `3V3` / `GND` | Catu daya 3,3 V |
| **GY-MAX30102** (`0x57`) | `SDA` / `SCL` | `GPIO8` / `GPIO9` | Bus I²C *Fast Mode* 400 kHz |
| **GY-MAX30102** (`0x57`) | `INT` | `GPIO4` | Interupsi *active-low* + resistor *pull-up* eksternal 10 kΩ ke `3V3` |
| **OLED SSD1306 0,96"** (`0x3C`) | `VCC` / `GND` | `3V3` / `GND` | Catu daya 3,3 V |
| **OLED SSD1306 0,96"** (`0x3C`) | `SDA` / `SCL` | `GPIO8` / `GPIO9` | Berbagi bus I²C 400 kHz dengan GY-MAX30102 |
| **Baterai Li-Po 3,7 V 1.200 mAh + TP4056** | `OUT+` / `OUT−` | Rel daya / `GND` | Catu daya mandiri portabel (pengisian USB-C 5 V) |

---

## Struktur Repositori

```text
esp32s3-max30102-vital-sign-monitor/
├── README.md
├── .gitignore
├── Prototype_Final/
│   ├── Prototype_Final.ino                    # Firmware utama prototipe spot-check 30 detik (OLED + TinyML + Low-Power)
│   ├── model_data.h                           # Model TFLite Micro 1D-CNN INT8 estimasi Respiratory Rate (RR)
│   ├── bp_cae.h                               # Pipeline pra-pemrosesan 100 Hz, ekstraksi fitur 8×4, & inferensi CAE BP
│   ├── bp_cae_config.h                        # Konfigurasi parameter filter, normalisasi, & Z-score model CAE BP
│   ├── cae_bp_model.h                         # Bobot model TFLite Micro Convolutional Autoencoder (SBP/DBP)
│   └── bp_selftest.h                          # Rutin verifikasi mandiri pipeline CAE BP
├── RM1_hardware_timestamping_validation/
│   ├── RM1_hardware_timestamping_validation.ino # Firmware uji RM1 (4 mode: ISR Silent, ISR+OLED, FreeRTOS, Polling)
│   ├── analyze_rm1.py                         # Skrip Python analisis jitter, clock skew, & kalibrasi timestamp
│   └── README_RM1_Validation.md               # Panduan protokol eksperimen RM1
├── RM2_low_power_memory_validation/
│   ├── RM2_low_power_memory_validation.ino    # Firmware uji RM2 (4 mode: SRAM Audit, Low-Power, FSM, Consumer Stall)
│   ├── analyze_rm2.py                         # Skrip Python analisis SRAM, efisiensi daya, FSM, & ring buffer
│   └── README_RM2_Validation.md               # Panduan protokol eksperimen RM2
└── RM3_vital_sign_val/
    ├── RM3_vital_sign_val.ino                 # Firmware uji RM3 validasi 5 subjek (Protokol A & B + ekspor CSV)
    ├── README_RM3_Validation.md               # Panduan protokol eksperimen & evaluasi RM3
    ├── model_data.h                           # Model TFLite Micro 1D-CNN INT8 (RR)
    ├── bp_cae.h                               # Pipeline BP 100 Hz (desimasi 4×)
    ├── bp_cae_config.h                        # Konfigurasi CAE BP
    ├── cae_bp_model.h                         # Bobot model CAE BP
    ├── bp_selftest.h                          # Self-test CAE BP
    └── analyze_rm3_bab6.py                    # Skrip Python evaluasi MAE, RMSE/Arms, MAPE, Bland-Altman, & Pearson r
```

---

## Deskripsi Empat Firmware Utama

### 1. `Prototype_Final` — Firmware Operasional Prototipe Mandiri
- **Berkas utama**: [`Prototype_Final/Prototype_Final.ino`](Prototype_Final/Prototype_Final.ino)
- **Fungsi**: Firmware produksi *spot-check* 30 detik yang tertanam pada prototipe fisik. Mengintegrasikan akuisisi FIFO 400 Hz berbasis ISR + *hardware timestamping*, *DSP multi-rate* (50 Hz & 100 Hz), ekstraksi langsung HR & $\text{SpO}_2$, inferensi *on-device* *TensorFlow Lite Micro* untuk RR (1D-CNN INT8) dan BP (CAE), antarmuka 5 fase layar OLED SSD1306 dengan mode *frozen* (`MEMBACA...`) selama akuisisi, pembatasan log Serial maksimal 3 baris pada kondisi tunak, reset progres instan saat jari terlepas, serta *Low-Power Standby Mode* otomatis pasca-3 detik tanpa jari.
- **Perintah Serial (`115200 baud`)**: `'w'`/`'r'` untuk bangun/reset sesi, `'b'` untuk *restart* ESP32-S3.

### 2. `RM1_hardware_timestamping_validation` — Firmware Pengujian RM1 (Pewaktuan, *Jitter*, & Kualitas Sinyal Mentah)
- **Berkas utama**: [`RM1_hardware_timestamping_validation/RM1_hardware_timestamping_validation.ino`](RM1_hardware_timestamping_validation/RM1_hardware_timestamping_validation.ino)
- **Fungsi**: Menguji efektivitas *hardware timestamping* dalam ISR dan konfigurasi *buffer* FIFO MAX30102 (`A_FULL = 24`) melalui **4 mode komparatif berdurasi seragam 30 detik**:
  1. **Mode 1 (`ISR + FIFO Silent`)**: Akuisisi deterministik tanpa beban layar OLED.
  2. **Mode 2 (`ISR + FIFO + OLED 5 Hz`)**: *Stress-test* kontensi bus I²C dengan pembaruan penuh OLED 1.024 *byte* tiap 200 ms.
  3. **Mode 3 (`FreeRTOS Periodic Task 60 ms + OLED 5 Hz`)**: Pembanding penjadwalan *task* RTOS periodik.
  4. **Mode 4 (`Conventional Software Polling + OLED 5 Hz`)**: Pembanding *polling* perangkat lunak konvensional tanpa ISR.
- **Perintah Serial (`115200 baud`)**: `'1'`–`'4'` pilih mode, `'p'` cetak laporan ringkas, `'w'` ekspor CSV sampel 400 Hz & 50 Hz, `'m'` menu, `'r'` restart.

### 3. `RM2_low_power_memory_validation` — Firmware Pengujian RM2 (*Low-Power Mode*, Audit SRAM, & *Zero Data Loss*)
- **Berkas utama**: [`RM2_low_power_memory_validation/RM2_low_power_memory_validation.ino`](RM2_low_power_memory_validation/RM2_low_power_memory_validation.ino)
- **Fungsi**: Mengevaluasi efisiensi memori SRAM, konsumsi daya, keandalan siklus FSM, dan elastisitas *ring buffer* melalui **4 mode terinstrumentasi**:
  1. **Mode 1 (`35 detik`)**: Audit jejak memori statis `.bss`, stabilitas *heap* (`FreeHeap`, `MinFreeHeap`, `ΔHeap = 0 B`), desimasi *in-flight* 8×/4×, dan *lossless accounting*.
  2. **Mode 2 (`20 detik`: 10 dtk Aktif + 10 dtk Siaga)**: *Benchmark* reduksi frekuensi ISR (`ISR/s`), trafik bus I²C (`tx/s`, `B/s`), *CPU active duty cycle*, audit register sensor, serta pendampingan ukur arus multimeter seri pada baterai Li-Po.
  3. **Mode 3 (`Siklus FSM`)**: Validasi transisi fisik *Active → Low-Power Standby → Wake-Up* dan pembuktian *zero stale-FIFO leak*.
  4. **Mode 4 (`15 detik`)**: *Stress-test* elastisitas `ringBuffer[1024]` terhadap injeksi *consumer stall* 100 ms, 250 ms, 500 ms, dan 1.000 ms.
- **Perintah Serial (`115200 baud`)**: `'1'`–`'4'` pilih mode, `'a'` audit SRAM, `'p'` cetak laporan, `'w'` ekspor CSV telemetri, `'i <aktif> <standby>'` input ukur arus multimeter, `'m'` menu, `'r'` restart.

### 4. `RM3_vital_sign_val` — Firmware Pengujian RM3 (Validasi 5 Subjek Manusia)
- **Berkas utama**: [`RM3_vital_sign_val/RM3_vital_sign_val.ino`](RM3_vital_sign_val/RM3_vital_sign_val.ino) ([Panduan RM3](RM3_vital_sign_val/README_RM3_Validation.md))
- **Fungsi**: Mengadopsi arsitektur penuh `Prototype_Final.ino` dengan tambahan instrumentasi pencatatan sesi pengujian subjek manusia (`S01`–`S05`) untuk **Protokol A** (HR, $\text{SpO}_2$, dan RR pada kondisi *Normal*, *After Walking*, dan *After Running*) serta **Protokol B** (tekanan darah SBP & DBP pada 3 pengulangan kondisi *Normal*). Firmware mengekspor log evaluasi, fitur segmen BP, serta sinyal 50 Hz/100 Hz dalam format CSV untuk dianalisis menggunakan [`analyze_rm3_bab6.py`](RM3_vital_sign_val/analyze_rm3_bab6.py).

---

## Prasyarat & Cara Kompilasi (Arduino IDE)

1. **Board Package**: `esp32` by Espressif Systems (pilih board **ESP32S3 Dev Module**).
2. **Konfigurasi Board Arduino IDE**:
   - `USB CDC On Boot`: **Enabled**
   - `CPU Frequency`: **240 MHz (WiFi)**
   - `Partition Scheme`: **Huge APP (3MB No OTA/1MB SPIFFS)** *(disarankan untuk `Prototype_Final` & `RM3` yang memuat dua model TFLite Micro)*
3. **Pustaka Arduino yang Diperlukan**:
   - `SparkFun MAX3010x Pulse and Proximity Sensor Library` (`MAX30105.h`)
   - `Adafruit GFX Library` (`Adafruit_GFX.h`)
   - `Adafruit SSD1306` (`Adafruit_SSD1306.h`)
   - `TensorFlowLite_ESP32` *(khusus `Prototype_Final` dan `RM3_vital_sign_val`)*
4. **Dependensi Skrip Analisis Python** (`analyze_rm1.py`, `analyze_rm2.py`, `analyze_rm3_bab6.py`):
   - Python 3.9+, `numpy`, `pandas`, `scipy`, `matplotlib`.

---

## Ringkasan Hasil Pengujian Terverifikasi

| Kelompok Uji | Metrik Kunci | Hasil Aktual |
| :--- | :--- | :--- |
| **RM1 — Pewaktuan & *Jitter*** | Laju *sampling* aktual / *Sample Loss* / *FIFO Overflow* | `399,713 Hz` / `0,00%` / `0` |
| **RM1 — Stabilitas ISR** | *Dynamic Jitter* $\sigma_t$ / $CV_t$ (Mode 1 vs Mode 4 Polling) | `22,00 µs` (`0,037%`) vs `14.129,5 µs` (`23,55%`) |
| **RM2 — Memori SRAM** | Total `.bss` (Akuisisi+DSP / Total Sistem+TinyML) / `ΔHeap` | `47,30 KB` / `139,23 KB` (`27,2%` SRAM) / `0 B` |
| **RM2 — *Low-Power Mode*** | Reduksi ISR / Trafik I²C / Arus Baterai ($I_{\text{bat}}$) | `−100%` / `−95,1%` / `52,60 mA → 44,00 mA` (`−16,35%`, ~`27,3 jam`) |
| **RM2 — Elastisitas Buffer** | *Consumer Stall* 1.000 ms pada `ringBuffer[1024]` | Okupansi puncak `41,4%` (`424/1024`), `0` *data loss*, pulih `16,8 ms` |
| **RM3 — Validasi Subjek ($N=15$)** | **HR** / **$\text{SpO}_2$** / **RR** (Protokol A) | HR `98,62%` ($r=0,997$) / $\text{SpO}_2$ `98,74%` ($A_{\text{rms}}=1,45\%$) / RR `90,07%` ($r=0,836$) |
| **RM3 — Validasi Subjek ($N=15$)** | **DBP** / **SBP** (Protokol B — integrasi CAE 100 Hz) | DBP `86,78%` (MAE `9,45 mmHg`) / SBP `70,11%` (MAE `29,03 mmHg`, bias *domain shift* `+28,07 mmHg`) |

---

## Lisensi & Atribusi

Kode sumber *firmware* akuisisi, DSP *multi-rate*, manajemen FSM *low-power*, dan integrasi sistem dikembangkan untuk keperluan akademik Skripsi Teknik Komputer FILKOM Universitas Brawijaya. Berkas bobot model *TinyML* (`model_data.h` untuk RR dan `cae_bp_model.h` untuk BP) merupakan hasil pengembangan rekan kelompok penelitian yang diintegrasikan pada tingkat *edge firmware* ESP32-S3.
