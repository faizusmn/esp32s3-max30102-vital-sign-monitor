# Dokumentasi Firmware Validasi Rumusan Masalah 1 (RM1)

**Berkas Firmware**: [RM1_hardware_timestamping_validation.ino](file:///c:/Users/LENOVO/Downloads/BISMILLAH%20SKRIPSI/sketches/RM1_hardware_timestamping_validation/RM1_hardware_timestamping_validation.ino)  
**Target Platform**: ESP32-S3 + MAX30102 (+ Opsional OLED SSD1306 128×64)  
**Tujuan**: Menghasilkan data uji kuantitatif terstruktur untuk menjawab **Rumusan Masalah 1 (RM1)** mengenai efektivitas *hardware timestamping* di dalam ISR dengan konfigurasi register FIFO MAX30102 terhadap eliminasi *jitter*, kestabilan interval sampling, kepatuhan standar alat medis, integritas data *lossless*, dan akurasi ekstraksi sinyal PPG mentah (*raw data*).

---

## 1. Spesifikasi Perangkat Keras & Konfigurasi Register MAX30102

| Parameter / Register | Nilai Konfigurasi | Deskripsi Teknis |
| :--- | :---: | :--- |
| **Pin $\text{I}^2\text{C}$** | `SDA = GPIO8`, `SCL = GPIO9` | Bus $\text{I}^2\text{C}$ *Fast Mode* **$400\text{ kHz}$** (`Wire.setClock(400000)` dijaga tetap $400\text{ kHz}$ setelah *refresh* OLED). |
| **Pin Interupsi (`INT`)** | `GPIO4` (`INPUT_PULLUP`) | Pemicu tepi turun (*active-low* `FALLING`) dari pin `INT` MAX30102. |
| **Alamat $\text{I}^2\text{C}$** | MAX30102: `0x57`, OLED: `0x3C` | `REG_PART_ID` (`0xFF`) diaudit harus bernilai `0x15`; OLED SSD1306 bersifat opsional. |
| **`REG_FIFO_CONFIG` (`0x08`)** | `0x08` | `SMP_AVE = 000` (tanpa perataan), `FIFO_ROLLOVER_EN = 0`, `FIFO_A_FULL = 8` $\rightarrow$ interupsi terpicu saat **24 sampel** *unread* dari kapasitas 32 slot (**margin keamanan 8 slot = $20\text{ ms}$**). |
| **`REG_SPO2_CONFIG` (`0x0A`)** | `0x2F` | Rentang ADC **$4096\text{ nA}$**, laju sampling fisik **$400\text{ Hz}$** ($T_s = 2.500\ \mu\text{s}$), lebar pulsa **$411\ \mu\text{s}$** (resolusi ADC **18-bit**, skala penuh `262143`). |
| **`REG_INT_ENABLE_1` (`0x02`)** | `0x80` (Mode 1/2) / `0x00` (Mode 3) | Mengaktifkan `A_FULL_EN` pada mode ISR; dimatikan total pada mode *baseline polling*. |
| **`REG_LED1_PA` / `REG_LED2_PA`** | `40` ($\sim 8\text{ mA}$) | Arus LED Red ($660\text{ nm}$) dan IR ($880\text{ nm}$) seimbang pada mode SpO2 (`REG_MODE_CONFIG = 0x03`). |

Firmware melakukan **audit *readback* register otomatis** (`configureAndAuditSensor`) sebelum pengukuran dimulai dan melaporkan status `PASS` / `WARNING` ke Serial Monitor.

---

## 2. Arsitektur Pengambilan Data & Pemisahan Waktu

```mermaid
flowchart LR
    A["MAX30102 400 Hz\nFIFO A_FULL = 24 Sampel"] -->|"Pin INT GPIO4 FALLING\n(Tiap ~60 ms)"| B["ISR IRAM_ATTR max30102ISR\nCatat T_ISR = esp_timer_get_time()"]
    B -->|"isrTimestampQueue[256]"| C["serviceOneEvent()\nCatat T_SW_start & T_SW_end"]
    C -->|"Baca 24 Sampel via I2C\n+ Rekonstruksi Timestamp"| D["ringBuffer[1024]\nPPGSample Statis"]
    D -->|"consumeRAMBuffer()"| E["Statistik Raw 400 Hz\n+ LPF 10 Hz & Desimasi 8x (50 Hz)"]
```

### Poin Kunci Implementasi
1. **Isolasi ISR di IRAM**: `void IRAM_ATTR max30102ISR()` hanya mengeksekusi pembacaan *hardware timer* `esp_timer_get_time()` (`T_ISR`) dan menyimpannya ke `isrTimestampQueue[256]`, tanpa transaksi $\text{I}^2\text{C}$ atau `Serial.print` di dalam konteks interupsi.
2. **Pembanding Internal *Hardware ISR* vs *Software Post-I2C***: Dalam event yang sama, `serviceOneEvent()` juga mencatat `T_SW_start` (saat *main loop* mulai melayani event) dan `T_SW_end` (tepat setelah 24 sampel selesai dibaca dan `REG_INT_STATUS_1` dibersihkan). Dari sini sistem mengukur langsung:
   * Latensi servis ISR ke *main loop* (`T_SW_start - T_ISR`)
   * Durasi pembacaan blok 24 sampel $\text{I}^2\text{C}$ (`T_SW_end - T_SW_start`)
   * Perbandingan langsung *jitter* interval `T_ISR` vs `T_SW_end` dalam satu pengujian yang sama.
3. **Alokasi Memori Statis (*Zero Heap*)**: Seluruh *buffer* (`isrTimestampQueue[256]`, `ringBuffer[1024]`, array event `MAX_EVENTS = 600`, `rawPreview[1000]`, dan `decimPreview[1500]`) dialokasikan secara statis untuk menghindari fragmentasi memori.

---

## 3. Tiga Mode Pengujian Interaktif

Saat ESP32-S3 *boot*, firmware menampilkan menu pada Serial Monitor (`115200` baud) dan menjalankan **Mode 1 secara otomatis** setelah hitung mundur 5 detik (`AUTOSTART_COUNTDOWN_MS = 5000UL`), kecuali pengguna memilih mode lain atau menekan `m`.

| Mode | Perintah | Durasi | Konfigurasi Pengujian | Tujuan Pembuktian RM1 |
| :--- | :---: | :---: | :--- | :--- |
| **Mode 1 (Default)** | `1` | $30\text{ dtk}$ | ISR + FIFO `A_FULL=24`, **Silent** (Serial & OLED diam selama akuisisi) | Mengukur performa dasar *jitter* deterministik sejati tanpa kontensi bus $\text{I}^2\text{C}$ maupun Serial. |
| **Mode 2 (Stress-Test)** | `2` | $30\text{ dtk}$ | ISR + FIFO `A_FULL=24` + **Refresh OLED 5 Hz** ($200\text{ ms}$) | Membuktikan kekebalan *hardware timestamping* (`T_ISR`) dan kecukupan margin 8 slot FIFO saat bus $\text{I}^2\text{C}$ dibebani layar OLED. |
| **Mode 3 (Baseline)** | `3` | $15\text{ dtk}$ | **Tanpa ISR** (`INT_ENABLE_1=0x00`), *Software Polling* + **OLED 5 Hz** | Menjadi pembanding (*baseline*) sistem konvensional guna menunjukkan lonjakan *jitter* milidetik dan/atau *overflow* tanpa mekanisme ISR + FIFO. |

### Daftar Perintah Serial (`115200` baud)
* `1` : Menjalankan **Mode 1** (ISR Silent 30 detik).
* `2` : Menjalankan **Mode 2** (Stress-Test ISR + OLED 5 Hz 30 detik).
* `3` : Menjalankan **Mode 3** (Baseline Software Polling + OLED 5 Hz 15 detik).
* `p` : Mencetak ulang laporan lengkap terakhir beserta **Tabel Markdown Bab 4** (serta tabel komparasi lintas mode jika $\ge 2$ mode sudah dijalankan dalam satu sesi *boot*).
* `w` : Mengekspor preview CSV gelombang **Raw 400 Hz** (maksimal $1.000$ sampel awal / $2,5\text{ detik}$) dan hasil **LPF 10 Hz + Desimasi 8× ke 50 Hz** (maksimal $1.500$ sampel / $30\text{ detik}$).
* `m` : Menampilkan menu dan membatalkan *auto-start* hitung mundur.
* `r` : Me-restart ESP32-S3 (`ESP.restart()`).

---

## 4. Metrik Evaluasi & Formulasi Matematis yang Dihitung

### A. Dekonstruksi *Static Clock Skew* vs *True Dynamic Jitter* (Two-Pass Exact)
Dari array rekaman `eventTsISR[0..recordedEvents-1]`:
1. **Interval Batch**: $\Delta T_k = T_{\text{ISR}}[k] - T_{\text{ISR}}[k-1]$
2. **Rerata Interval Aktual**: $\overline{\Delta T} = \frac{1}{N_{\text{int}}} \sum_{k=1}^{N_{\text{int}}} \Delta T_k$
3. **Periode & Frekuensi Sampling Aktual**:
   $$\hat{T}_s = \frac{\overline{\Delta T}}{24}, \qquad \hat{F}_s = \frac{10^6}{\hat{T}_s}$$
4. **Static Clock Skew (Variasi Wafer Osilator RC MAX30102)**:
   $$\text{Static Skew} = \overline{\Delta T} - 60.000\ \mu\text{s}, \qquad \text{Deviasi Osilator (\%)} = \frac{\hat{F}_s - 400}{400} \times 100\%$$
5. **True Dynamic Jitter** (berpusat pada $\overline{\Delta T}$ agar bebas bias osilator):
   $$j_{\text{dyn}, k} = \Delta T_k - \overline{\Delta T}$$
   * **Jitter Peak-to-Peak ($J_{pp}$)**: $\max(\Delta T_k) - \min(\Delta T_k)$ (ditampilkan per batch dan ekuivalen per sampel $J_{pp}/24$).
   * **Standar Deviasi Interval ($\sigma_t$)**: $\sqrt{\frac{1}{N_{\text{int}}-1} \sum j_{\text{dyn},k}^2}$.
   * **Koefisien Variasi ($CV_t$)**: $\frac{\sigma_t}{\overline{\Delta T}} \times 100\%$.
   * **Allan Deviation ($\sigma_{\text{Allan}}$ pada $\tau \approx 60\text{ ms}$)**:
     $$\sigma_{\text{Allan}} = \sqrt{\frac{1}{2(N_{\text{int}}-1)} \sum_{k=1}^{N_{\text{int}}-1} (\Delta T_{k+1} - \Delta T_k)^2}$$

### B. Audit Otomatis Standar Jitter Alat Medis
* **`STD_SAMPLING_1PCT_BATCH_US` ($< 600\ \mu\text{s}$ per batch atau $< 25\ \mu\text{s}$ per sampel)**: Konsistensi sampling dasar $< 1\%\ T_s$.
* **`STD_HRV_SIGMA_MAX_US` ($\sigma_t \le 1.000\ \mu\text{s}$)**: Batas resolusi waktu untuk analisis morfologi PPG & variabilitas denyut jantung (HRV/PRV).
* **`STD_INSTRUMENT_CV_MAX_PCT` ($CV_t < 0,1\%$):** Standar instrumen akuisisi waktu-nyata deterministik.
* **`STD_MAX30102_RC_TOL_PCT` ($|\Delta f / f_0| \le 2,0\%$):** Toleransi osilator relaksasi RC internal MAX30102.

### C. Rekonstruksi Timestamp & Integritas Sekuens
* Verifikasi **100% Lossless Accounting**: `Expected (ISR × 24) == Acquired == Stored == Consumed`, `missingSequenceSamples`, `duplicateSequenceSamples`, `outOfOrderSequenceSamples`, kemajuan `REG_FIFO_RD_PTR`, serta `maxFifoUnreadObserved`.
* Membandingkan galat batas *batch* (RMSE) antara:
  1. **Rekonstruksi Nominal**: menggunakan konstanta teoretis $T_s = 2.500\ \mu\text{s}$ ($t_{k,i} = T_{\text{ISR},k} - (23 - i) \cdot 2.500$).
  2. **Rekonstruksi Terkalibrasi *Drift***: menggunakan periode aktual $\hat{T}_s = \overline{\Delta T} / 24$.

### D. Akurasi Ekstraksi Raw PPG ($400\text{ Hz}$) & Desimasi $8\times$ ($50\text{ Hz}$)
* **Statistik Welford Kanal RED & IR ($400\text{ Hz}$)**: Min, Max, Mean DC, AC RMS (Std Dev), Peak-to-Peak, Rasio AC/DC (%), Utilisasi ADC 18-bit (`262143`), penghitung saturasi ($\ge 95\% / 97\% / 99\%$), sampel nol, *DC drift* ($2\text{ detik}$ awal vs $2\text{ detik}$ akhir), dan *Successive-Difference Noise RMS* ($\text{std}(\Delta x) / \sqrt{2}$).
* **Filter Anti-Aliasing & Desimasi $8\times$**: Menggunakan LPF *Butterworth* Orde-2 ($F_c = 10\text{ Hz}$ @ $400\text{ Hz}$) dengan *warmup* median 5 sampel awal, dilanjutkan desimasi ke $50\text{ Hz}$. Firmware mengukur residu *noise* frekuensi tinggi ($>10\text{ Hz}$) yang dipangkas setelah *settling* (`LPF_SETTLE_SAMPLES = 100`) serta atenuasi dalam satuan **dB** guna melengkapi *process gain* teoretis desimasi $8\times$ sebesar **$+9,03\text{ dB}$**.

---

## 5. Prosedur Pengambilan Data untuk Bab 4 Skripsi

1. Buka [RM1_hardware_timestamping_validation.ino](file:///c:/Users/LENOVO/Downloads/BISMILLAH%20SKRIPSI/sketches/RM1_hardware_timestamping_validation/RM1_hardware_timestamping_validation.ino) di **Arduino IDE**, pilih board **ESP32S3 Dev Module** (pastikan pustaka `SparkFun MAX3010x`, `Adafruit GFX`, dan `Adafruit SSD1306` terpasang), lalu klik **Upload**.
2. Buka **Serial Monitor** pada baud rate **`115200`** dan tempelkan jari secara stabil pada sensor MAX30102.
3. Biarkan **Mode 1** berjalan otomatis selama 30 detik hingga laporan tercetak penuh.
4. Tanpa me-restart ESP32-S3, kirim karakter **`2`** untuk menjalankan **Mode 2** (30 detik, Stress-Test OLED 5 Hz).
5. Setelah Mode 2 selesai, kirim karakter **`3`** untuk menjalankan **Mode 3** (15 detik, Baseline Software Polling + OLED 5 Hz).
6. Di akhir Mode 3, firmware akan mencetak laporan Mode 3 beserta **Tabel Komparasi Mode 1 vs Mode 2 vs Mode 3** dalam format Markdown siap salin ke naskah Bab 4 Skripsi.
7. (Opsional) Kirim **`w`** setelah Mode 1 atau Mode 2 untuk menyalin preview CSV gelombang mentah $400\text{ Hz}$ dan terdesimasi $50\text{ Hz}$ ke file `.csv` jika ingin diplot dengan Python/Matplotlib.
