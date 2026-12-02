# Dokumentasi Firmware Validasi Rumusan Masalah 1 (RM1)

**Berkas Firmware**: [`RM1_hardware_timestamping_validation.ino`](./RM1_hardware_timestamping_validation.ino)  
**Skrip Analisis**: [`analyze_rm1.py`](./analyze_rm1.py)  
**Target Platform**: ESP32-S3 + GY-MAX30102 (+ OLED SSD1306 128×64, I²C `0x3C`)  
**Tujuan**: Menghasilkan data uji kuantitatif terstruktur (*hardware-in-the-loop*) untuk menjawab **Rumusan Masalah 1 (RM1)** mengenai efektivitas *hardware timestamping* di dalam ISR dengan konfigurasi register FIFO MAX30102 terhadap eliminasi *jitter*, kestabilan interval *sampling*, kepatuhan standar alat medis, integritas data *lossless*, dan akurasi ekstraksi sinyal PPG mentah (*raw data*).

---

## 1. Spesifikasi Perangkat Keras & Konfigurasi Register MAX30102

| Parameter / Register | Nilai Konfigurasi | Deskripsi Teknis |
| :--- | :---: | :--- |
| **Pin I²C** | `SDA = GPIO8`, `SCL = GPIO9` | Bus I²C *Fast Mode* **400 kHz** (`Wire.setClock(400000)` dijaga tetap 400 kHz setelah *refresh* OLED). |
| **Pin Interupsi (`INT`)** | `GPIO4` (`INPUT_PULLUP`) | Pemicu tepi turun (*active-low* `FALLING`) dari pin `INT` GY-MAX30102 + resistor *pull-up* eksternal 10 kΩ ke `3V3`. |
| **Alamat I²C** | MAX30102: `0x57`, OLED: `0x3C` | `REG_PART_ID` (`0xFF`) diaudit harus bernilai `0x15`; OLED SSD1306 digunakan sebagai beban bus I²C 5 Hz pada Mode 2, 3, dan 4. |
| **`REG_FIFO_CONFIG` (`0x08`)** | `0x08` | `SMP_AVE = 000` (tanpa perataan), `FIFO_ROLLOVER_EN = 0`, `FIFO_A_FULL = 8` → interupsi terpicu saat **24 sampel** *unread* dari kapasitas 32 slot (**margin keamanan 8 slot = 20 ms**). |
| **`REG_SPO2_CONFIG` (`0x0A`)** | `0x2F` | Rentang ADC **4096 nA**, laju *sampling* fisik **400 Hz** ($T_s = 2.500\ \mu\text{s}$), lebar pulsa **411 μs** (resolusi ADC **18-bit**, skala penuh `262143`). |
| **`REG_INT_ENABLE_1` (`0x02`)** | `0x80` (Mode 1–2) / `0x00` (Mode 3–4) | Mengaktifkan `A_FULL_EN` pada mode ISR; dimatikan pada pembanding FreeRTOS *task* periodik (Mode 3) dan *software polling* (Mode 4). |
| **`REG_LED1_PA` / `REG_LED2_PA`** | `40` (~8 mA) | Arus LED Red (660 nm) dan IR (880 nm) seimbang pada mode SpO₂ (`REG_MODE_CONFIG = 0x03`). |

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
1. **Isolasi ISR di IRAM**: `void IRAM_ATTR max30102ISR()` hanya mengeksekusi pembacaan *hardware timer* `esp_timer_get_time()` (`T_ISR`) dan menyimpannya ke `isrTimestampQueue[256]`, tanpa transaksi I²C atau `Serial.print` di dalam konteks interupsi.
2. **Pembanding Internal *Hardware ISR* vs *Software Post-I²C***: Dalam *event* yang sama, `serviceOneEvent()` juga mencatat `T_SW_start` (saat *main loop* mulai melayani *event*) dan `T_SW_end` (tepat setelah 24 sampel selesai dibaca dan `REG_INT_STATUS_1` dibersihkan). Dari sini sistem mengukur langsung:
   - Latensi servis ISR ke *main loop* (`T_SW_start - T_ISR`)
   - Durasi pembacaan blok 24 sampel I²C (`T_SW_end - T_SW_start`)
   - Perbandingan langsung *jitter* interval `T_ISR` vs `T_SW_end` dalam satu pengujian yang sama.
3. **Alokasi Memori Statis (*Zero Heap*)**: Seluruh *buffer* (`isrTimestampQueue[256]`, `ringBuffer[1024]`, array *event* `MAX_EVENTS = 600`, `rawPreview[1000]`, dan `decimPreview[1500]`) dialokasikan secara statis pada segmen `.bss` untuk menghindari fragmentasi memori.

---

## 3. Empat Mode Pengujian Interaktif

Saat ESP32-S3 *boot*, firmware menampilkan menu pada Serial Monitor (`115200` baud) dan menjalankan **Mode 1 secara otomatis** setelah hitung mundur 5 detik (`AUTOSTART_COUNTDOWN_MS = 5000UL`), kecuali pengguna memilih mode lain atau menekan `m`. Seluruh keempat mode berjalan dengan **durasi seragam 30 detik**.

| Mode | Perintah | Durasi | Konfigurasi Pengujian | Tujuan Pembuktian RM1 |
| :--- | :---: | :---: | :--- | :--- |
| **Mode 1 (Default)** | `1` | 30 dtk | ISR + FIFO `A_FULL=24`, **Silent** (Serial & OLED diam selama akuisisi) | Mengukur performa dasar *jitter* deterministik sejati tanpa kontensi bus I²C maupun Serial. |
| **Mode 2 (Stress-Test)** | `2` | 30 dtk | ISR + FIFO `A_FULL=24` + **Refresh OLED 5 Hz** (200 ms) | Membuktikan kekebalan *hardware timestamping* (`T_ISR`) dan kecukupan margin 8 slot FIFO saat bus I²C dibebani transfer penuh OLED 1.024 *byte*. |
| **Mode 3 (Baseline RTOS)** | `3` | 30 dtk | **Task FreeRTOS Periodik (60 ms)** (`vTaskDelayUntil`) + **OLED 5 Hz** | Menjadi pembanding mekanisme penjadwalan RTOS guna mengevaluasi pengaruh *scheduling jitter* dan resolusi *tick* RTOS terhadap kestabilan pembacaan FIFO. |
| **Mode 4 (Baseline Polling)** | `4` | 30 dtk | **Tanpa ISR** (`INT_ENABLE_1=0x00`), ***Software Polling* + OLED 5 Hz** | Menjadi pembanding (*baseline*) sistem konvensional guna menunjukkan lonjakan *jitter* skala milidetik dan/atau *overflow* tanpa mekanisme ISR + FIFO. |

### Daftar Perintah Serial (`115200` baud)
- `1` : Menjalankan **Mode 1** (*ISR + FIFO Silent*, 30 detik).
- `2` : Menjalankan **Mode 2** (*Stress-Test ISR + FIFO + OLED 5 Hz*, 30 detik).
- `3` : Menjalankan **Mode 3** (*Baseline FreeRTOS Periodic Task 60 ms + OLED 5 Hz*, 30 detik).
- `4` : Menjalankan **Mode 4** (*Baseline Conventional Software Polling + OLED 5 Hz*, 30 detik).
- `p` : Mencetak ulang laporan lengkap terakhir beserta tabel komparasi lintas mode (Mode 1 vs Mode 2 vs Mode 3 vs Mode 4).
- `w` : Mengekspor preview CSV gelombang **Raw 400 Hz** (maksimal 1.000 sampel awal / 2,5 detik) dan hasil **LPF 10 Hz + Desimasi 8× ke 50 Hz** (maksimal 1.500 sampel / 30 detik).
- `m` : Menampilkan menu dan membatalkan *auto-start* hitung mundur.
- `r` : Me-restart ESP32-S3 (`ESP.restart()`).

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
   - **Jitter Peak-to-Peak ($J_{pp}$)**: $\max(\Delta T_k) - \min(\Delta T_k)$ (per *batch* dan ekuivalen per sampel $J_{pp}/24$).
   - **Standar Deviasi Interval ($\sigma_t$)**: $\sqrt{\frac{1}{N_{\text{int}}-1} \sum j_{\text{dyn},k}^2}$.
   - **Koefisien Variasi ($CV_t$)**: $\frac{\sigma_t}{\overline{\Delta T}} \times 100\%$.
   - **Allan Deviation ($\sigma_{\text{Allan}}$ pada $\tau \approx 60\text{ ms}$)**:
     $$\sigma_{\text{Allan}} = \sqrt{\frac{1}{2(N_{\text{int}}-1)} \sum_{k=1}^{N_{\text{int}}-1} (\Delta T_{k+1} - \Delta T_k)^2}$$

### B. Audit Otomatis Standar Jitter Alat Medis
- **`STD_SAMPLING_1PCT_BATCH_US` (< 600 μs per *batch* atau < 25 μs per sampel)**: Konsistensi *sampling* dasar $< 1\%\ T_s$.
- **`STD_HRV_SIGMA_MAX_US` ($\sigma_t \le 1.000\ \mu\text{s}$)**: Batas resolusi waktu untuk analisis morfologi PPG & variabilitas denyut jantung (HRV/PRV).
- **`STD_INSTRUMENT_CV_MAX_PCT` ($CV_t < 0,1\%$):** Standar instrumen akuisisi waktu-nyata deterministik.
- **`STD_MAX30102_RC_TOL_PCT` ($|\Delta f / f_0| \le 2,0\%$):** Toleransi osilator relaksasi RC internal MAX30102.

### C. Rekonstruksi Timestamp & Integritas Sekuens
- Verifikasi **100% Lossless Accounting**: `Expected (ISR × 24) == Acquired == Stored == Consumed`, `missingSequenceSamples`, `duplicateSequenceSamples`, `outOfOrderSequenceSamples`, kemajuan `REG_FIFO_RD_PTR`, serta `maxFifoUnreadObserved`.
- Membandingkan galat batas *batch* (RMSE) antara **Rekonstruksi Nominal** ($T_s = 2.500\ \mu\text{s}$) dan **Rekonstruksi Terkalibrasi *Drift*** ($\hat{T}_s = \overline{\Delta T} / 24$).

### D. Akurasi Ekstraksi Raw PPG (400 Hz) & Desimasi 8× (50 Hz)
- **Statistik Welford Kanal RED & IR (400 Hz)**: Min, Max, Mean DC, AC RMS, Peak-to-Peak, Rasio AC/DC (%), Utilisasi ADC 18-bit (`262143`), penghitung saturasi, *DC drift*, dan *Successive-Difference Noise RMS*.
- **Filter Anti-Aliasing & Desimasi 8×**: LPF *Butterworth* Orde-2 ($F_c = 10\text{ Hz}$ @ 400 Hz) dengan *warm-up* median 5 sampel awal diikuti desimasi ke 50 Hz (*process gain* SNR teoretis $+9,03\text{ dB}$).

---

## 5. Prosedur Pengambilan Data (Bab 6.1 Skripsi)

1. Buka [`RM1_hardware_timestamping_validation.ino`](./RM1_hardware_timestamping_validation.ino) di **Arduino IDE**, pilih board **ESP32S3 Dev Module** (`USB CDC On Boot: Enabled`), lalu klik **Upload**.
2. Buka **Serial Monitor** pada baud rate **`115200`** dan tempelkan jari secara stabil pada sensor GY-MAX30102.
3. Jalankan keempat mode secara berurutan tanpa me-restart ESP32-S3:
   - Biarkan **Mode 1** berjalan otomatis selama 30 detik (*ISR + FIFO Silent*).
   - Kirim **`2`** untuk **Mode 2** (30 detik, *ISR + FIFO + OLED 5 Hz*).
   - Kirim **`3`** untuk **Mode 3** (30 detik, *FreeRTOS Periodic Task 60 ms + OLED 5 Hz*).
   - Kirim **`4`** untuk **Mode 4** (30 detik, *Conventional Software Polling + OLED 5 Hz*).
4. Kirim **`w`** setelah tiap mode bila ingin mengekspor preview CSV gelombang 400 Hz & 50 Hz, lalu simpan seluruh log Serial Monitor untuk diolah dengan [`analyze_rm1.py`](./analyze_rm1.py).
