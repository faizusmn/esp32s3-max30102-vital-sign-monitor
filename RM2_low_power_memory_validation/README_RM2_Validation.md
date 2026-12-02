# Dokumentasi Firmware Validasi Rumusan Masalah 2 (RM2)

**Berkas Firmware**: [RM2_low_power_memory_validation.ino](file:///c:/Users/LENOVO/Downloads/BISMILLAH%20SKRIPSI/sketches/RM2_low_power_memory_validation/RM2_low_power_memory_validation.ino)  
**Target Platform**: ESP32-S3 + MAX30102 + OLED SSD1306 (128×64, I2C `0x3C`)  
**Tujuan**: Menghasilkan data uji kuantitatif terstruktur langsung dari perangkat keras (*hardware-in-the-loop*) untuk menjawab **Rumusan Masalah 2 (RM2)** mengenai efektivitas optimasi alokasi memori SRAM (`.bss` statis, desimasi *in-flight* $8\times$, *zero-heap leak*, elastisitas *ring buffer*) dan strategi *low-power mode* adaptif (reduksi interupsi CPU, beban bus $\text{I}^2\text{C}$, daya OLED & eksitasi optik LED) tanpa memicu risiko *data loss* maupun kebocoran data basi (*stale-FIFO leak*).

---

## 1. Spesifikasi Perangkat Keras & Konfigurasi Register

| Parameter / Register | Mode Aktif | Mode Low-Power Standby | Deskripsi Teknis |
| :--- | :---: | :---: | :--- |
| **Pin $\text{I}^2\text{C}$** | `GPIO8` (SDA), `GPIO9` (SCL) | `GPIO8` (SDA), `GPIO9` (SCL) | Bus $\text{I}^2\text{C}$ *Fast Mode* **$400\text{ kHz}$** (`Wire.setClock(400000)` dipulihkan setiap selesai *refresh* OLED). |
| **Pin Interupsi (`INT`)** | `GPIO4` (`FALLING`, *active-low*) | *Detached* (nonaktif) | Flag `isrAttached` memastikan `detachInterrupt()` hanya dipanggil jika ISR sedang terpasang. |
| **Alamat $\text{I}^2\text{C}$** | MAX30102: `0x57`, OLED: `0x3C` | MAX30102: `0x57`, OLED: `0x3C` | OLED mengirim *frame buffer* $1.024\text{ B}$ per *refresh* (`OLED_FRAME_BYTES`). |
| **`REG_FIFO_CONFIG` (`0x08`)** | `0x08` (`FIFO_ROLLOVER_EN=0`, `A_FULL=8`) | `0x18` (`FIFO_ROLLOVER_EN=1`, `A_FULL=8`) | Mode aktif memicu ISR setiap $24$ sampel (margin 8 slot = $20\text{ ms}$); mode standby menyalakan *rollover* agar sampel terbaru terus menimpa slot terlama. |
| **`REG_SPO2_CONFIG` (`0x0A`)** | `0x2F` ($400\text{ Hz}$, $411\ \mu\text{s}$ 18-bit, $4096\text{ nA}$) | `0x2F` ($400\text{ Hz}$, $411\ \mu\text{s}$ 18-bit, $4096\text{ nA}$) | Resolusi penuh 18-bit (`0..262143`) tetap dijaga agar ambang deteksi jari stabil. |
| **`REG_INT_ENABLE_1` (`0x02`)** | `0x80` (`A_FULL_EN = 1`) | `0x00` (IRQ mati) | Mengeliminasi $100\%$ interupsi CPU ($\sim 16,67\text{ Hz} \rightarrow 0,00\text{ Hz}$) selama standby. |
| **`REG_LED1_PA` / `REG_LED2_PA`** | `40` / `40` ($\sim 8\text{ mA}$/kanal) | `0` (Red mati) / `4` (IR $-90\%$) | Menghemat eksitasi optik $> 90\%$ sambil mempertahankan deteksi kehadiran jari (`LOW_POWER_FINGER_IR_THRESHOLD = 4640`). |
| **OLED SSD1306 (`0x3C`)** | `SSD1306_DISPLAYON` (~$5\text{ Hz}$) | `SSD1306_DISPLAYOFF` | Memutus *internal charge pump* layar OLED sehingga konsumsi turun menjadi $< 0,01\text{ mA}$. |

---

## 2. Arsitektur Pilar A & Pilar B pada Firmware RM2

```mermaid
flowchart TD
    subgraph PILAR_A["Pilar A: Alokasi Memori Statis dan Zero-Loss Buffering"]
        A1["isrTimestampQueue[128]\n(1.024 B = 1,0 KB)"] --> A2["ringBuffer[1024] PPGSample\n(24.576 B = 24,0 KB, Elastis 2,56 s)"]
        A2 --> A3["consumeRAMBuffer() -> Biquad LPF 10 Hz\n+ Desimasi In-Flight 8x (400 -> 50 Hz)"]
        A3 --> A4["windowBuffer dan analysis[750] + DSP E7.7\n(Hemat 87,5% RAM Window, Delta Heap = 0 B)"]
    end

    subgraph PILAR_B["Pilar B: Low-Power Mode Adaptif dan Clean Silicon Reset"]
        B1["Sesi Aktif 400 Hz\n(ISR ON, OLED ON, Red=40, IR=40)"] -->|"Jari Lepas > 3 dtk\n(Schmitt OFF < 50.000)"| B2["enterLowPowerModeInstrumented()\n(OLED OFF, Red=0, IR=4, ISR OFF)"]
        B2 -->|"lowPowerPollOnce() Tiap 150 ms\n(IR >= 4.640 x2 Berturut)"| B3["startActiveSessionInstrumented()\n(Shutdown-Reset FIFO Bersih -> 0 Stale Leak)"]
        B3 --> B1
    end
```

### Poin Kunci Implementasi
1. **100% Alokasi Memori Statis (`.bss`)**: Seluruh *buffer* pipeline ([Prototype_Final.ino](file:///c:/Users/LENOVO/Downloads/BISMILLAH%20SKRIPSI/sketches/Prototype_Final/Prototype_Final.ino)) dideklarasikan statis tanpa `malloc()` atau `new` pada jalur akuisisi, diikuti pemantauan `ESP.getFreeHeap()`, `ESP.getMinFreeHeap()`, `ESP.getMaxAllocHeap()`, dan `uxTaskGetStackHighWaterMark(NULL)`.
2. **Desimasi *In-Flight* $8\times$ Sebelum *Window Buffer***: `processFilteredSample()` menyaring sinyal $400\text{ Hz}$ dengan filter *Butterworth* Orde-2 ($F_c = 10\text{ Hz}$) dan langsung mendesimasikannya ke $50\text{ Hz}$ sebelum disimpan ke `windowRed[750]`, `windowIR[750]`, `windowTs[750]`, `windowSampleIndex[750]`, serta `analysis*[750]` — memangkas kebutuhan memori jendela $15\text{ detik}$ dan DSP E7.7 sebesar **$87,5\%$**.
3. **Instrumentasi Trafik Bus $\text{I}^2\text{C}$ & CPU *Active Duty Cycle***: Seluruh akses `writeRegister8()`, `readRegister8()`, `readOneFifoSample()`, dan `oledDisplayInstrumented()` mencatat `curI2cTxCount` serta `curI2cBytes` secara eksak; `lowPowerPollOnce()` membaca sampel paling segar langsung dengan menyetel `REG_FIFO_RD_PTR = (WR_PTR - 1) & 0x1F` (hanya $\sim 11\text{ byte}$ per polling $150\text{ ms}$).
4. **Sinkronisasi OLED Aman pada Mode 1, 2, 3, dan 4**: Pembaruan layar OLED di dalam loop disinkronkan agar dieksekusi tepat pada siklus ketika `servicePendingISRs()` baru mengosongkan FIFO hardware, sehingga transfer OLED $1.024\text{ byte}$ ($\sim 24\text{ ms}$) berada di dalam jendela aman $60\text{ ms}$ antar-*batch* dan mencegah *FIFO overflow* semu.

---

## 3. Empat Mode Pengujian Interaktif (`115200 baud`)

Saat ESP32-S3 *boot*, firmware menampilkan menu pada Serial Monitor (`115200` baud) dan menjalankan **Mode 1 secara otomatis** setelah hitung mundur 5 detik (`AUTOSTART_COUNTDOWN_MS = 5000UL`), kecuali pengguna memilih mode lain atau menekan `m`.

| Mode | Perintah | Durasi | Konfigurasi Pengujian | Tujuan Pembuktian RM2 |
| :--- | :---: | :---: | :--- | :--- |
| **Mode 1 (Default)** | `1` | $20\text{ dtk}$ | Akuisisi $400\text{ Hz}$ ISR $\rightarrow$ `ringBuffer[1024]` $\rightarrow$ Desimasi $50\text{ Hz}$ $\rightarrow$ DSP E7.7 (`1 Hz` setelah $t \ge 15\text{ s}$) | Membuktikan penghematan SRAM $87,5\%$, $\Delta \text{Heap} = 0\text{ B}$ (*zero leak/fragmentation*), latensi DSP, dan *0% data loss*. |
| **Mode 2** | `2` | $20\text{ dtk}$ ($10\text{s} + 10\text{s}$) | Fase 1: *Active* ($10\text{s}$) $\rightarrow$ Fase 2: `enterLowPowerModeInstrumented()` + `lowPowerPollOnce()` $150\text{ ms}$ ($10\text{s}$) | Mengukur reduksi frekuensi ISR ($-100\%$), trafik byte $\text{I}^2\text{C}$, *CPU active duty cycle*, audit register standby, serta estimasi umur baterai. |
| **Mode 3** | `3` | $\sim 17\text{ dtk}$ ($6\text{s}+5\text{s}+6\text{s}$) | Siklus *Active Sesi 1* $\rightarrow$ *Low-Power* (*Schmitt Trigger* `OFF < 50.000` atau *trigger* $6\text{s}$) $\rightarrow$ *Wake-Up Sesi 2* ($IR \ge 4.640$ atau *trigger* $5\text{s}$) | Mengukur latensi *sleep/wake-up* ($\text{ms}$) dan membuktikan **0 *stale-FIFO leak***, indeks Sesi 2 reset bersih ke `0`, dan waktu monotonik. |
| **Mode 4** | `4` | $15\text{ dtk}$ | Menyuntikkan 4 gelombang *consumer stall* (`consumeRAMBuffer()` ditahan $100$, $250$, $500$, dan $1.000\text{ ms}$) saat akuisisi $400\text{ Hz}$ aktif | Membuktikan elastisitas `ringBuffer[1024]` ($2,56\text{ dtk}$), mengukur puncak pengisian tiap tahap & *drain recovery time* ($\text{ms}$) dengan `ramOverflowSamples = 0`. |

### Daftar Perintah Serial Tambahan
* **`a`** : Mencetak laporan khusus **Audit Alokasi Memori SRAM Statis (`.bss`)** dan tabel Markdown Bab 4 kapan saja.
* **`p`** : Mencetak ulang laporan lengkap mode terakhir beserta **Tabel Komparasi Lintas Mode RM2**.
* **`w`** : Mengekspor **CSV Telemetri RM2** (sampel deret waktu per $200\text{ ms}$: `t_ms, state_code, isr_rate_hz, i2c_bytes_per_s, ring_occ, ring_max, free_heap_b, led_red_pa, led_ir_pa, oled_on, loss_total`) serta **CSV Stall Stress-Test Mode 4** jika Mode 4 baru dijalankan.
* **`i`** : Memasukkan hasil pengukuran arus multimeter aktual dalam satuan $\text{mA}$ (contoh: ketik **`i 74.5 31.2`** lalu tekan Enter) untuk memperbarui perhitungan daya ($\text{mW}$), persen penghematan arus, dan proyeksi umur baterai Li-Po $1.200\text{ mAh}$ / $3,7\text{ V}$.
* **`m`** : Membatalkan *auto-start* atau menghentikan pengujian dan menampilkan menu utama.
* **`r`** : Melakukan *restart* perangkat keras ESP32-S3 (`ESP.restart()`).

---

## 4. Metrik Evaluasi & Formulasi Matematis yang Dihitung

### A. Efisiensi Alokasi Memori SRAM & Integritas Heap (Mode 1)
1. **Ukuran Aktual Pipeline Statis vs Tanpa Desimasi**:
   $$S_{\text{hemat}} = S_{\text{400Hz hipotetis}} - S_{\text{aktual 50Hz}}, \qquad \eta_{\text{RAM}} = \frac{S_{\text{hemat}}}{S_{\text{400Hz hipotetis}}} \times 100\%$$
2. **Stabilitas Heap Dinamis (*Zero Memory Leak*)**:
   $$\Delta \text{Heap} = \text{FreeHeap}_{\text{akhir}} - \text{FreeHeap}_{\text{awal}} \quad (\text{Target} = 0\text{ B})$$
3. **Kapasitas Penyangga & *Lossless Accounting***:
   * Rasio okupansi puncak *ring buffer*: $\text{Occ}_{\max} (\%) = \frac{\text{ringMaxCount}}{1024} \times 100\%$.
   * Verifikasi $\text{Expected (ISR} \times 24\text{)} = \text{Acquired} = \text{Stored} = \text{Consumed}$ dan $\text{Sample Loss Rate} = 0,000000\%$.

### B. Efisiensi *Low-Power Mode*, Trafik $\text{I}^2\text{C}$ & Umur Baterai (Mode 2)
1. **Reduksi Frekuensi ISR & Trafik $\text{I}^2\text{C}$**:
   $$\text{Reduksi }\text{I}^2\text{C} (\%) = \left(1 - \frac{B_{\text{LP}} / T_{\text{LP}}}{B_{\text{Active}} / T_{\text{Active}}}\right) \times 100\%$$
   di mana $B$ adalah total byte transaksi $\text{I}^2\text{C}$ terukur (termasuk frame OLED $1.024\text{ B}$ pada *Active Mode*) dan $T$ adalah durasi fase dalam detik.
2. **CPU Active Duty Cycle**:
   $$D_{\text{CPU}} (\%) = \frac{\sum t_{\text{aktif loop}}}{T_{\text{fase}}} \times 100\%$$
3. **Daya Sistem & Estimasi Umur Baterai Li-Po ($1.200\text{ mAh}$, $3,7\text{ V}$)**:
   $$P = V_{\text{nom}} \times I, \qquad T_{\text{baterai}} = \frac{1.200\text{ mAh}}{I_{\text{mA}}}, \qquad \text{Faktor Perpanjangan} = \frac{I_{\text{Active}}}{I_{\text{LowPower}}}$$

### C. Keamanan Transisi FSM & Elastisitas *Consumer Stall* (Mode 3 & Mode 4)
* **Kriteria *Zero Stale-FIFO Leak* (Mode 3)**: Setelah `startActiveSessionInstrumented(true)` mengeksekusi *clean silicon shutdown-reset cycle*, jumlah slot FIFO pra-bangun wajib $0/32$, indeks sampel pertama Sesi 2 wajib `0`, dan $\text{Ts}_{\text{Sesi2}}[0] > \text{Ts}_{\text{Sesi1}}[\text{akhir}]$.
* **Prediksi Okupansi *Consumer Stall* (Mode 4)**: Selama jeda $\Delta t_{\text{stall}} \in \{100, 250, 500, 1.000\}\text{ ms}$, puncak pengisian `ringBuffer[1024]` mengikuti jumlah *batch* FIFO yang datang: $N_{\text{peak}} \approx 24 \times \lceil \Delta t_{\text{stall}} / 60\text{ ms} \rceil \ll 1.024$, lalu dikuras habis hingga `ringCount == 0` dalam `drainRecoveryUs`.

---

## 5. Prosedur Pengambilan Data untuk Bab 4 Skripsi

1. Buka [RM2_low_power_memory_validation.ino](file:///c:/Users/LENOVO/Downloads/BISMILLAH%20SKRIPSI/sketches/RM2_low_power_memory_validation/RM2_low_power_memory_validation.ino) di **Arduino IDE**, pilih board **ESP32S3 Dev Module** (pastikan pustaka `SparkFun MAX3010x`, `Adafruit GFX`, dan `Adafruit SSD1306` terpasang), lalu klik **Upload**.
2. *(Opsional Pengukuran Arus Nyata)* Hubungkan multimeter DC (skala `mA`) secara seri pada jalur catu daya perangkat sebelum menyalakan atau menjalankan Mode 2.
3. Buka **Serial Monitor** pada baud rate **`115200`**, tempelkan jari secara stabil pada sensor MAX30102, dan biarkan **Mode 1** berjalan otomatis selama 20 detik hingga laporan SRAM Audit & *Lossless Accounting* tercetak.
4. Kirim **`2`** untuk menjalankan **Mode 2** ($10\text{s}$ Active $\rightarrow$ $10\text{s}$ Low-Power Standby). Jika menggunakan multimeter, catat arus rata-rata pada 10 detik pertama (`Active`) dan 10 detik kedua (`Low-Power`), lalu kirim **`i <mA_active> <mA_lowpower>`** (misal `i 74.5 31.2`) setelah Mode 2 selesai.
5. Kirim **`w`** setelah Mode 2 (jika ingin menyimpan CSV telemetri transisi Active $\rightarrow$ Low-Power berinterval $200\text{ ms}$).
6. Kirim **`3`** untuk menjalankan **Mode 3** (dapat mengetes lepas jari saat Sesi 1 lalu tempel jari saat Standby, atau membiarkan transisi otomatis berjalan).
7. Kirim **`4`** untuk menjalankan **Mode 4** (*Stall Stress-Test* $100\text{–}1.000\text{ ms}$), lalu kirim **`w`** setelah selesai untuk mengekspor CSV deret waktu pengisian *ring buffer* dan tabel 4 tahap *stall* beserta **Tabel Komparasi Lintas Mode RM2** siap salin ke Bab 4 Skripsi.

Lihat juga salinan utama pada [dokumentasi-firmware-rm2.md](file:///c:/Users/LENOVO/Downloads/BISMILLAH%20SKRIPSI/markdown/dokumentasi-firmware-rm2.md).
