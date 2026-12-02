# Dokumentasi Firmware Validasi Rumusan Masalah 2 (RM2)

**Berkas Firmware**: [`RM2_low_power_memory_validation.ino`](./RM2_low_power_memory_validation.ino)  
**Skrip Analisis**: [`analyze_rm2.py`](./analyze_rm2.py)  
**Target Platform**: ESP32-S3 + GY-MAX30102 + OLED SSD1306 (128×64, I²C `0x3C`)  
**Tujuan**: Menghasilkan data uji kuantitatif terstruktur langsung dari perangkat keras (*hardware-in-the-loop*) untuk menjawab **Rumusan Masalah 2 (RM2)** mengenai efektivitas optimasi alokasi memori SRAM (`.bss` statis, desimasi *in-flight* 8×/4×, *zero-heap leak*, elastisitas *ring buffer*) dan strategi *low-power mode* adaptif (reduksi interupsi CPU, beban bus I²C, daya OLED & eksitasi optik LED) tanpa memicu risiko *data loss* maupun kebocoran data basi (*stale-FIFO leak*).

---

## 1. Spesifikasi Perangkat Keras & Konfigurasi Register

| Parameter / Register | Mode Aktif | Mode Low-Power Standby | Deskripsi Teknis |
| :--- | :---: | :---: | :--- |
| **Pin I²C** | `GPIO8` (SDA), `GPIO9` (SCL) | `GPIO8` (SDA), `GPIO9` (SCL) | Bus I²C *Fast Mode* **400 kHz** (`Wire.setClock(400000)` dipulihkan setiap selesai *refresh* OLED). |
| **Pin Interupsi (`INT`)** | `GPIO4` (`FALLING`, *active-low*) | *Detached* (nonaktif) | Flag `isrAttached` memastikan `detachInterrupt()` hanya dipanggil jika ISR sedang terpasang. |
| **Alamat I²C** | MAX30102: `0x57`, OLED: `0x3C` | MAX30102: `0x57`, OLED: `0x3C` | OLED mengirim *frame buffer* 1.024 B per *refresh* (`OLED_FRAME_BYTES`). |
| **`REG_FIFO_CONFIG` (`0x08`)** | `0x08` (`FIFO_ROLLOVER_EN=0`, `A_FULL=8`) | `0x18` (`FIFO_ROLLOVER_EN=1`, `A_FULL=8`) | Mode aktif memicu ISR setiap 24 sampel (margin 8 slot = 20 ms); mode standby menyalakan *rollover* agar sampel terbaru terus menimpa slot terlama. |
| **`REG_SPO2_CONFIG` (`0x0A`)** | `0x2F` (400 Hz, 411 μs 18-bit, 4096 nA) | `0x2F` (400 Hz, 411 μs 18-bit, 4096 nA) | Resolusi penuh 18-bit (`0..262143`) tetap dijaga agar ambang deteksi jari stabil. |
| **`REG_INT_ENABLE_1` (`0x02`)** | `0x80` (`A_FULL_EN = 1`) | `0x00` (IRQ mati) | Mengeliminasi 100% interupsi CPU (~16,67 Hz → 0,00 Hz) selama standby. |
| **`REG_LED1_PA` / `REG_LED2_PA`** | `40` / `40` (~8 mA/kanal) | `0` (Red mati) / `4` (IR −90%) | Menghemat eksitasi optik > 90% sambil mempertahankan deteksi kehadiran jari (`LOW_POWER_FINGER_IR_THRESHOLD = 4640`). |
| **OLED SSD1306 (`0x3C`)** | `SSD1306_DISPLAYON` | `SSD1306_DISPLAYOFF` | Memutus *internal charge pump* layar OLED sehingga konsumsi turun menjadi < 0,01 mA. |

---

## 2. Arsitektur Pilar A & Pilar B pada Firmware RM2

```mermaid
flowchart TD
    subgraph PILAR_A["Pilar A: Alokasi Memori Statis (.bss) dan Zero-Loss Buffering"]
        A1["isrTimestampQueue[128]\n(1.024 B = 1,0 KB)"] --> A2["ringBuffer[1024] PPGSample\n(24.576 B = 24,0 KB, Elastis 2,56 s)"]
        A2 --> A3["consumeRAMBuffer() -> Biquad LPF 10 Hz\n+ Desimasi In-Flight 8x (50 Hz) & 4x (100 Hz)"]
        A3 --> A4["Window 30s 50 Hz (1.500) + 100 Hz BP (3.000)\n(Total Sistem+TinyML 139,23 KB, Delta Heap = 0 B)"]
    end

    subgraph PILAR_B["Pilar B: Low-Power Mode Adaptif dan Clean Silicon Reset"]
        B1["Sesi Aktif 400 Hz\n(ISR ON, OLED ON, Red=40, IR=40)"] -->|"Jari Lepas > 3 dtk\n(Schmitt OFF < 50.000)"| B2["enterLowPowerModeInstrumented()\n(OLED OFF, Red=0, IR=4, ISR OFF)"]
        B2 -->|"lowPowerPollOnce() Tiap 150 ms\n(IR >= 4.640 x2 Berturut)"| B3["startActiveSessionInstrumented()\n(Shutdown-Reset FIFO Bersih -> 0 Stale Leak)"]
        B3 --> B1
    end
```

### Poin Kunci Implementasi
1. **100% Alokasi Memori Statis (`.bss`)**: Seluruh *buffer* pipeline ([`Prototype_Final.ino`](../Prototype_Final/Prototype_Final.ino)) dideklarasikan statis tanpa `malloc()` atau `new` pada jalur akuisisi, diikuti pemantauan `ESP.getFreeHeap()`, `ESP.getMinFreeHeap()`, `ESP.getMaxAllocHeap()`, dan `uxTaskGetStackHighWaterMark(NULL)`.
2. **Desimasi *In-Flight* 8× (50 Hz) & 4× (100 Hz) Sebelum *Window Buffer***: `processFilteredSample()` menyaring sinyal 400 Hz dengan filter *Butterworth* Orde-2 ($F_c = 10\text{ Hz}$) dan langsung mendesimasikannya ke jendela 30 detik 50 Hz (`1.500` sampel untuk HR/SpO₂/RR) dan 100 Hz (`3.000` sampel untuk BP), menghemat kebutuhan SRAM *window* secara drastis dibandingkan penyimpanan mentah 400 Hz (`12.000` sampel).
3. **Instrumentasi Trafik Bus I²C & CPU *Active Duty Cycle***: Seluruh akses `writeRegister8()`, `readRegister8()`, `readOneFifoSample()`, dan `oledDisplayInstrumented()` mencatat `curI2cTxCount` serta `curI2cBytes` secara eksak; `lowPowerPollOnce()` membaca sampel paling segar langsung dengan menyetel `REG_FIFO_RD_PTR = (WR_PTR - 1) & 0x1F` (~11 *byte* per *polling* 150 ms).

---

## 3. Empat Mode Pengujian Interaktif (`115200 baud`)

Saat ESP32-S3 *boot*, firmware menampilkan menu pada Serial Monitor (`115200` baud) dan menjalankan **Mode 1 secara otomatis** setelah hitung mundur 5 detik (`AUTOSTART_COUNTDOWN_MS = 5000UL`), kecuali pengguna memilih mode lain atau menekan `m`.

| Mode | Perintah | Durasi | Konfigurasi Pengujian | Tujuan Pembuktian RM2 |
| :--- | :---: | :---: | :--- | :--- |
| **Mode 1 (Default)** | `1` | 35 dtk | Akuisisi 400 Hz ISR → `ringBuffer[1024]` → Desimasi 8× (50 Hz, 30 s) & 4× (100 Hz BP, 30 s) + DSP E7.7 | Membuktikan efisiensi alokasi SRAM `.bss` (`47,30 KB` akuisisi+DSP; `139,23 KB` total sistem+TinyML), $\Delta \text{Heap} = 0\text{ B}$ (*zero leak*), latensi DSP, dan *0% data loss*. |
| **Mode 2** | `2` | 20 dtk (10s + 10s) | Fase 1: *Active* (10 s) → Fase 2: `enterLowPowerModeInstrumented()` + `lowPowerPollOnce()` 150 ms (10 s) | Mengukur reduksi frekuensi ISR (−100%), trafik *byte* I²C (−95,1%), *CPU active duty cycle*, audit register standby, serta proyeksi umur baterai bersama ukur arus multimeter seri. |
| **Mode 3** | `3` | ~20 dtk | Siklus *Active Sesi 1* → *Low-Power* (*Schmitt Trigger* `OFF < 50.000`) → *Wake-Up Sesi 2* (`IR >= 4.640` fisik) | Mengukur latensi *sleep/wake-up* (ms) dan membuktikan **0 *stale-FIFO leak***, indeks Sesi 2 reset bersih ke `0`, dan *timestamp* monotonik. |
| **Mode 4** | `4` | 15 dtk | Menyuntikkan 4 gelombang *consumer stall* (`consumeRAMBuffer()` ditahan 100, 250, 500, dan 1.000 ms) saat akuisisi 400 Hz aktif | Membuktikan elastisitas `ringBuffer[1024]` (kapasitas 2,56 dtk), mengukur okupansi puncak (maks 41,4% pada stall 1.000 ms) & *drain recovery time* dengan `ramOverflowSamples = 0`. |

### Daftar Perintah Serial Tambahan
- **`a`** : Mencetak laporan **Audit Alokasi Memori SRAM Statis (`.bss`)** kapan saja.
- **`p`** : Mencetak ulang laporan lengkap mode terakhir beserta tabel komparasi lintas mode RM2.
- **`w`** : Mengekspor **CSV Telemetri RM2** (interval 200 ms) serta **CSV Stall Stress-Test Mode 4**.
- **`i`** : Memasukkan hasil pengukuran arus multimeter aktual dalam satuan mA (contoh: `i 52.6 44.0` lalu Enter) untuk memperbarui perhitungan daya (mW), persentase penghematan arus, dan proyeksi umur baterai Li-Po 1.200 mAh / 3,7 V.
- **`m`** : Membatalkan *auto-start* atau menghentikan pengujian dan menampilkan menu utama.
- **`r`** : Melakukan *restart* perangkat keras ESP32-S3 (`ESP.restart()`).

---

## 4. Prosedur Pengambilan Data (Bab 6.2 Skripsi)

1. Buka [`RM2_low_power_memory_validation.ino`](./RM2_low_power_memory_validation.ino) di **Arduino IDE**, pilih board **ESP32S3 Dev Module** (`USB CDC On Boot: Enabled`), lalu klik **Upload**.
2. *(Pengukuran Arus Nyata)* Hubungkan multimeter DC (skala `200 mA`) secara seri pada jalur catu daya baterai Li-Po 3,7 V 1.200 mAh.
3. Buka **Serial Monitor** (`115200` baud), tempelkan jari secara stabil pada sensor GY-MAX30102, dan biarkan **Mode 1** berjalan selama 35 detik hingga laporan SRAM Audit & *Lossless Accounting* tercetak.
4. Kirim **`2`** untuk menjalankan **Mode 2** (10 s Active → 10 s Low-Power Standby), catat arus rata-rata multimeter pada kedua fase, lalu kirim **`i <mA_active> <mA_lowpower>`** (misal `i 52.60 44.00`) diikuti **`w`** untuk ekspor CSV telemetri.
5. Kirim **`3`** untuk validasi siklus FSM dan uji *zero stale-FIFO leak*, lalu kirim **`4`** untuk *stress-test consumer stall* 100–1.000 ms (diikuti **`w`**).
6. Simpan log Serial Monitor dan olah menggunakan [`analyze_rm2.py`](./analyze_rm2.py).
