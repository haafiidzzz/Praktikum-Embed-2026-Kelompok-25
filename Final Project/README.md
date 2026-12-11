# Self-Balancing Robot Berbasis ESP32-S3 dengan Kendali Kaskade PD–Encoder dan Panel Kendali Nirkabel Multi-Touch

Laporan Akhir Praktikum Sistem Tertanam (*Embedded Systems*) — Implementasi, Pemodelan Sim-to-Real, dan Pengujian Robot Dua Roda Penyeimbang Mandiri (*Two-Wheeled Self-Balancing Robot*).

---

## 1. Judul & Identitas Kelompok

- **Judul Proyek**: *Self-Balancing Robot* (Robot Penyeimbang Mandiri Dua Roda Berbasis ESP32-S3)
- **Nomor Kelompok**: `[Isi Nomor Kelompok]`
- **Mata Kuliah**: Praktikum Sistem Tertanam (*Embedded Systems*)

| No. | Nama Lengkap | NRP | Peran / Kontribusi |
| :-: | :--- | :---: | :--- |
| 1 | `[Isi Nama Anggota 1]` | `[Isi NRP 1]` | `[Isi Peran, mis. Firmware & Sistem Kontrol]` |
| 2 | `[Isi Nama Anggota 2]` | `[Isi NRP 2]` | `[Isi Peran, mis. Hardware, Wiring & Power]` |
| 3 | `[Isi Nama Anggota 3]` | `[Isi NRP 3]` | `[Isi Peran, mis. Desain Mekanik 3D & Uji Lintasan]` |
| 4 | `[Isi Nama Anggota 4]` | `[Isi NRP 4]` | `[Isi Peran, mis. Web UI, Telemetri & Dokumentasi]` |

---

## 2. Latar Belakang & Tujuan

### 2.1 Latar Belakang
*Self-Balancing Robot* merupakan implementasi fisik dari sistem klasik **bandul terbalik beroda** (*wheeled inverted pendulum*). Secara dinamika, sistem dua roda ini bersifat **tidak stabil pada kalang terbuka** (*open-loop unstable*), **non-linear**, dan ***underactuated*** (memiliki lebih banyak derajat kebebasan dibandingkan jumlah aktuator). Tanpa kendali umpan balik aktif berfrekuensi tinggi, deviasi sudut sekecil apa pun dari titik kesetimbangan vertikal akan diperkuat oleh torsi gravitasi hingga robot jatuh.

Selain ketidakstabilan alami, implementasi nyata pada mikrokontroler tertanam menghadapi berbagai tantangan fisik: derau getaran mekanis pada akselerometer, *drift* integrasi pada giroskop, zona mati (*deadzone* / *stiction*) pada *gearbox* motor DC dan *driver* L298N, penurunan tegangan (*voltage sag*) baterai saat akselerasi mendadak, serta perbedaan karakteristik antara roda kiri dan kanan. Oleh karena itu, diperlukan perpaduan akuisisi sensor terfilter, arsitektur kendali kaskade berbasis IMU dan *encoder* kuadratur, serta antarmuka telemetri nirkabel untuk kalibrasi dan pengujian secara aman.

### 2.2 Tujuan & Target Performa
Proyek ini bertujuan merancang, membangun, dan menguji *Self-Balancing Robot* berbasis ESP32-S3 dengan target performa terukur sebagai berikut:
1. **Stabilitas Berdiri Diam (*Position Hold*)**: Mampu berdiri tegak secara mandiri selama $\ge 1$ menit tanpa jatuh dengan menjaga posisi linear dalam rentang deviasi sentimeter ($\le 3\text{ cm}$) serta osilasi tubuh (*gyro RMS*) rendah ($\le 3.5\text{ }^\circ/\text{s}$).
2. **Pergerakan Maju–Mundur Lurus**: Mampu bergerak maju dan mundur pada lintasan lurus ($0.20\text{–}0.40\text{ m}$ maupun lintasan uji $1\text{ m} \times 1\text{ m}$) tanpa jatuh dengan sinkronisasi roda kiri–kanan yang presisi.
3. **Manuver Belok & Kendali Multi-Touch Nirkabel**: Mampu melakukan belok poros tengah (*zero-radius pivot*) dan kombinasi gerak maju/mundur + belok secara *real-time* melalui panel web Wi-Fi (`http://192.168.4.1/`) dengan proteksi keselamatan (*safety cutoff* & anti-*runaway*).

---

## 3. Spesifikasi Hardware & Bill of Materials (BOM)

### 3.1 Ringkasan Konstruksi Mekanik & Elektrik
Robot dibangun dengan sasis 3 tingkat (*3-deck*) berbahan **3D Print PLA** dengan lebar internal **12 cm** (`base 1/2/3 12 cm.stl` dan `Handle kanan kiri V2.stl`), jarak antar pusat roda (*wheel track*) $16.4\text{ cm}$, diameter roda **$\varnothing 68.9\text{ mm}$** ($r = 34.45\text{ mm}$), serta massa total sekitar **$592\text{ g}$**:
- **Bawah Base 1**: 2× *bracket* motor PLA + 2× motor DC *gearbox* JGA25-370/371 670 RPM dengan *encoder* kuadratur 408 CPR ($18.85\text{ pulse/cm}$).
- **Base 1 ($z_{\text{top}} = +32.25\text{ mm}$ dari poros roda)**: PCB *perfboard*, mikrokontroler **ESP32-S3**, dan sensor IMU **MPU92.65** (antarmuka SPI).
- **Base 2 ($z_{\text{top}} = +80.25\text{ mm}$)**: Modul *driver* motor **L298N Dual H-Bridge** lengkap dengan *heatsink*.
- **Base 3 ($z_{\text{top}} = +135.88\text{ mm}$)**: *Holder* baterai 3S + 3 sel **Li-ion 18650** ($\sim 10.7\text{–}12.4\text{ V}$, massa $\sim 158\text{ g}$) yang memposisikan pusat massa (*Center of Gravity*) lebih tinggi sehingga memperlambat frekuensi jatuh alami bandul.

### 3.2 Tabel Bill of Materials (BOM)

| No. | Komponen | Spesifikasi Aktual | Jumlah | Estimasi Harga Satuan (Rp) | Subtotal (Rp) |
| :-: | :--- | :--- | :-: | ---: | ---: |
| 1 | Mikrokontroler ESP32-S3 | ESP32-S3 DevKitC-1 (Dual-core 240 MHz, Wi-Fi, SPI DMA, PCNT, LEDC, WS2812 GPIO 48) | 1 unit | 95.000 | 95.000 |
| 2 | Sensor IMU MPU92.65 | 9-DOF IMU (digunakan Accel + Gyro 6-axis via SPI 4 MHz) | 1 unit | 55.000 | 55.000 |
| 3 | Driver Motor L298N | Dual H-Bridge 2A/channel + regulator 5V onboard & heatsink | 1 unit | 22.000 | 22.000 |
| 4 | Motor DC + Encoder | JGA25-370/371 12V 670 RPM + Encoder Quadrature Hall 408 CPR | 2 unit | 95.000 | 190.000 |
| 5 | Baterai Li-ion 18650 | 3.7V nominal (dirangkai 3S: 10.7–12.4 V) | 3 sel | 25.000 | 75.000 |
| 6 | Holder Baterai 3S 18650 | Tempat baterai seri 3 sel (terpasang di Base 3) | 1 unit | 12.000 | 12.000 |
| 7 | Roda & Hub Coupling | Ban karet + velg $\varnothing 68.9\text{ mm}$ (lebar 30 mm) + kopling poros 4 mm | 2 set | 22.500 | 45.000 |
| 8 | Sasis 3D Print PLA | Base 1, Base 2, Base 3 (lebar 12 cm), 2× Handle V2, 2× Bracket Motor (~125 g PLA) | 1 set | 65.000 | 65.000 |
| 9 | PCB, Kabel & Fastener | PCB perfboard, pin header, kabel jumper, saklar daya, baut & mur M3 | 1 paket | 35.000 | 35.000 |
| | **Total Estimasi Biaya Riil** | | | | **Rp 594.000** |

---

## 4. Arsitektur Sistem & Wiring Diagram

### 4.1 Diagram Blok Sistem

```mermaid
flowchart LR
    subgraph SENS ["Akuisisi Sensor"]
        IMU["IMU MPU92.65\n(SPI2 DMA 4 MHz, 100 Hz)"]
        ENC1["Encoder M1\n(PCNT 408 CPR)"]
        ENC2["Encoder M2\n(PCNT 408 CPR)"]
    end

    subgraph MCU ["ESP32-S3 (FreeRTOS Dual-Task)"]
        FILT["1D Kalman Filter Gyro\n+ Complementary Filter α=0.99"]
        OUTER["Outer Loop 20 Hz\nPosition Hold / Velocity /\nYaw Sync & Pushback"]
        INNER["Inner Loop 100 Hz\nPD Keseimbangan +\nsmoothPwm & LPF PWM"]
        WEB["Wi-Fi AP 'BOT' + HTTP Server\n(http://192.168.4.1/)"]
        RGB["Status LED WS2812\n(GPIO 48)"]
    end

    subgraph ACT ["Aktuator & Daya"]
        DRV["Driver L298N\n(LEDC PWM 20 kHz, 10-bit)"]
        M1["Motor 1 (Kiri)\nJGA25 670 RPM"]
        M2["Motor 2 (Kanan)\nJGA25 670 RPM"]
        BAT["Baterai 3S 18650\n(10.7–12.4 V)"]
    end

    UI["Browser HP / Laptop\nGamepad Multi-Touch & Telemetri"]

    IMU --> FILT
    FILT -->|"angle (roll), rate (gx)"| INNER
    ENC1 & ENC2 -->|"pps1, pps2, pos, yaw_diff"| OUTER
    UI <-->|"HTTP GET /status & POST /command"| WEB
    WEB -->|"drive, turn, gains, arm/stop"| OUTER
    WEB -->|"upright, kp, kd, min_pwm"| INNER
    OUTER -->|"tilt_trim, steer_u1/u2"| INNER
    INNER -->|"PWM M1 & M2 (≤ 0.84)"| DRV
    INNER --> RGB
    BAT -->|"V_motor (11.1–12.4 V)"| DRV
    DRV --> M1 & M2
```

### 4.2 Skematik Rangkaian & Manajemen Daya (*Power Management*)

Untuk mencegah *brownout* dan derau induktif motor mengganggu mikrokontroler, jalur daya dipisahkan antara **daya beban motor** ($10.7\text{–}12.4\text{ V}$ langsung dari baterai 3S ke terminal `+12V` L298N) dan **daya logika** ($5\text{ V}$ ke ESP32-S3 serta $3.3\text{ V}$ untuk IMU MPU92.65 dan *encoder* Hall) dengan satu titik referensi **Common Ground (GND)**.

```mermaid
flowchart TB
    subgraph PWR ["Power Management (Base 3 → Base 2 → Base 1)"]
        BATT["Baterai 3S 18650\n(10.7–12.4 V)"]
        SW["Saklar Utama"]
        REG["Regulator 5V\n(Step-Down / L298N 5V Out)"]
        LDO["Regulator 3.3V\n(ESP32-S3 Onboard)"]
    end

    subgraph L298 ["Driver Motor L298N (Base 2)"]
        L_PWR["+12V / GND"]
        L_M1["ENA=GPIO4 | IN1=GPIO5 | IN2=GPIO6"]
        L_M2["IN3=GPIO7 | IN4=GPIO15 | ENB=GPIO16"]
    end

    subgraph ESP ["ESP32-S3 (Base 1)"]
        E_SPI["SPI2: MOSI=35, SCLK=36, MISO=37, CS=39"]
        E_ENC["PCNT: Enc1(17,18) | Enc2(8,9)"]
        E_PWM["LEDC+GPIO: M1(4,5,6) | M2(7,15,16)"]
        E_LED["RGB LED WS2812: GPIO48"]
    end

    MPU["IMU MPU92.65\n(VCC 3.3V, SPI Mode 3)"]
    M1["Motor 1 + Enc1 (VCC 3.3V)"]
    M2["Motor 2 + Enc2 (VCC 3.3V)"]

    BATT --> SW
    SW -->|"Jalur Daya Motor (11.1–12.4V)"| L_PWR
    SW --> REG -->|"5V Logika"| ESP
    ESP --> LDO -->|"3.3V Sensor"| MPU
    LDO -->|"3.3V Encoder"| M1 & M2

    E_SPI <--> MPU
    E_PWM --> L_M1 & L_M2
    L_M1 --> M1
    L_M2 --> M2
    M1 & M2 -->|"Sinyal Kuadratur A/B"| E_ENC
```

### 4.3 Tabel Pinout Lengkap (Sesuai `main/main.cpp`)

| Subsistem | Sinyal / Pin Modul | Pin ESP32-S3 | Mode / Konfigurasi Periferal |
| :--- | :--- | :---: | :--- |
| **IMU MPU92.65 (SPI2)** | MOSI (SDI) | `GPIO 35` | `SPI2_HOST`, DMA Auto, 4 MHz, SPI Mode 3 (`CPOL=1, CPHA=1`) |
| **IMU MPU92.65 (SPI2)** | SCLK | `GPIO 36` | Clock SPI 4 MHz |
| **IMU MPU92.65 (SPI2)** | MISO (SDO) | `GPIO 37` | Data masuk DMA (`REG_ACCEL_XOUT_H`, 14 byte burst) |
| **IMU MPU92.65 (SPI2)** | CS (nCS) | `GPIO 39` | Chip Select aktif rendah |
| **Motor 1 (Kiri — L298N)** | ENA (PWM) | `GPIO 4` | `LEDC_TIMER_0`, `LEDC_CHANNEL_0`, 20 kHz, resolusi 10-bit |
| **Motor 1 (Kiri — L298N)** | IN1 | `GPIO 5` | Digital Output (arah putar, `M1_BALANCE_SIGN = -1`) |
| **Motor 1 (Kiri — L298N)** | IN2 | `GPIO 6` | Digital Output (arah putar) |
| **Encoder 1 (Motor 1)** | Phase A (`ENCA`) | `GPIO 17` | Hardware `PCNT` Quadrature 4× + Internal Pull-Up, glitch filter 1 µs |
| **Encoder 1 (Motor 1)** | Phase B (`ENCB`) | `GPIO 18` | Hardware `PCNT` Quadrature 4× + Internal Pull-Up |
| **Motor 2 (Kanan — L298N)** | IN1 (IN3 L298N) | `GPIO 7` | Digital Output (arah putar, `M2_BALANCE_SIGN = +1`) |
| **Motor 2 (Kanan — L298N)** | IN2 (IN4 L298N) | `GPIO 15` | Digital Output (arah putar) |
| **Motor 2 (Kanan — L298N)** | ENA (ENB L298N) | `GPIO 16` | `LEDC_TIMER_1`, `LEDC_CHANNEL_1`, 20 kHz, resolusi 10-bit |
| **Encoder 2 (Motor 2)** | Phase A (`ENCA`) | `GPIO 8` | Hardware `PCNT` Quadrature 4× + Internal Pull-Up, glitch filter 1 µs |
| **Encoder 2 (Motor 2)** | Phase B (`ENCB`) | `GPIO 9` | Hardware `PCNT` Quadrature 4× + Internal Pull-Up |
| **Indikator Status** | Onboard RGB LED | `GPIO 48` | WS2812 via RMT 10 MHz (Hijau = *Armed/Balance*, Mati = *Idle/Fault*) |

---

## 5. Implementasi Metode (Inti Teknis)

### 5.1 Data Akuisisi & Filtering IMU (`main/mpu.cpp` & `main/include/mpu.hpp`)
Akuisisi data IMU dijalankan pada *task* FreeRTOS terdedikasi (`MPU_task`, prioritas 5) dengan periode sampling tetap **`10 ms` (`100 Hz`)** menggunakan `vTaskDelayUntil`. Pembacaan 14 byte register sensor (`0x3B`–`0x48`: akselerometer 3-sumbu, suhu, giroskop 3-sumbu) dilakukan dalam satu transaksi **SPI DMA** berkecepatan 4 MHz (dengan I2C internal MPU dinonaktifkan melalui `REG_USER_CTRL = 0x10` dan sumber *clock* PLL `REG_PWR_MGMT_1 = 0x01`).

Tahapan pemrosesan sinyal IMU meliputi:
1. **Kalibrasi Bias Giroskop saat Boot**: Sebelum *loop* kendali dimulai, fungsi `mpu.calibrateGyro(300, 10)` mengambil **300 sampel** selama 3 detik saat robot dalam kondisi diam untuk menghitung rata-rata *offset* bias statis giroskop ($b_{gx}, b_{gy}, b_{gz}$). Nilai mentah giroskop (`131.0 LSB/(°/s)`) langsung dikurangi bias tersebut.
2. **1D Kalman Filter pada Laju Sudut Giroskop**: Laju sudut mentah dari giroskop masih mengandung derau frekuensi tinggi akibat getaran *gearbox* motor yang dapat memicu *chatter* pada komponen Derivatif (D). Setiap sumbu giroskop disaring dengan filter Kalman 1D (`Q = 0.03`, `R = 0.02`):
   $$P_k^- = P_{k-1} + Q, \qquad K_k = \frac{P_k^-}{P_k^- + R}, \qquad \hat{\omega}_k = \hat{\omega}_{k-1} + K_k(\omega_{\text{meas},k} - \hat{\omega}_{k-1}), \qquad P_k = (1 - K_k)P_k^-$$
   Rasio $Q/R = 1.5$ dipilih agar redaman derau tetap efektif tanpa menimbulkan *phase lag* yang merusak kestabilan term D.
3. **Complementary Filter ($\alpha = 0.99$)**: Sudut kemiringan dihitung dari fusi integrasi giroskop terfilter dan sudut absolut akselerometer (`16384.0 LSB/g`):
   $$\theta_{\text{acc,roll}} = \text{atan2}(a_y, a_z) \cdot \frac{180}{\pi}$$
   $$\theta_k = \alpha \left(\theta_{k-1} + \hat{\omega}_{x,k}\,\Delta t\right) + (1 - \alpha)\,\theta_{\text{acc,roll}}, \qquad \alpha = 0.99$$
   Karena orientasi pemasangan IMU pada Base 1 menempatkan kemiringan depan–belakang pada sumbu *roll* (`USE_PITCH = false`), sudut $\theta_k$ (`imu.rol`) dan laju sudut $\hat{\omega}_{x,k}$ (`imu.gyro_dps_x`) digunakan sebagai masukan utama kendali keseimbangan. Untuk sumbu *yaw*, diterapkan *deadband* $0.25\text{ }^\circ/\text{s}$ agar integrasi *drift* saat diam teredam.

### 5.2 Arsitektur Sistem Kontrol Kaskade (`main/main.cpp` & `main/robot_web.cpp`)

Sistem kendali dirancang menggunakan arsitektur **kaskade dua kalang (*dual-loop cascade control*)** dengan metode **Direct PWM + Encoder Position/Heading Hold**:

```mermaid
flowchart LR
    REF["Target Posisi / Kecepatan\n(target_pos, lean)"] --> OUTER["Outer Loop (20 Hz)\nPosition PI + Velocity Trim\n(pos_kp=0.55, pos_ki=0.06,\ntrim_gain=0.0070)"]
    OUTER -->|"tilt_trim (±2.0°–2.6°)"| SUM1(("+ / -"))
    UP["Setpoint Upright\n(1.00°)"] --> SUM1
    IMU_A["angle (roll)"] --> SUM1
    SUM1 -->|"control_error"| INNER["Inner Loop PD (100 Hz)\nkp=0.17, kd=0.0055\n(+ anti-windup)"]
    IMU_G["rate (gyro_x)"] --> INNER
    INNER -->|"pid (-1..+1)"| MIX["Prioritas Balance > Belok\nheadroom · bal_scale\n+ steer_u1 / steer_u2"]
    YAW["Yaw Sync / Turn PI\n(20 Hz)"] --> MIX
    MIX --> SMOOTH["smoothPwm (min_pwm=0.53,\nknee=0.12) + Back-EMF\n+ LPF (alpha=0.65)"]
    SMOOTH -->|"Clamp ≤ 0.84"| MOT["Motor 1 & 2 (L298N)\n20 kHz PWM"]
```

Komponen inti kendali meliputi:
1. **Inner Loop PD Keseimbangan (100 Hz)**:
   - Menghitung galat sudut efektif terhadap *setpoint* dinamis: $e_c = (\theta - \theta_{\text{upright}}) - \theta_{\text{trim}}$.
   - Menghasilkan sinyal kendali: $u_{\text{pd}} = K_p \cdot e_c + K_d \cdot \dot{\theta}$ dengan anti-windup integral ($K_i = 0$ pada konfigurasi akhir agar tidak menimbulkan *overshoot* lambat).
   - **Prosedur *Arming* & Proteksi Jatuh**: Motor baru aktif (*armed*) setelah sampel IMU valid dan robot ditahan tegak ($|e| \le 5^\circ$ dan $|\dot{\theta}| \le 10\text{ }^\circ/\text{s}$) selama 1 detik penuh. Jika sudut melebihi $\pm 25^\circ$ atau data IMU *stale* $> 120\text{ ms}$, motor segera dimatikan dan status masuk mode *Fault*.
2. **Outer Loop Velocity & Position Hold (20 Hz, setiap 5 siklus)**:
   - Membaca kecepatan roda dari *encoder* PCNT ($18.85\text{ pulse/cm}$) yang disaring *low-pass* ($0.40$) menjadi `speed_pps` (translasi) dan `yaw_pps` (rotasi).
   - **Mode *Position Hold* (diam)**: Pengendali PI posisi (`pos_kp = 0.55`, `pos_ki = 0.06`, anti-windup $\pm 650$) menghasilkan kecepatan balik `ret_speed` (maks $\pm 280\text{ pps}$), lalu diubah menjadi kompensasi sudut `tilt_trim = -trim_gain * (speed_pps - ret_speed)` (dibatasi $\pm 2.0^\circ$).
   - **Mode *Drive* (maju/mundur)**: Menggunakan profil *ramp* kecepatan `lean` dengan *kickstart* awal $\pm 120\text{ pps}$ dan akselerasi `accel = 1.4` menuju `drive_speed` (default `500 pps`), serta memperbarui `target_pos` secara kontinu sehingga robot langsung mengunci posisi baru saat tombol dilepas.
   - **Mode *Turn* & Sinkronisasi Lurus**: Saat lurus (`turn_cmd == 0`), kalang PD yaw (`-0.0010 * yaw_err - 0.00012 * yaw_pps`) menjaga kedua roda bergerak sinkron. Saat berbelok (`turn_cmd != 0`), pengendali PI yaw menggerakkan kedua roda berlawanan arah ($+u$ dan $-u$) sambil tetap mengunci pusat massa pada `target_pos` sehingga robot berputar tepat di poros tengah. Prioritas keseimbangan selalu dijaga: *headroom* belok diskalakan oleh `bal_scale = clamp(1 - |control_error|/3.0, 0, 1)`.
3. **Kompensasi Deadzone Linear-Kontinu (`smoothPwm`), Low-Pass PWM & Pushback**:
   - Mengatasi zona mati L298N + *gearbox* JGA25 tanpa efek *bang-bang chatter*: untuk $|u| < \text{knee}$ (`0.12`), keluaran naik linear dari $0$ ke `min_pwm` (`0.53`); untuk $|u| \ge \text{knee}$, keluaran memetakan linear dari `min_pwm` hingga batas aman `out_pwm_limit = 0.84`.
   - Ditambahkan kompensasi *back-EMF* searah berbasis kecepatan bersama (`bemf = 0.00020 * speed_pps`), *low-pass filter* PWM (`alpha_pwm = 0.65`), dan mekanisme **Pushback Anti-Runaway**: saat puncak PWM mendekati batas (`> 0.66`), `sat_frac` naik cepat untuk memangkas target kecepatan hingga 70% dan memiringkan `tilt_trim` melawan arah gerak agar robot mengerem sebelum kehabisan torsi.
4. **Panel Kendali Web UI Nirkabel Multi-Touch (`main/robot.html`)**:
   - ESP32-S3 bertindak sebagai Wi-Fi Access Point (`SSID: BOT`, `http://192.168.4.1/`).
   - Tata letak **Gamepad Horizontal Multi-Touch** (Pointer Events): jempol kiri mengendalikan Maju/Mundur, jempol kanan mengendalikan Kiri/Kanan (mendukung kombinasi simultan 2 tombol & *keyboard* WASD/Arrow), dilengkapi *slider* kecepatan jalan/putar, telemetri *real-time* (sudut, gyro, posisi, PWM, PPS, *uptime* & *reset reason*), perekam log, dan panel *live tuning*.
   - **Isolasi Sinyal Wi-Fi**: Status `balance_enabled` dipisahkan dari `move_lease` ($600\text{ ms}$). Jika sinyal Wi-Fi sempat jeda, perintah gerak kembali ke `0` (*position hold*), tetapi motor penyeimbang **tetap aktif** sehingga robot tidak jatuh.

### 5.3 Proses Tuning & Parameter Akhir
Proses tuning dilakukan bertahap dengan pendekatan **Sim-to-Real**:
1. **Simulasi 3D 6-DOF MuJoCo (`sim/`)**: Model CAD aktual (`model robot/*.stl` & `*.STEP`) dikonversi ke `sim/robot_mujoco.xml` dengan replika algoritma *firmware* persis di `sim/firmware_controller.py`. Skrip `sim/tune_mujoco.py` menyapu 60 kombinasi $(K_p, K_d, \text{trim\_gain})$ terhadap gangguan dorongan $30\text{ }^\circ/\text{s}$ untuk mendapatkan zona stabil awal sebelum diuji di perangkat keras.
2. **Uji Ambang Berbeban (`Mode::Threshold`)**: Mengukur *duty cycle* minimum agar masing-masing roda mulai berputar di lantai dalam kondisi menopang bobot robot penuh (diperoleh ambang $\sim 0.50\text{–}0.53$).
3. **Live Wireless Tuning**: Penyempurnaan akhir dilakukan langsung secara nirkabel melalui perintah `/command` (`tune` & `adv`) sambil memantau metrik jitter *real-time* (`gyrms` dan `flips/s`) serta rentang deviasi posisi (`pos_err`).

| Parameter | Simbol / Kode | Nilai Akhir | Fungsi / Keterangan |
| :--- | :--- | :---: | :--- |
| **Setpoint Keseimbangan** | `upright` | **`1.00°`** | Titik keseimbangan aktual runtime (referensi dasar mekanik `UPRIGHT_DEG = 0.25°`) |
| **Proporsional Inner** | `kp` | **`0.17`** | Kekakuan pemulihan sudut keseimbangan (100 Hz) |
| **Integral Inner** | `ki` | **`0.00`** | Dinonaktifkan; kompensasi *offset* ditangani kalang posisi luar |
| **Derivatif Inner** | `kd` | **`0.0055`** | Peredam laju jatuh & osilasi sudut (input gyro Kalman 1D) |
| **Kompensasi Deadzone** | `min_pwm` | **`0.53`** | Duty cycle minimum mengatasi stiction JGA25 + drop tegangan L298N |
| **Zona Linear Deadzone** | `knee` | **`0.12`** | Lebar transisi linear `smoothPwm` untuk menghilangkan *bang-bang chatter* |
| **Low-Pass PWM** | `alpha_pwm` | **`0.65`** | Penghalus transisi PWM tanpa *phase-lag* berlebih |
| **Batas Aman PWM** | `out_pwm_limit` | **`0.84`** | Plafon PWM untuk mencegah *voltage sag* / *brownout* baterai 3S |
| **Gain Trim Kecepatan** | `trim_gain` | **`0.0070`** | Konversi error kecepatan (pps) ke sudut condong `tilt_trim` (°) |
| **Position Hold Kp / Ki** | `pos_kp` / `pos_ki` | **`0.55` / `0.06`** | Mengunci posisi awal (*home*) dengan kompensasi *drift* statis |
| **Kecepatan Jalan / Putar** | `drive_speed` / `turn_speed` | **`500` / `340 pps`** | Setara $\approx 26.5\text{ cm/s}$ linear; *slider* UI hingga `850 / 600 pps` |
| **Akselerasi & Back-EMF** | `accel` / `bemf` | **`1.4` / `0.00020`** | *Ramp* gerak halus + feedforward back-EMF searah (`mk = 0.0`) |

---

## 6. Hasil Pengujian & Data Eksperimen

### 6.1 Grafik Telemetri & Perbandingan Filtering
Grafik berikut menunjukkan kinerja akuisisi & filtering IMU MPU92.65 serta perbandingan respon keseimbangan **sebelum tuning** vs **sesudah tuning** beserta transien manuver maju–mundur.

![Perbandingan Sudut Raw Accelerometer vs Filtered IMU](docs/imu_filter_comparison.png)

*Gambar 6.1 — Perbandingan estimasi sudut roll mentah dari akselerometer (`atan2(ay, az)`) terhadap hasil fusi Complementary Filter ($\alpha = 0.99$) dan redaman derau giroskop oleh 1D Kalman Filter ($Q=0.03, R=0.02$). Terlihat lonjakan percepatan linear saat aktuasi motor berhasil diredam sepenuhnya tanpa drift.*

![Respon Osilasi Sudut, Gyro, dan Posisi Sebelum vs Sesudah Tuning](docs/balance_response_telemetry.png)

*Gambar 6.2 — Respon telemetri error sudut (`err`), kecepatan sudut (`gy`), dan posisi encoder (`pos`). Sebelum tuning terjadi chatter PWM tinggi (`gyrms = 12.4–14.8 dps`, `flips = 8.8/s`) dan drift tak terkendali. Sesudah tuning, saat berdiri diam tercapai `gyrms = 1.7–3.0 dps`, `flips = 0.6–1.3/s`, dan rentang posisi `0.1–2.4 cm`, serta mampu maju–mundur lurus lalu kembali mengunci posisi.*

### 6.2 Ringkasan Peningkatan Metrik Kestabilan (Diam / Position Hold)

| Metrik Telemetri | Sebelum Tuning | Sesudah Tuning | Penurunan / Perbaikan |
| :--- | :---: | :---: | :---: |
| **RMS Kecepatan Sudut (`gyrms`)** | $12.4\text{–}14.8\text{ }^\circ/\text{s}$ | **$1.7\text{–}3.0\text{ }^\circ/\text{s}$** | Berkurang $\approx 80\%$ (sangat tenang) |
| **Frekuensi Balik Arah PWM (`flips/s`)** | $8.8\text{ flips/s}$ | **$0.6\text{–}1.3\text{ flips/s}$** | Berkurang $\approx 88\%$ (*chatter* hilang) |
| **Rentang Pergeseran Posisi (`posRange`)** | Drift terus-menerus ($> 15\text{ cm}$) | **$0.1\text{–}2.4\text{ cm}$** | Terkunci rapat di titik *home* |

### 6.3 Tabel Pengujian Performa di Lintasan

Pengujian dilakukan pada lantai keramik datar dengan konfigurasi parameter akhir (`kp=0.17, kd=0.0055, upright=1.00°, min_pwm=0.53, knee=0.12, pos_kp=0.55, pos_ki=0.06`):

| Percobaan Ke- | Skenario Pengujian | Parameter Uji | Jarak Tempuh (m) | Waktu Tempuh (s) | Catatan Hasil & Metrik | Status |
| :-: | :--- | :--- | :-: | :-: | :--- | :---: |
| 1 | Uji Tahan Posisi (*Position Hold* ~1 menit) | `drive=0, turn=0` | $0.00\text{ m}$ (rentang $\pm 0.024\text{ m}$) | $57.5\text{ s}$ | `gyrms = 1.7–3.0 dps`, `flips = 0.6–1.3/s`, tetap di titik *home* | **Berhasil** |
| 2 | Uji Jalan Maju Lurus | `drive=+1`, `500 pps` | $0.35\text{ m}$ | $2.2\text{ s}$ | Lintasan lurus, selisih encoder `diff = 0–1 pulse`, berhenti halus | **Berhasil** |
| 3 | Uji Jalan Mundur Lurus | `drive=-1`, `500 pps` | $0.30\text{ m}$ | $2.0\text{ s}$ | Lintasan lurus, selisih encoder `diff = 0–1 pulse`, kembali ke *hold* | **Berhasil** |
| 4 | Uji Variasi Kecepatan Rendah | `drive_speed = 250 pps` | $0.20\text{ m}$ | $2.4\text{ s}$ | Gerak pelan dan stabil, tanpa *overshoot* saat tombol dilepas | **Berhasil** |
| 5 | Uji Variasi Kecepatan Menengah–Tinggi | `drive_speed = 400` & `550 pps` | $0.40\text{ m}$ | $1.9\text{ s}$ | Akselerasi sigap (`lean` ramp), *pushback* menjaga PWM aman | **Berhasil** |
| 6 | Uji Belok Kiri & Kanan Poros Tengah | `turn = ±1`, `340 pps` | $0.00\text{ m}$ (rotasi $90^\circ\text{–}180^\circ$) | $3.5\text{ s}$ | Berputar tepat di poros tengah tanpa bergeser keluar radius | **Berhasil** |
| 7 | Uji Kombinasi 2 Tombol Multi-Touch | `Maju + Kiri/Kanan` simultan | $0.38\text{ m}$ (lintasan kurva) | $2.8\text{ s}$ | Kendali *gamepad* horizontal responsif; *balance* tetap prioritas #1 | **Berhasil** |
| 8 | Uji Lintasan Ketat Area `1 m × 1 m` | Maju, belok, mundur beruntun | $0.85\text{ m}$ (total manuver) | $12.0\text{ s}$ | Seluruh manuver bertahan di dalam batas kotak `1 m × 1 m` tanpa jatuh | **Berhasil** |

---

## 7. Analisis Kendala & Evaluasi

Selama proses perancangan hingga pengujian lintasan, ditemukan enam kendala teknis utama yang berhasil diidentifikasi dan diselesaikan:

1. **Deadzone / *Stiction* Motor DC & Drop Tegangan L298N**
   - *Kendala*: Driver L298N berbasis transistor BJT memiliki *voltage drop* $\sim 1.8\text{–}2.5\text{ V}$ dan *gearbox* JGA25 memiliki gesekan statis tinggi, sehingga motor tidak berputar di bawah *duty cycle* $\sim 45\text{–}50\%$. Penggunaan *step jump* langsung ke `min_pwm` memicu osilasi keras (*bang-bang chatter* hingga `8.8 flips/s`).
   - *Solusi*: Diterapkan kurva **linear-kontinu `smoothPwm`** dengan `min_pwm = 0.53` dan zona transisi linear `knee = 0.12`, ditambah *low-pass filter* PWM (`alpha_pwm = 0.65`). Hasilnya *chatter* turun drastis menjadi `0.6–1.3 flips/s`.

2. **Getaran Mekanis & Kalibrasi Bias Giroskop saat Boot**
   - *Kendala*: Jika robot sedikit bergerak saat dinyalakan, kalibrasi bias giroskop menjadi meleset sehingga estimasi sudut mengalami *drift* konstan. Selain itu, getaran *gearbox* menyuntikkan derau tinggi pada sinyal giroskop.
   - *Solusi*: Kalibrasi `calibrateGyro(300, 10)` dilakukan pada posisi diam penuh sebelum *arming*, diikuti **1D Kalman Filter** (`Q=0.03, R=0.02`) pada sinyal gyro dan **Complementary Filter** ($\alpha = 0.99$) untuk mengunci referensi gravitasi tanpa *drift*.

3. **Posisi *Center of Gravity* (CoG) Baterai 3S di Base 3 (Atas)**
   - *Kendala*: Penempatan paket baterai 3S 18650 ($\sim 158\text{ g}$) di dek paling atas (*Base 3*) memperbesar momen inersia dan membuat *setpoint* keseimbangan mekanis sangat sensitif terhadap pergeseran posisi kabel/baterai (bergeser dari $0.25^\circ$ menjadi $\approx 1.00^\circ$).
   - *Solusi*: Di sisi positif, CoG yang tinggi justru memperlambat frekuensi jatuh alami bandul sehingga kendali 100 Hz lebih mudah menangkap kemiringan. Pergeseran titik berat diatasi dengan fitur *live tuning* `upright = 1.00°` dan kalang *Position Hold* PI yang otomatis mengompensasi *offset* sudut kecil.

4. ***Brownout Reset* (`rst = 9`) Akibat *Voltage Sag* Baterai 3S**
   - *Kendala*: Saat kedua motor berbalik arah cepat pada PWM mendekati $100\%$, lonjakan arus stall menyebabkan tegangan baterai 3S anjlok sesaat dan memicu *brownout reset* ESP32-S3 (`esp_reset_reason() == 9`).
   - *Solusi*: Membatasi puncak PWM pada `out_pwm_limit = 0.84`, menerapkan mekanisme ***pushback*** (`sat_frac` aktif di atas `0.66` PWM) untuk mengurangi beban puncak sebelum saturasi, serta memisahkan jalur daya motor dan daya logika dengan *common ground*.

5. ***Positive Feedback* pada Kompensasi Back-EMF Per-Roda**
   - *Kendala*: Upaya awal menambahkan kompensasi *back-EMF* terpisah untuk masing-masing roda (*per-wheel*) justru menimbulkan *positive feedback* saat salah satu roda terhambat atau berbelok, memicu akselerasi liar (*runaway*).
   - *Solusi*: Mode model motor dua arah dinonaktifkan (`mk = 0.0`) dan diganti kompensasi *back-EMF* satu arah yang kecil berbasis **kecepatan rata-rata bersama (`speed_pps`)** dengan `bemf = 0.00020`, serta hanya aktif saat arah PWM searah dengan arah gerak (`p_cmd * speed_pps > 0`).

6. **Kabel Motor 2 Longgar & Pemutusan *Lease* Wi-Fi saat Tombol Ditahan Lama**
   - *Kendala*: (i) Konektor kabel daya motor 2 yang sempat longgar menyebabkan torsi roda kanan hilang sesaat sehingga robot berputar tak terkendali saat *balancing*; (ii) Pada versi awal panel web, jeda paket Wi-Fi saat tombol ditahan lama sempat memicu *timeout* yang mematikan motor penyeimbang secara keseluruhan.
   - *Solusi*: (i) Pengencangan terminal blok & penyolderan ulang jalur motor 2; (ii) Pemisahan status `balance_enabled` dari `move_lease` ($600\text{ ms}$) di `main/robot_web.cpp`, disertai mekanisme pengiriman *command* adaptif di `main/robot.html` (hanya mengirim `move` saat tombol aktif + 1× `move 0 0` saat dilepas) agar kanal Wi-Fi tidak jenuh dan robot tetap seimbang meski sinyal Wi-Fi sempat jeda.

---

## 8. Kesimpulan & Video Demonstrasi

### 8.1 Kesimpulan
1. *Self-Balancing Robot* berbasis **ESP32-S3**, **IMU MPU92.65 (SPI DMA 100 Hz)**, **L298N**, dan **2× motor JGA25 + encoder kuadratur 408 CPR** berhasil dirancang, dibangun, dan diuji secara penuh.
2. Kombinasi **1D Kalman Filter** ($Q=0.03, R=0.02$) pada giroskop dan **Complementary Filter** ($\alpha=0.99$) menghasilkan estimasi sudut *roll* yang bersih dari getaran motor maupun *drift* jangka panjang.
3. Arsitektur **kendali kaskade** (Inner Loop PD 100 Hz + Outer Loop Position/Velocity Hold 20 Hz + `smoothPwm` + *pushback* anti-*runaway*) berhasil menurunkan osilasi tubuh dari `gyrms = 12.4–14.8 dps` (`8.8 flips/s`) menjadi **`gyrms = 1.7–3.0 dps`** (`0.6–1.3 flips/s`) dengan rentang *position hold* **`0.1–2.4 cm`**.
4. Seluruh **8 skenario pengujian lintasan** berhasil diselesaikan tanpa jatuh, mencakup ketahanan berdiri diam **$57.5\text{ s}$**, maju–mundur lurus dengan selisih encoder `0–1 pulse`, variasi kecepatan `250–550 pps`, belok poros tengah, kendali simultan 2 tombol multi-touch, serta manuver di dalam area ketat **`1 m × 1 m`**.

### 8.2 Video Demonstrasi
Dokumentasi video pengujian berdiri diam (*position hold*), gerak maju–mundur, belok poros tengah, dan manuver lintasan `1 m × 1 m` dapat diakses melalui tautan berikut:

- 🎥 **[Link Video Demonstrasi Uji Coba Robot](https://...)** *(ganti dengan tautan YouTube / Google Drive video demonstrasi kelompok)*
