# Self-Balancing Robot

## 1. Judul dan identitas kelompok

| Keterangan | Isi |
| --- | --- |
| Judul proyek | Self-Balancing Robot |
| Nomor kelompok | 18 |
| Mata kuliah | Final Project Sistem Tertanam (Embedded Systems) |

| No. | Nama lengkap | NRP |
| --- | --- | --- |
| 1 | Muhammad Sayyid Tsabit | 5024241013 |
| 2 | Faruq Awliya Labiib | 5024241020 |
| 3 | Dharon Yusuf Fuadi | 5024241043 |

`[TODO: Tambahkan foto robot terakit di sini -> ![Foto Robot](docs/robot_photo.jpg)]`

## 2. Latar belakang dan tujuan

Robot beroda dua bekerja seperti bandul terbalik (inverted pendulum) di atas poros roda yang dapat bergerak. Pusat massa bodi berada di atas garis poros roda (`L_COM = 0.064 m`, massa bodi `0.55 kg`), sehingga gravitasi menarik sasis jatuh ke lantai begitu sudut kemiringan menyimpang dari vertikal. Untuk tetap tegak, kedua roda harus memberi torsi yang mempercepat poros ke arah jatuhnya bodi. Gerak maju dimulai dengan mencondongkan bodi ke depan, menyamakan laju roda terhadap target kecepatan, lalu mencondongkan bodi ke belakang saat pengereman.

Kami membangun robot berpenggerak dua roda diferensial dengan mikrokontroler ESP32-S3-DevKitC-1 (N16R8), IMU DFRobot Gravity BMI160, dua motor DC bergearbox JGA25-370 dengan Hall encoder, driver dual H-bridge TB6612FNG, dan pemantau tegangan INA226 yang disuplai baterai 3S 18650.

Target proyek berdasarkan spesifikasi tugas akhir:

- Menjaga keseimbangan tegak di atas dua roda tanpa penyangga eksternal selama pengujian.
- Membaca orientasi bodi dan putaran roda pada perangkat keras robot, lalu menghitung kendali keseimbangan dan arah pada ESP32-S3.
- Bergerak maju, mundur, dan berbelok lewat kendali jarak jauh nirkabel tanpa jatuh (firmware membatasi kecepatan linear `0.25 m/s` dan laju yaw `1.50 rad/s`).
- Memenuhi batasan spesifikasi wajib: dua roda diferensial, sensor IMU, catu daya baterai, kendali jarak jauh (browser ponsel didukung), lebar maksimum `20 cm`, dan tinggi maksimum `30 cm`.
- Menempuh lintasan Bunker challenge dari garis start melewati checkpoint 1, 2, dan 3 (`[TODO: isi jarak lintasan dan target waktu tempuh]`).

## 3. Spesifikasi hardware dan Bill of Materials (BOM)

### Spesifikasi mekanik dan elektrik

| Parameter | Nilai | Sumber / catatan |
| --- | --- | --- |
| Mikrokontroler | ESP32-S3-DevKitC-1 (N16R8), dual-core 240 MHz | `platformio.ini`, partisi app 3 MB |
| Sistem penggerak | 2 roda diferensial | 2x JGA25-370, 12 V, 130 RPM, gearbox 1:46.8 |
| Encoder | Hall quadrature 4x | 11 PPR x 4 x 46.8 = `2059.2 CPR` per roda |
| Motor driver | TB6612FNG dual H-bridge | LEDC PWM 25 kHz, resolusi 10-bit |
| Sensor IMU | DFRobot Gravity BMI160 (SEN0250) | I2C1 400 kHz, ODR 800 Hz, alamat `0x69` |
| Pemantau baterai | INA226 | I2C0 400 kHz, polling 20 Hz, alamat `0x40` |
| Sumber daya | Baterai Li-ion 3S 18650 + BMS 3S 20A | Batas cutoff `9.9 V` (3.3 V/sel) hingga `12.6 V` penuh |
| Roda | Diameter 65 mm, lebar 26 mm | `R_WHEEL = 0.0325 m`, massa `0.035 kg` per roda |
| Dimensi sasis (CAD) | `149.1 mm` (L) x `97.2 mm` (P) x `132.8 mm` (T) | PLA cetak 3D, susunan 3 tingkat |
| Dimensi luar terakit | `[TODO: ukur lebar cm x tinggi cm aktual]` | Jarak pusat roda di model: `180 mm` |
| Massa bodi model | `0.55 kg` (tanpa roda) | `L_COM = 0.064 m`, `I_BODY = 0.0020 kg*m^2` |
| Remote control | Wi-Fi SoftAP WebSocket gamepad | SSID `BalanceBot`, alamat `http://192.168.4.1` |

### Bill of Materials (BOM)

| No. | Komponen | Jumlah | Harga satuan | Subtotal |
| --- | --- | --- | --- | --- |
| 1 | JGA25-370 + Encoder | 2 | Rp120,000 | Rp240,000 |
| 2 | ESP32-S3 | 1 | Rp120,000 | Rp120,000 |
| 3 | BMI160 | 1 | Rp210,000 | Rp210,000 |
| 4 | TB6612FNG | 1 | Rp35,000 | Rp35,000 |
| 5 | Baterai 18650 | 3 | Rp60,000 | Rp180,000 |
| 6 | BMS 3S 20A | 1 | Rp9,900 | Rp9,900 |
| 7 | Charger IP2326 | 1 | Rp19,000 | Rp19,000 |
| 8 | PCB matrix 7x9 | 1 | Rp10,000 | Rp10,000 |
| 9 | Timah solder | 1 | Rp30,000 | Rp30,000 |
| 10 | Kabel jumper Female-to-Male | 1 | Rp13,000 | Rp13,000 |
| 11 | Kabel AWG | 1 | Rp15,000 | Rp15,000 |
| 12 | Holder baterai | 1 | Rp9,000 | Rp9,000 |
| 13 | INA226 | 1 | Rp21,000 | Rp21,000 |
| 14 | Roda RC 65 mm | 2 | Rp27,000 | Rp54,000 |
| 15 | Shaft extender | 2 | Rp16,000 | Rp32,000 |
| 16 | 3D Print Chassis (gram) | 120 | Rp440 | Rp52,800 |
| 17 | Switch | 1 | Rp1,000 | Rp1,000 |
| | Total biaya riil | | | Rp1,051,700 |

## 4. Arsitektur sistem dan wiring diagram

### 4a. Blok diagram sistem

![Blok diagram sistem kendali](assets/control_block_diagram.png)

Firmware membagi tugas ke kedua inti ESP32-S3 agar lalu lintas jaringan tidak menghambat pembaruan motor:

- Core 1 (`controlTask`, prioritas `configMAX_PRIORITIES - 4`) melayani interupsi data-ready `INT1` BMI160 pada 800 Hz, menjalankan filter biquad Butterworth dan Attitude Kalman Filter 3-state pada 800 Hz, lalu melakukan desimasi 2:1 ke 400 Hz untuk pembacaan encoder PCNT, pembaruan Velocity dan Yaw Kalman Filter, kendali keseimbangan LQI 5-state, kendali yaw, dan keluaran PWM TB6612FNG.
- Core 0 menjalankan server HTTP/WebSocket Wi-Fi SoftAP (`BalanceBot`, `192.168.4.1`, modem sleep nonaktif, `TCP_NODELAY` aktif) dan task `loop()` Arduino. Task ini mengambil perintah gamepad pada 100 Hz, membaca tegangan baterai INA226 pada 20 Hz, dan mengirim telemetri serial serta WebSocket pada 20 Hz.
- Kedua inti bertukar struct `ControlCmd` dan `Telemetry` dengan proteksi spinlock (`portMUX_TYPE`). Core 1 memegang bus I2C1 dan Core 0 memegang bus I2C0.

### 4b. Skematik rangkaian dan tabel pinout

![Skematik rangkaian perangkat keras](assets/wiring_schematic.png)

#### Skema power management (pemisahan daya motor dan daya logika)

Arus dari paket baterai 3S 18650 (`9.9-12.6 V`) melewati sakelar utama (`SW1`) dan resistor shunt sisi tinggi INA226 (`IN+/VBS` ke `IN-`). Setelah shunt, rel `+12V_BUS` bercabang ke dua jalur:

1. Jalur daya motor (`+12V_MOTOR`): masuk ke pin `VM` TB6612FNG dengan kapasitor elektrolitik `470 uF / 25 V` (`C1`) di antara `VM` dan `GND` untuk meredam lonjakan arus PWM 25 kHz.
2. Jalur daya logika (`+5V_REG` -> `+3.3V`): konverter buck 5 V (`>= 2 A`) menurunkan `+12V_BUS` menjadi `5.0 V` untuk pin `5V (VIN)` ESP32-S3. Regulator 3.3 V pada papan ESP32-S3 kemudian menyuplai pin `+` BMI160, `VCC` INA226, `VCC` TB6612FNG, dan kedua sensor Hall encoder.

Penyuplaian DFRobot Gravity BMI160 dari rel `3.3 V` menjaga pull-up level-shifter I2C tetap pada `3.3 V` sehingga pin ESP32-S3 aman dari tegangan 5 V. Semua jalur balik ground (negatif baterai, `GND` buck, `GND` ESP32-S3, `GND/PGND` TB6612FNG, `GND` INA226, `-` BMI160, dan `GND` encoder) bertemu pada satu titik star ground.

#### Tabel pinout lengkap (14 GPIO)

| Subsistem | Pin modul | GPIO / Rel ESP32-S3 | Bus / catatan |
| --- | --- | --- | --- |
| BMI160 IMU (`0x69`) | `+` / `-` | `3.3V` / `GND` | Jangan disuplai 5 V |
| BMI160 IMU (`0x69`) | `D` (SDA) | `GPIO 11` | I2C1 khusus (`Wire1`), 400 kHz |
| BMI160 IMU (`0x69`) | `C` (SCL) | `GPIO 12` | I2C1 khusus (`Wire1`), 400 kHz |
| BMI160 IMU (`0x69`) | `INT1` | `GPIO 9` | DRDY push-pull active-high 800 Hz |
| INA226 (`0x40`) | `VCC` / `GND` | `3.3V` / `GND` | `A0 = A1 = GND` |
| INA226 (`0x40`) | `SDA` | `GPIO 41` | I2C0 (`Wire`), 400 kHz, polling 20 Hz |
| INA226 (`0x40`) | `SCL` | `GPIO 42` | I2C0 (`Wire`), 400 kHz, polling 20 Hz |
| TB6612FNG | `VM` / `VCC` / `GND` | `+12V_MOTOR` / `3.3V` / `GND` | Kapasitor `470 uF 25 V` di `VM-GND` |
| TB6612FNG Kiri (A) | `PWMA` | `GPIO 4` | LEDC 25 kHz, 10-bit (`0-1023`) |
| TB6612FNG Kiri (A) | `AIN1` / `AIN2` | `GPIO 5` / `GPIO 6` | `MOTOR_L.sign = +1`, `AO1/AO2` -> M1 |
| TB6612FNG Kanan (B) | `PWMB` | `GPIO 7` | LEDC 25 kHz, 10-bit (`0-1023`) |
| TB6612FNG Kanan (B) | `BIN1` / `BIN2` | `GPIO 15` / `GPIO 16` | `MOTOR_R.sign = -1`, `BO1/BO2` -> M2 |
| TB6612FNG Enable | `STBY` | `GPIO 17` | LOW saat boot dan saat failsafe aktif |
| Encoder Kiri | `VCC` / `GND` | `3.3V` / `GND` | Keluaran Hall open-collector |
| Encoder Kiri | `CH_A` / `CH_B` | `GPIO 18` / `GPIO 21` | PCNT 4x, pull-up internal aktif, tanda `+1` |
| Encoder Kanan | `VCC` / `GND` | `3.3V` / `GND` | Keluaran Hall open-collector |
| Encoder Kanan | `CH_A` / `CH_B` | `GPIO 38` / `GPIO 39` | PCNT 4x, pull-up internal aktif, tanda `-1` |

## 5. Implementasi metode (inti teknis)

### 5a. Data akuisisi dan filtering

#### Sampling IMU 800 Hz berbasis interupsi

BMI160 berjalan pada output data rate 800 Hz untuk akselerometer (`±2g`, OSR4) dan giroskop (`±500 dps`, OSR2) pada bus I2C1 (`400 kHz`, timeout 2 ms). Setiap sampel baru menaikkan pin `INT1` (`GPIO 9`), lalu `imuDrdyISR()` membangunkan `controlTask` lewat `vTaskNotifyGiveFromISR()`. Kami memasang sensor menghadap ke atas dengan rotasi 180 derajat pada sumbu `+Z`, sehingga `readFilteredIMU()` mengalikan `accX` dan `gyroY` dengan `IMU_XY_SIGN = -1.0f` dan membiarkan `accZ` serta `gyroZ` apa adanya. Rutin pembacaan menolak paket I2C yang seluruh nilainya nol sebagai gangguan bus.

#### Kalibrasi saat startup

Sebelum mengaktifkan motor, `calibrateIMU()` mengambil 800 sampel pada 800 Hz, membuang 100 sampel awal untuk mengisi delay line filter, lalu merata-ratakan 700 sampel sisanya sebagai nilai awal bias giroskop pitch, bias giroskop yaw, dan sudut awal. Jika rentang puncak-ke-puncak giroskop melebihi `0.15 rad/s` (`8.6 deg/s`), kalibrasi mengulang hingga 5 kali agar getaran saat menyalakan robot tidak merusak estimasi bias.

#### Filter lolos rendah Butterworth biquad

Empat filter biquad Butterworth orde-2 Direct-Form II (`Q = 0.7071`) dari `esp-dsp` meredam derau gearbox dan PWM pada 800 Hz: cutoff `45 Hz` pada `accX` dan `accZ`, serta cutoff `80 Hz` pada `gyrP` (laju pitch) dan `gyrY` (laju yaw).

#### Attitude Kalman Filter 3-state (800 Hz)

`AttitudeKalman` mengestimasi vektor keadaan `x = [pitch, gyro_bias, gyro_z_to_y_leak]`. Kemiringan roll pemasangan dan ketidaksejajaran sumbu sensor membocorkan laju yaw ke giroskop pitch saat berbelok, sehingga belok kiri mempercepat robot sementara belok kanan memperlambatnya. State ketiga `leak` (nilai awal `-0.013`, dibatasi `±0.15`) belajar daring dari inovasi sudut akselerometer saat robot seimbang tegak (`|theta| < 0.25 rad` dan `accZ > 0.80 g`).

Agar percepatan linear roda tidak memiringkan pembacaan gravitasi akselerometer, filter mengurangi `accX` dan `accZ` dengan percepatan poros `aAxle` dari encoder (dibatasi `±12 m/s^2`) sebelum menghitung `atan2f(-axGrav, azGrav)`, lalu menaikkan variansi pengukuran menjadi `R = 0.08 + 18.0 * (aUse^2 + accMagErr^2)` saat percepatan keras atau dorongan. Pembaruan kovarians memakai bentuk Joseph.

#### Encoder PCNT 400 Hz dan Velocity Kalman Filter

Pada 400 Hz (desimasi 2:1 dari interupsi IMU), `controlTask` membaca dan mengosongkan dua unit PCNT perangkat keras ESP32-S3 dalam mode quadrature 4x dengan filter glitch `1000 ns` (`2059.2 CPR`, `METERS_PER_TICK = 9.917e-5 m/tick`). Karena sasis miring relatif terhadap poros roda, pembacaan roda saja mencampurkan sudut pitch ke perpindahan. Firmware mengembalikan posisi poros dunia lewat `pos = encPos + R_WHEEL * theta` dan memasukkannya ke `VelocityKalman` (`[pos, vel]`, `Q_pos = 1e-6`, `Q_vel = 5e-2`, `R_pos = 1e-5`) untuk memperoleh kecepatan poros `vel` tanpa lonjakan turunan numerik.

#### Yaw Kalman Filter 2-state (prediksi 800 Hz, jangkar 400 Hz)

`YawKalman` mengestimasi `[yawAngle, yawGyroBias]` dengan mengintegrasikan `gyroZ - bias` pada 800 Hz. Saat robot menahan posisi diam tenang (`|vel| < 0.12 m/s`, `|aAxle| < 2.5 m/s^2`, perintah yaw nol, tanpa dorongan keras), filter menjangkarkan sudut hadap pada 400 Hz ke selisih kumulatif tick encoder roda kiri dan kanan (`dTicksYaw * YAW_RAD_PER_TICK_DIFF`). Jangkar ini menghentikan pergeseran yaw saat diam dan mengikuti perubahan bias giroskop sumbu Z akibat suhu.

#### Pemantauan tegangan baterai 20 Hz

INA226 bekerja pada mode pengukuran tegangan bus kontinu dengan rata-rata 16 sampel (waktu konversi `1100 us`) di bus I2C0. Core 0 membacanya pada 20 Hz, menghaluskan nilai lewat `vBatt = 0.8 * vBatt + 0.2 * vMeas`, lalu meneruskan `vBatt` ke konverter tegangan-ke-PWM.

### 5b. Sistem kontrol

#### Solver LQI 5-state DARE saat boot

Saat boot, `computeLQI_ESPDSP()` menyusun model ruang keadaan kontinu 5-state `x = [pos, vel, theta, thetaDot, int_pos]` dari parameter fisik robot (`M_BODY = 0.55 kg`, `M_WHEEL = 0.035 kg`, `R_WHEEL = 0.0325 m`, `L_COM = 0.064 m`, `I_BODY = 0.0020 kg*m^2`, `I_ROTOR_REFL = 5.0e-5 kg*m^2`, `R_MOTOR = 16.0 Ohm`, `KT_MOTOR = 0.88 V/(rad/s)`). Solver menerapkan decoupling back-EMF parsial (`EMF_COMP_FRAC = 0.65`), mendiskretisasi ke `TS_CTRL = 2.5 ms` lewat ekspansi Taylor ZOH orde-4, menyelesaikan Discrete Algebraic Riccati Equation dengan `esp-dsp` (`dspm_mult_f32`, `dsps_dotprod_f32`), dan menggabungkan suku back-EMF ke dalam vektor gain `K_lqi`.

Hukum kendali keseimbangan 400 Hz menghitung:

```text
uBal = (KT_MOTOR / R_WHEEL) * (vRef + (velErrRaw - velErrFb)) - K_lqi · err
```

dengan `err = [posWeight * posErr, velErrFb, theta, thetaDot, posWeight * posInt]`.

#### Prioritas kemiringan, pembangkit referensi gerak, dan anti-windup

- Di atas kemiringan `0.14 rad` (`8 deg`), `tiltPosWeight` turun sebanding sudut dari `1.0` menuju `0.0` pada `0.38 rad` (`22 deg`), melepaskan tahanan posisi lantai agar robot dapat melangkah menahan dorongan kuat.
- `velErrFb` dibatasi pada `±0.20 m/s` sambil mempertahankan suku back-EMF penuh agar dorongan keras tidak memicu torsi pengereman berlebih yang menjungkirkan sasis ke belakang.
- Selama bergerak (`|vRef| > 0.005 m/s`, ramp akselerasi `0.50 m/s^2`), `pRef` mengikuti `pos` agar pelacakan kecepatan tidak melawan jangkar posisi. Saat tuas dilepas, jendela berhenti (`<= 0.30 s`) membiarkan robot mengerem lalu mengunci `pRef` begitu kecepatan turun di bawah `0.025 m/s` atau ada dorongan yang menaikkan laju lebih dari `0.03 m/s`.
- `posInt` (dibatasi `±3.5 m*s`) mengintegrasikan galat posisi di sekitar diam (`|vel| < 0.035 m/s`, perintah yaw nol, tegangan tidak jenuh) untuk menambal offset CoM atau kemiringan lantai. Selama berjalan atau berbelok, `posInt` meluruh (`* 0.996` per siklus 400 Hz) agar trim kemiringan arah lama tidak tersisa.

#### Kontroler yaw dua mode

Tegangan yaw `uYaw` memakai sisa ruang tegangan setelah keseimbangan (`min(3.50 V, max(0, vBatt - |uBal|))`), sehingga belokan tidak mengurangi prioritas keseimbangan pitch:

- Belok aktif (`|cmd.yaw| >= 1e-4 rad/s`): feedforward back-EMF `(KT * HALF_TRACK / R_WHEEL) * cmd.yaw` ditambah PI laju putar (`KP_YAW_RATE = 1.40`, `KI_YAW_RATE = 3.50`).
- Kunci arah (`cmd.yaw == 0`): mengunci `yawRef` pada sudut saat belokan berhenti dan menjalankan PID sudut hadap (`KP_YAW_HOLD = 4.00`, `KI_YAW_HOLD = 3.50`, `KD_YAW_HOLD = 0.45`) untuk mengimbangi perbedaan motor kiri dan kanan saat jalan lurus.

#### PWM terkompensasi tegangan dan ramp deadband

`driveMotor()` mengubah `uL = uBal - uYaw` dan `uR = uBal + uYaw` menjadi duty cycle PWM 25 kHz 10-bit dengan membagi terhadap tegangan aktual `vBatt`. Ramp gesekan menambahkan bias hingga `DEADBAND_DUTY = 0.015` pada rentang `U_DEADBAND_MIN = 0.50 V` di sekitar titik nol tanpa menimbulkan getaran saat diam.

#### Proses tuning

Kami memodelkan robot di MuJoCo pada 800 Hz (`sim/self_balancing_robot.xml` dan `sim/simulate.py`) dengan kode filter dan LQI yang sama persis dengan `main/sketch.cpp` untuk menguji margin kestabilan, pemulihan dorongan, dan getaran diam sebelum flash ke perangkat keras. Pada robot fisik, kami menjalankan firmware `esp32-s3-hwtest` (`main/hw_test.cpp`) untuk memeriksa orientasi IMU, laju INT1, polaritas motor/encoder, dan duty breakaway. Dari log uji lantai, kami mengkalibrasi resistansi efektif motor (`R_MOTOR = 16.0 Ohm`) dan `EMF_COMP_FRAC = 0.65` untuk menghentikan osilasi frekuensi tinggi gearbox.

#### Parameter akhir kendali dan setpoint keseimbangan

| Parameter | Nilai akhir | Fungsi |
| --- | --- | --- |
| Setpoint keseimbangan (`THETA_OFFSET_RAD`) | `0.0 rad` (`0.0 deg`) | Target tegak nominal; `posInt` menambal offset CoM/lantai |
| Preset tuning aktif | `TUNING_PRESET_STANDSTILL = 1` | Tahan posisi diam tenang (`0` memilih preset manuver) |
| Bobot state LQI `Q_DIAG` | `[200.0, 10.0, 600.0, 1.0, 65.0]` | `[pos, vel, theta, thetaDot, int_pos]` |
| Bobot kontrol LQI `R_WEIGHT` | `8.0` | Menahan riak tegangan dan getaran frekuensi tinggi |
| Vektor gain LQI `K_lqi` | `[-9.586, -39.399, -21.941, -1.608, -2.770]` | Dihitung saat boot pada 400 Hz dengan `EMF_COMP_FRAC = 0.65` |
| Batas laju / akselerasi maju | `0.25 m/s` / `0.50 m/s^2` | Batas kecepatan gamepad dan laju ramp |
| Batas laju / tegangan yaw | `1.50 rad/s` / `3.50 V` | Batas belok dalam sisa ruang tegangan baterai |
| PI laju yaw (`KP`, `KI`) | `1.40`, `3.50` | Pelacakan laju putar saat berbelok |
| PID kunci arah (`KP`, `KI`, `KD`) | `4.00`, `3.50`, `0.45` | Pengunci arah saat jalan lurus dan diam |
| Bias deadband / jendela ramp | `0.015` duty / `0.50 V` | Kompensasi gesekan statis di titik nol |

#### Kendali jarak jauh Wi-Fi WebSocket dan failsafe

ESP32-S3 membuka Wi-Fi SoftAP (`BalanceBot` / `12345678`) yang menyajikan halaman gamepad HTML/JS tunggal (`main/wifi_gamepad_ui.h`) di `http://192.168.4.1` lewat WebSocket (`/ws`). Halaman ini mendukung dua stik analog multi-touch, tombol bahu LT/RT, HUD sudut pitch dan baterai, passthrough Gamepad API fisik, serta tombol keyboard. Build produksi mematikan Bluetooth agar Wi-Fi menguasai radio 2.4 GHz penuh.

Logika failsafe menarik pin `STBY` TB6612FNG ke LOW saat salah satu dari lima kondisi terjadi:

- Kemiringan pitch melebihi `0.65 rad` (`~37 deg`); motor aktif kembali setelah robot ditegakkan dalam batas `0.15 rad` (`~8.6 deg`) dengan `accZ > 0.80 g`.
- Jatuh ke samping atau terbalik (`accZ < 0.35 g` selama debounce `50 ms`).
- Tegangan baterai di bawah `9.9 V` selama `1.5 s` (`30` siklus pada 20 Hz) atau saat boot.
- Timeout interupsi `INT1` IMU (`50 ms`) atau `10` kegagalan baca I2C1 berturut-turut.
- Timeout perintah WebSocket (`350 ms` dead-man stop menolkan perintah gerak).

## 6. Hasil pengujian dan data eksperimen

### 6a. Grafik Serial Plotter

Firmware mengirim telemetri 20 Hz pada UART0 dan USB-JTAG bawaan dengan baud rate `115200`:

```text
th:<pitch_deg>deg p:<pos_m>m v:<vel_mps>m/s z:<posInt> u:<uBal_V>V y:<yaw_deg>deg uy:<uYaw_V>V lk:<leak> Vb:<vBatt_V>V
```

- Grafik perbandingan sudut raw vs filtered: `[TODO: ambil tangkapan layar Serial Plotter untuk sudut akselerometer mentah vs hasil Attitude Kalman Filter lalu simpan ke docs/serial_plotter_raw_vs_filtered.png]`
- Grafik respon osilasi sudut keseimbangan: `[TODO: ambil tangkapan layar Serial Plotter untuk respon osilasi sudut pitch saat diam dan berjalan lalu simpan ke docs/serial_plotter_balance_response.png]`

### 6b. Verifikasi bangku uji (data terekam)

Kami menjalankan `esp32-s3-hwtest` (`main/hw_test.cpp`) pada robot terakit:

| Pengujian | Hasil pengukuran | Status |
| --- | --- | --- |
| Frekuensi DRDY `INT1` BMI160 | `790 - 804 Hz` (nominal 800 Hz) | PASS |
| Motor Kiri (A) +25% / -25% + encoder | `dL = +656, dR = 0` (`Vb 12.55 -> 12.51 V`); `dL = -668, dR = 0` (`Vb 12.55 -> 12.51 V`) | PASS |
| Motor Kanan (B) +25% / -25% + encoder | `dL = 0, dR = +652` (`Vb 12.55 -> 12.52 V`); `dL = 0, dR = -637` (`Vb 12.55 -> 12.52 V`) | PASS |
| Sapuan breakaway duty (2 uji, langkah 0.5%) | Kiri FWD `5.0-5.5%`, Kiri REV `6.5-7.5%`, Kanan FWD `7.5%`, Kanan REV `6.0-6.5%` | Tercatat |

### 6c. Tabel pengujian performa di lintasan

| Percobaan | Jarak tempuh (m) | Waktu tempuh (detik) | Checkpoint tercapai | Status (Berhasil / Jatuh) | Catatan |
| --- | --- | --- | --- | --- | --- |
| 1 | `[TODO]` | `[TODO]` | `[TODO]` | `[TODO]` | `[TODO]` |
| 2 | `[TODO]` | `[TODO]` | `[TODO]` | `[TODO]` | `[TODO]` |
| 3 | `[TODO]` | `[TODO]` | `[TODO]` | `[TODO]` | `[TODO]` |
| 4 | `[TODO]` | `[TODO]` | `[TODO]` | `[TODO]` | `[TODO]` |
| 5 | `[TODO]` | `[TODO]` | `[TODO]` | `[TODO]` | `[TODO]` |

## 7. Analisis kendala dan evaluasi

#### Deadzone, gesekan statis, dan ketidaksimetrisan motor kiri/kanan

Uji bangku menunjukkan duty breakaway motor berkisar antara `5.0%` (Kiri maju) hingga `7.5%` (Kanan maju dan Kiri mundur). Pemberian langkah besar di sekitar titik nol memicu getaran frekuensi tinggi saat diam dan osilasi saat akselerasi, sedangkan tanpa kompensasi motor lamban di kecepatan rendah. Kami memasang ramp halus (`DEADBAND_DUTY = 0.015` pada rentang `U_DEADBAND_MIN = 0.50 V`) disertai integral pengunci arah (`KI_YAW_HOLD = 3.50`) agar perbedaan gesekan kiri/kanan terkoreksi saat jalan lurus tanpa getaran di titik nol.

#### Getaran mekanis dan percepatan linear pada IMU

Getaran gearbox dan akselerasi roda merusak estimasi sudut akselerometer saat uji lantai. Sampling BMI160 pada 800 Hz lewat filter biquad Butterworth 45 Hz (akselerometer) dan 80 Hz (giroskop) menekan derau mekanis. Pengurangan percepatan poros dari vektor gravitasi serta peningkatan variansi Kalman `R` memakai `ATT_KF_R_DYN * (aUse^2 + accMagErr^2)` mencegah pengereman mendadak atau dorongan memiringkan referensi vertikal.

#### Pusat massa tinggi dan dinamika gearbox dengan baterai 3S di atas

Pemasangan paket 3S 18650 di dek atas menaikkan `L_COM` ke `0.064 m` dan inersia pitch ke `I_BODY = 0.0020 kg*m^2`, sementara gearbox 1:46.8 JGA25-370 menambah redaman dan resistansi efektif di atas spesifikasi motor polos. Pembatalan back-EMF penuh memperkuat getaran frekuensi tinggi menjadi osilasi berulang. Pembaruan model DARE ke `R_MOTOR = 16.0 Ohm` dengan decoupling back-EMF parsial (`EMF_COMP_FRAC = 0.65`) serta relaksasi posisi berbasis kemiringan (`tiltPosWeight`) menenangkan getaran saat diam dan memperbaiki pemulihan dari posisi miring.

#### Penurunan tegangan baterai saat berbeban

Pembalikan arah motor yang cepat menurunkan tegangan bus sebesar `0.3-0.7 V`, melemahkan gain kendali saat kapasitas paket 3S berkurang. Pembacaan INA226 pada 20 Hz dan pembagian tegangan perintah terhadap `vBatt` aktual menjaga gain loop tetap konsisten dari `12.6 V` sampai `9.9 V`, sementara cutoff `9.9 V` dengan debounce melindungi sel 18650 dari pengosongan berlebih.

#### Ketidakstabilan pitch asimetris saat belok kiri dibanding belok kanan

Pada uji jalan sebelum filter 3-state, belok kiri mempercepat robot dan belok kanan memperlambatnya hingga keseimbangan runtuh pada belokan lama. Kebocoran silang dari laju yaw sumbu Z ke giroskop pitch sumbu Y (akibat kemiringan roll pemasangan dan ketidaksejajaran sumbu sensor) menyuntikkan laju pitch palsu dengan tanda berlawanan pada tiap arah belok. Penambahan state daring ketiga (`leak`) pada `AttitudeKalman` memungkinkan filter mempelajari faktor bocor Z-ke-Y dalam 1-2 belokan tegak dan menguranginya dari `thetaDot`.

#### Pergeseran yaw saat menahan posisi diam

Pergeseran kecil bias giroskop sumbu Z setelah kalibrasi boot membuat robot berputar ke kanan saat menahan posisi di lantai. Penggantian integrasi giroskop terbuka dengan `YawKalman` yang dijangkarkan ke selisih kumulatif tick encoder saat diam tenang menghentikan pergeseran arah dan memperbarui `yawGyroBias` pada 400 Hz.

#### Kegagalan pairing Bluetooth dan partisi flash 1 MB tidak cukup

Gamepad BLE generik (`GW1136`) terputus saat proses pairing Bluepad32 (`Reason=0x3e`), dan pemakaian Bluetooth bersama Wi-Fi berisiko menimbulkan jitter radio. Pengalihan kendali produksi ke gamepad WebSocket Wi-Fi SoftAP di Core 0 dengan Bluetooth nonaktif pada `main/main.c` memberi masukan latensi rendah dari browser ponsel atau laptop. Penambahan Wi-Fi dan server HTTP membuat ukuran biner melewati batas partisi `factory` bawaan 1 MB (`1,146,464 B > 1,048,576 B`), sehingga kami menambahkan `partitions.csv` dengan partisi aplikasi `factory` sebesar 3 MB (`0x300000`).

## 8. Kesimpulan dan video demonstrasi

### Kesimpulan

- Robot self-balancing berbasis ESP32-S3 ini menggabungkan akuisisi BMI160 800 Hz berbasis interupsi, dekoder quadrature PCNT 400 Hz, kendali keseimbangan LQI 5-state diskrit, estimasi daring kebocoran sumbu giroskop, pengunci arah yaw berbasis jangkar encoder, kompensasi tegangan INA226, dan gamepad Wi-Fi WebSocket pada Core 0.
- Verifikasi bangku uji memastikan laju interupsi sensor (`790-804 Hz`), kesesuaian arah motor dan encoder pada kedua kanal, serta fungsi pemutus darurat.
- `[TODO: Tambahkan ringkasan hasil uji lintasan Bunker setelah melengkapi Bagian 6c (jarak tempuh, waktu tempuh, dan capaian checkpoint).]`

### Video demonstrasi

- Tautan video uji coba robot: [Google Drive: Video Demonstrasi Kelompok 18](https://drive.google.com/drive/folders/1pQ2NnrX40hpPveagzZPtPQCFKX86ePEn?usp=sharing)

## Struktur repositori dan perintah build

```text
.
├── main/
│   ├── main.c                  # Titik masuk (produksi Wi-Fi vs HW_CONNECTION_TEST)
│   ├── sketch.cpp              # IMU/KF 800 Hz + LQI 5-state 400 Hz & kendali yaw
│   ├── wifi_gamepad.h/.cpp     # SoftAP Core 0 + server WebSocket & watchdog dead-man
│   ├── wifi_gamepad_ui.h       # UI gamepad web sentuh/controller/keyboard
│   └── hw_test.cpp             # Uji koneksi perangkat keras interaktif (IMU, INA226, motor, breakaway)
├── docs/
│   ├── control_block_diagram.png
│   ├── wiring_schematic.png
│   ├── generate_diagrams.py
│   ├── TECHNICAL-DOC.md
│   └── README_daritemplate.md
├── img/
│   ├── Diagram-Sistem.png
│   └── Schematic_4B_FP_Embed_Praktikum.png
├── sim/
│   ├── self_balancing_robot.xml # Model rigid-body MuJoCo 800 Hz
│   └── simulate.py              # Port Python untuk filter dan kendali LQI firmware
├── partitions.csv              # Tabel partisi kustom factory app 3 MB
└── platformio.ini              # Konfigurasi environment PlatformIO ESP-IDF
```

Build dan flash firmware produksi:

```sh
pio run -e esp32-s3-devkitc-1 -t upload
pio device monitor -b 115200
```

Build dan flash firmware uji koneksi perangkat keras:

```sh
pio run -e esp32-s3-hwtest -t upload
pio device monitor -b 115200
```
