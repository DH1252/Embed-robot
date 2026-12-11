# Self Balancing Robot 

## 1. Identitas Kelompok

* **Nomor Kelompok:** `18`
* **Daftar Anggota Kelompok:**
* `Muhammad Sayyid Tsabit` — NRP `5024241013`
* `Faruq Awliya Labiib` — NRP `5024241020`
* `Dharon Yusuf Fuadi` — NRP `5024241043`


## 2. Latar Belakang & Tujuan

### Latar Belakang

Robot beroda dua (*two-wheeled self-balancing robot*) merupakan implementasi nyata dari sistem *inverted pendulum* (bandul terbalik) yang secara alami bersifat tidak stabil (*inherently unstable*) dan non-linear. Pada sistem ini, pusat massa (*Center of Mass* / CoM) berada di atas titik tumpu poros roda (`L_COM = 0.064 m` dengan massa bodi `0.55 kg`), sehingga sedikit gangguan sudut kemiringan (*pitch*) akan menimbulkan torsi gravitasi yang menjatuhkan robot jika tidak segera dikompensasi oleh torsi motor roda. Untuk mempertahankan keseimbangan sekaligus bermanuver secara presisi, diperlukan pembacaan sensor inersia (*IMU*) dan *encoder* berlatensi rendah, tapis penyaring noise mekanis, serta algoritma kendali *real-time* yang stabil.

### Tujuan & Target Performa

* Mengimplementasikan sistem akuisisi sensor **BMI160** (800 Hz) dan *quadrature encoder* (400 Hz) dengan penyaringan **Butterworth Biquad LPF** serta **Kalman Filter** pada mikrokontroler dual-core **ESP32-S3-N16R8**.


* Menerapkan algoritma kendali *state-feedback* **LQI (Linear Quadratic Integrator)** 5-state dan kendali arah **Yaw PI** untuk menjaga keseimbangan vertikal ($\theta_{\text{ref}} = 0^\circ$) serta mengendalikan gerak maju/mundur dan belok melalui antarmuka **Wi-Fi SoftAP WebSocket**.


* **Target Performa Lintasan:** Robot mampu mempertahankan keseimbangan pada sudut *pitch* aman di bawah ambang *cutoff* ($\vert{}\theta\vert{} < 0.65\text{ rad}$ atau $\approx 37^\circ$), menahan posisi diam (*position hold*) dalam batas error posisi `±0.15 m`, serta berjalan maju stabil hingga batas kecepatan `MAX_SPEED_MPS = 0.25 m/s` (akselerasi maksimum `0.50 m/s²`) menempuh lintasan challenge bunker tanpa terjatuh.



## 3. Spesifikasi Hardware & Bill of Materials (BOM)

Daftar komponen aktual perangkat keras yang digunakan dalam sistem ditunjukkan pada tabel berikut:

| No | Barang | Jumlah | Harga | Total |
| --- | --- | --- | --- | --- |
| 1 | JGA25-370 + Encoder | 2 | Rp120,000 | Rp240,000 |
| 2 | ESP32 S3 | 1 | Rp120,000 | Rp120,000 |
| 3 | BMI160 | 1 | Rp210,000 | Rp210,000 |
| 4 | TB6612 | 1 | Rp35,000 | Rp35,000 |
| 5 | Baterai 18650 | 3 | Rp60,000 | Rp180,000 |
| 6 | BMS 3s 20A | 1 | Rp9,900 | Rp9,900 |
| 7 | Charger IP2326 | 1 | Rp19,000 | Rp19,000 |
| 8 | PCB matrix 7*9 | 1 | Rp10,000 | Rp10,000 |
| 9 | Timah | 1 | Rp30,000 | Rp30,000 |
| 10 | Kabel Jumper Female to Male | 1 | Rp13,000 | Rp13,000 |
| 11 | Kabel AWG | 1 | Rp15,000 | Rp15,000 |
| 12 | Holder Batere | 1 | Rp9,000 | Rp9,000 |
| 13 | INA226 | 1 | Rp21,000 | Rp21,000 |
| 14 | Roda RC 65mm | 2 | Rp27,000 | Rp54,000 |
| 15 | Shaft Extender | 2 | Rp16,000 | Rp32,000 |
| 16 | 3D Print Chassis | 120 | Rp440 | Rp52,800 |
| 17 | Switch | 1 | Rp1,000 | Rp1,000 |
| **Total** |  |  |  | **Rp1,051,700** |

---

## 4. Arsitektur Sistem & Wiring Diagram

### 4a. Blok Diagram Sistem

Arsitektur perangkat lunak dan perangkat keras memisahkan tugas komunikasi nirkabel pada **Core 0** dan loop kendali deterministik *real-time* pada **Core 1** dengan sinkronisasi data antar-core menggunakan *critical section* (`portMUX_TYPE sharedMux`):
![Diagram](img/Diagram-Sistem.png)

### 4b. Skematik Rangkaian, Pemisahan Manajemen Daya & Tabel Pinout

![Schematic](img/Schematic_4B_FP_Embed_Praktikum.png)


#### Skema Power Management (Pemisahan Daya Logika dan Daya Motor)

1. **Rel Daya Motor (`VM` — High-Current 11,1 V Nominal):** Catu daya dari paket baterai **3S 18650** (tegangan nominal `11,1 V`, penuh `12,6 V`, batas *cutoff* aman `9,9 V`) dialirkan melalui *shunt resistor* sensor **INA226** langsung menuju pin **VM** pada driver **TB6612FNG** untuk menggerakkan kedua motor DC JGA25-370 12 V.


2. **Rel Daya Logika (`VCC` — Regulated 3,3 V):** Tegangan baterai 3S diturunkan menggunakan regulator *step-down* (`[isi tipe regulator 3,3 V yang dipakai]`) menjadi rel **3,3 V** terpisah untuk menyuplai **ESP32-S3-N16R8**, sensor **BMI160** (wajib **3,3 V**, **tidak boleh 5 V** karena *level-shifter* onboard menarik jalur ke VIN), **INA226**, pin logika **TB6612FNG**, dan catu **Hall Encoder** kiri/kanan.


3. **Referensi Ground Bersama (*Common Ground*):** Jalur `GND` baterai/daya motor dihubungkan ke `GND` rel logika 3,3 V pada satu titik referensi agar sinyal PWM, I2C, dan pulsa *encoder* memiliki referensi tegangan yang stabil tanpa *ground loop*.

#### Tabel Pinout Lengkap (ESP32-S3-N16R8)

| Modul / Subsistem | Nama Pin / Sinyal | GPIO ESP32-S3 | Keterangan Teknis |
| --- | --- | --- | --- |
| **BMI160 IMU** (Bus I2C1 @400 kHz) | `SDA` | **GPIO 11** | Data I2C (pin "D" DFRobot), alamat default `0x69` |
|  | `SCL` | **GPIO 12** | Clock I2C (pin "C" DFRobot) |
|  | `INT1` (DRDY) | **GPIO 9** | Interupsi *Data Ready* 800 Hz (*rising-edge*, *active-high*) |
|  | `VCC` / `GND` | **3.3V / GND** | Wajib 3,3 V (bukan 5 V) |
| **INA226 Monitor** (Bus I2C0 @400 kHz) | `SDA` | **GPIO 41** | Data I2C pemantau tegangan & arus baterai |
|  | `SCL` | **GPIO 42** | Clock I2C |
|  | `ADDR` / `VCC` | **GND / 3.3V** | Alamat I2C `0x40` (`A0`/`A1` terhubung ke GND) |
| **TB6612FNG Driver** (PWM 25 kHz, 10-bit) | `PWMA` | **GPIO 4** | Sinyal kecepatan PWM Motor Kiri (Channel A) |
|  | `AIN1` / `AIN2` | **GPIO 5 / GPIO 6** | Kontrol arah putaran Motor Kiri |
|  | `PWMB` | **GPIO 7** | Sinyal kecepatan PWM Motor Kanan (Channel B) |
|  | `BIN1` / `BIN2` | **GPIO 15 / GPIO 16** | Kontrol arah putaran Motor Kanan |
|  | `STBY` | **GPIO 17** | *Standby enable* (*active HIGH* saat `isBalancing = true`) |
|  | `VM` | **11.1V (3S Pack)** | Catu daya motor dari baterai 3S via shunt INA226 |
| **Quadrature Encoder** (PCNT 4× Decode) | `ENC_L_A` / `ENC_L_B` | **GPIO 18 / GPIO 21** | Kanal A & B encoder roda kiri (*internal pull-up* aktif) |
|  | `ENC_R_A` / `ENC_R_B` | **GPIO 38 / GPIO 39** | Kanal A & B encoder roda kanan (*internal pull-up* aktif) |
|  | `VCC` / `GND` | **3.3V / GND** | Catu daya sensor Hall encoder |
| **Komunikasi Serial** (115200 baud) | `UART0` & `USB-JTAG` | **USB-C / HWCDC** | Log startup dan telemetri serial 20 Hz |
| 

 <!-- |  |  |  | -->

---

## 5. Implementasi Metode (Inti Teknis)

### 5a. Data Akuisisi & Filtering

1. **Akuisisi IMU Berbasis Interupsi (800 Hz):** Sensor **BMI160** dikonfigurasi pada *Output Data Rate* (ODR) **800 Hz** (accelerometer $\pm 2\text{ g}$ mode `OSR4_AVG1` dan gyroscope $\pm 500\text{ dps}$ mode `OSR2_MODE`). Setiap sampel baru memicu sinyal `INT1` pada **GPIO 9** yang membangunkan task kendali di Core 1 untuk melakukan pembacaan *burst* I2C1, validasi anti-*stuck SDA* (menolak pembacaan bernilai nol semua), dan koreksi orientasi pemasangan sensor (`IMU_XY_SIGN = -1` karena modul terpasang terbalik $180^\circ$ pada sumbu Z).


2. **Tapis Lolos Rendah (*Butterworth Biquad LPF*):** Sinyal mentah disaring menggunakan filter IIR *2nd-order Butterworth biquad* ($Q = 0.7071$) berbasis akselerasi perangkat keras **ESP-DSP** dengan frekuensi *cutoff* **45 Hz** untuk accelerometer dan **80 Hz** untuk gyroscope guna meredam getaran frekuensi tinggi dari motor dan roda gigi.


3. **Attitude Kalman Filter (Estimasi Sudut Pitch $\theta$):** Menggabungkan integrasi laju sudut gyroscope ($\dot{\theta} = \text{gyrP} - \text{bias}$) dengan sudut statis accelerometer ($\theta_{\text{acc}} = \text{atan2}(-a_x, a_z)$) menggunakan parameter `Q_angle = 2e-5`, `Q_bias = 1e-7`, dan `R_base = 0.35`. Untuk mencegah distorsi akibat gaya inersia saat robot berakselerasi atau terdorong, kovarians pengukuran $R$ diperbesar secara dinamis ketika terdeteksi akselerasi linear tinggi. Sementara itu, sudut hadap (*yaw*) diintegrasikan dari gyroscope sumbu-Z dengan adaptasi bias termal lambat (`YAW_BIAS_TRACK_ALPHA = 0.002`).


4. **Velocity Kalman Filter (400 Hz):** Pulsa *quadrature encoder* (`2059.2 ticks/rev` dengan dekode *4× PCNT*) dibaca pada **400 Hz** dan diproses melalui Kalman Filter 2-state `[pos, vel]` (`Q_pos = 1e-6`, `Q_vel = 5e-2`, `R_pos = 1e-5`) untuk menghilangkan efek coupling gerak *pitch* bodi terhadap pembacaan roda ($\text{pos} = \text{encPos} + R_{\text{wheel}}\cdot\theta$).



### 5b. Sistem Kontrol (LQI State-Feedback & Dual-Mode Yaw PI)

1. **Algoritma Kendali LQI 5-State:** Sistem menerapkan kendali *state-feedback* optimal **LQI (Linear Quadratic Integrator)** pada frekuensi **400 Hz** ($T_s = 0.0025\text{ s}$) dengan vektor keadaan:

$$x = \begin{bmatrix} \text{pos} & \text{vel} & \theta & \dot{\theta} & \text{int\_pos} \end{bmatrix}^T$$



Matriks penguatan $K$ dihitung secara otomatis saat *booting* dengan menyelesaikan *Discrete Algebraic Riccati Equation* (DARE) menggunakan **ESP-DSP** (maksimal 6000 iterasi, konvergensi `1e-5`) dari model ruang keadaan (*state-space*) fisik robot (`M_BODY = 0.55 kg`, `L_COM = 0.064 m`, `R_WHEEL = 0.0325 m`, `KT_MOTOR = 0.88 V/(rad/s)`, `R_MOTOR = 16.0 Ω`).


2. **Hukum Kendali & Fitur Stabilisasi:**
* Tegangan kendali keseimbangan dihitung melalui $u_{\text{bal}} = u_{\text{emf}} - K \cdot x$, dengan kompensasi *back-EMF* parsial (`EMF_COMP_FRAC = 0.65`) yang digabungkan ke gain `K[1]` dan `K[3]` untuk meredam resonansi frekuensi tinggi hingga $\sim 3.3\times$.


* **Tilt-Priority Blending:** Pada kemiringan $\vert{}\theta\vert{} < 0.14\text{ rad}$ ($\approx 8^\circ$), robot menahan posisi secara penuh; pada rentang $0.14\text{–}0.38\text{ rad}$, bobot penahanan posisi dikurangi secara linear; dan di atas $0.38\text{ rad}$ ($\approx 22^\circ$), 100% daya kendali difokuskan untuk memulihkan sudut *pitch* dan kecepatan.


* **Dual-Mode Yaw PI:** Menggunakan kontroler PI laju putar dengan *feedforward* saat berbelok aktif ($\vert{}\text{cmd.yaw}\vert{} \ge 10^{-4}$), serta beralih ke kontroler PID pengunci arah (*Heading Hold*) saat $\text{cmd.yaw} = 0$, dengan alokasi tegangan maksimum `MAX_YAW_VOLTS = 3.50 V` yang dibatasi sisa ruang tegangan baterai setelah kebutuhan keseimbangan terpenuhi.




3. **Proses Tuning, Parameter Akhir & Setpoint:**
* Proses tuning dilakukan dengan memvariasikan bobot matriks penalti keadaan $Q$ dan bobot usaha tegangan $R$ menjadi dua mode operasi (*Standstill* untuk diam stabil minim *jitter* dan *Driving* untuk manuver responsif), disertai pembatasan error posisi `±0.15 m` dan error umpan balik kecepatan `±0.20 m/s`.


* **Setpoint Sudut Keseimbangan:** $\theta_{\text{ref}} = 0.00\text{ rad}$ ($0.00^\circ$), dengan syarat aktivasi awal (*re-arm*) $\vert{}\theta\vert{} < 0.15\text{ rad}$ ($\approx 8.6^\circ$) dan pemutusan darurat (*disarm*) pada $\vert{}\theta\vert{} > 0.65\text{ rad}$ ($\approx 37^\circ$).





#### Tabel Parameter Akhir Kendali LQI & Yaw PI

| Parameter / State | Nilai Mode Standstill (Default) | Nilai Mode Driving | Satuan / Keterangan |
| --- | --- | --- | --- |
| Bobot LQI `Q_pos` | `200.0` | `80.0` | Penalti error posisi translasi |
| Bobot LQI `Q_vel` | `10.0` | `8.0` | Penalti error kecepatan roda |
| Bobot LQI `Q_theta` | `600.0` | `500.0` | Penalti sudut kemiringan *pitch* |
| Bobot LQI `Q_thetaDot` | `1.0` | `1.0` | Penalti kecepatan sudut *pitch* |
| Bobot LQI `Q_int_pos` | `65.0` | `28.0` | Penalti integral posisi (*steady-state error*) |
| Bobot Usaha `R_WEIGHT` | `8.0` | `7.0` | Penalti tegangan kendali motor |
| `KP_YAW_RATE` / `KI_YAW_RATE` | `1.40` / `3.50` | `1.40` / `3.50` | `V/(rad/s)` dan `V/rad` (mode belok aktif) |
| `KP_YAW_HOLD` / `KI_YAW_HOLD` / `KD_YAW_HOLD` | `4.00` / `3.50` / `0.45` | `4.00` / `3.50` / `0.45` | Kontroler pengunci arah (*heading hold*) |
| `MAX_SPEED_MPS` / `MAX_ACCEL_MPS2` | `0.25` / `0.50` | `0.25` / `0.50` | Batas kecepatan (`m/s`) & akselerasi (`m/s²`) |
| 

 <!-- |  |  |  | -->

## 6. Hasil Pengujian & Data Eksperimen

### 6a. Grafik Serial Plotter


### 6b. Tabel Pengujian Performa di Lintasan

| Percobaan Ke- | Target Jarak (m) | Jarak Tempuh Aktual (m) | Waktu Tempuh (detik) | Kecepatan Rata-Rata (m/s) | Sudut Pitch Maksimum (°) | Status (Berhasil / Jatuh) |
| --- | --- | --- | --- | --- | --- | --- |
| 1 | `[Isi]` | `[Isi]` | `[Isi]` | `[Isi]` | `[Isi]` | `[Berhasil / Jatuh]` |
| 2 | `[Isi]` | `[Isi]` | `[Isi]` | `[Isi]` | `[Isi]` | `[Berhasil / Jatuh]` |
| 3 | `[Isi]` | `[Isi]` | `[Isi]` | `[Isi]` | `[Isi]` | `[Berhasil / Jatuh]` |
| 4 | `[Isi]` | `[Isi]` | `[Isi]` | `[Isi]` | `[Isi]` | `[Berhasil / Jatuh]` |
| 5 | `[Isi]` | `[Isi]` | `[Isi]` | `[Isi]` | `[Isi]` | `[Berhasil / Jatuh]` |


## 7. Analisis Kendala & Evaluasi

Berdasarkan perancangan dan implementasi sistem pada dokumentasi teknis, terdapat empat kendala rekayasa utama beserta solusi yang telah diterapkan:

1. **Deadzone & Gesekan Statis (*Stiction*) Gearbox Motor DC**
* **Kendala:** Rasio reduksi gearbox motor JGA25-370 (`46.8:1`) menimbulkan hambatan gesek statis dan *back-EMF* yang menyebabkan motor tidak merespons tegangan kecil di sekitar titik nol (*zero crossing*), sehingga memicu osilasi kecil (*limit cycle*) saat robot diam.


* **Solusi yang Diterapkan:** Menambahkan kompensasi *deadband* bertahap (`DEADBAND_DUTY = 0.015` pada jendela tegangan `U_DEADBAND_MIN = 0.50 V`) ke sinyal PWM 25 kHz serta melipat kompensasi *back-EMF* parsial (`EMF_COMP_FRAC = 0.65`) ke dalam penguatan kecepatan `K[1]` dan `K[3]` agar loop kendali tidak melawan redaman mekanis gearbox.




2. **Getaran Mekanis & Distorsi Akselerasi Linear pada IMU**
* **Kendala:** Getaran motor DC dan permukaan lintasan menimbulkan *noise* frekuensi tinggi pada accelerometer, sedangkan akselerasi mendadak saat robot maju/mundur mengacaukan pembacaan vektor gravitasi.


* **Solusi yang Diterapkan:** Menerapkan tapis **2nd-order Butterworth Biquad LPF** (cutoff 45 Hz untuk accelerometer, 80 Hz untuk gyroscope), mengisolasi eksekusi sensor 800 Hz pada **Core 1** agar bebas dari latensi interupsi Wi-Fi pada **Core 0**, serta memperbesar kovarians pengukuran $R$ secara dinamis pada **Attitude Kalman Filter** saat terjadi lonjakan akselerasi linear.




3. **Titik Berat (*Center of Gravity*) Tinggi & Risiko *Backflip* Saat Terdorong**
* **Kendala:** Penempatan paket baterai 3S 18650 di bagian atas sasis menempatkan pusat massa pada ketinggian `L_COM = 0.064 m` di atas poros roda, sehingga dorongan eksternal mendadak berisiko menyebabkan respons balik berlebihan (*backflip*) jika kontroler memaksakan kembali ke titik posisi awal secara agresif.


* **Solusi yang Diterapkan:** Memasukkan momen inersia efektif ($J_{\text{eff}} = I_{\text{body}} + M_{\text{body}} \cdot L_{\text{COM}}^2$) ke model matriks LQI, menerapkan **Tilt-Priority Blending** (mengurangi prioritas posisi mulai sudut $8^\circ$ dan beralih 100% ke pemulihan sudut di atas $22^\circ$), serta membatasi error umpan balik kecepatan maksimum pada `±0.20 m/s`.




4. **Penurunan Tegangan Baterai (*Voltage Sag*)**
* **Kendala:** Penarikan arus tinggi secara tiba-tiba oleh kedua motor saat menyeimbangkan diri menurunkan tegangan baterai 3S, yang secara langsung memperkecil torsi aktual pada nilai *duty cycle* PWM yang sama dan berisiko merusak sel baterai jika turun di bawah batas aman.


* **Solusi yang Diterapkan:** Membaca tegangan baterai secara *real-time* (20 Hz) via sensor **INA226** dengan *exponential smoothing* (`vBatt = 0.8·vBatt + 0.2·vMeas`), menormalisasi perhitungan *duty cycle* PWM terhadap tegangan baterai aktual ($\text{duty} = \vert{}v\vert{} / V_{\text{batt}} + \text{bias}$), serta memasang proteksi *undervoltage disarm* otomatis pada `9.9 V` (3,3 V/sel) setelah *debounce* 1,5 detik.





---

## 8. Kesimpulan & Video Demonstrasi

### Kesimpulan

* Arsitektur pemrosesan *dual-core* pada **ESP32-S3-N16R8** berhasil memisahkan eksekusi kendali deterministik 800/400 Hz pada Core 1 dari komunikasi **Wi-Fi SoftAP WebSocket** 20 Hz pada Core 0 tanpa gangguan *jitter*.


* Kombinasi **Butterworth Biquad LPF**, **Attitude Kalman Filter** dinamis, dan **Velocity Kalman Filter** mampu meredam noise mekanis IMU serta memisahkan coupling gerakan *pitch* dari pembacaan *quadrature encoder*.


* Implementasi kendali **LQI 5-state** yang dilengkapi kompensasi *deadband* motor, *Tilt-Priority Blending*, normalisasi tegangan baterai **INA226**, dan proteksi *failsafe* (kemiringan $> 37^\circ$, *timeout* IMU 50 ms, serta batas tegangan rendah `9.9 V`) menghasilkan sistem keseimbangan yang aman dan responsif.



### Tautan Video Demonstrasi

* **Link Video Uji Coba Robot:** `[https://drive.google.com/drive/folders/1pQ2NnrX40hpPveagzZPtPQCFKX86ePEn?usp=sharing]`