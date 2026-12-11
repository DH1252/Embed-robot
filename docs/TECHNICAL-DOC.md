# TECHNICAL DOCUMENTATION — Embed-robot

Self-balancing two-wheeled robot built on **ESP32-S3-N16R8**, Wi-Fi WebSocket remote control, LQI state feedback, BMI160 IMU, TB6612FNG dual motor driver, quadrature encoders, and INA226 battery monitor.

---

## 1. Architecture Overview

```
┌─────────────────────────────────────────────────────────────────┐
│                      ESP32-S3-N16R8 (240 MHz)                   │
│  ┌──────────────┐  Core 0                                    │
│  │  Wi-Fi AP    │  ┌─────────────────────────────────────┐   │
│  │  SoftAP      │  │  esp_http_server (WebSocket /ws)    │   │
│  │  192.168.4.1 │  │  Serves gamepad HTML UI             │   │
│  │  Gamepad UI  │  │  Parses 'C,v,y' / 'S' / 'P,ts'      │   │
│  └──────────────┘  │  Pushes JSON telemetry @20 Hz       │   │
│                    └─────────────────────────────────────┘   │
│  ┌──────────────┐  Core 1                                    │
│  │  Control     │  ┌─────────────────────────────────────┐   │
│  │  Task @800/  │  │  IMU DRDY ISR (GPIO 9) → task notify│   │
│  │  400 Hz      │  │  800 Hz BMI160 burst + biquad LPF   │   │
│  │              │  │  Attitude Kalman (pitch θ)          │   │
│  │              │  │  400 Hz PCNT encoders + Vel KF      │   │
│  │              │  │  LQI state feedback (5 states)      │   │
│  │              │  │  Yaw PI (rate + hold)               │   │
│  │              │  │  TB6612FNG PWM @25 kHz 10-bit       │   │
│  └──────────────┘  └─────────────────────────────────────┘   │
│                                                                  │
│  Dual Serial: UART0 + USB-Serial-JTAG (HWCDC) @115200 baud      │
└─────────────────────────────────────────────────────────────────┘
```

### Task mapping

| Core | Task / ISR | Priority | Rate |
|------|-----------|----------|------|
| 0 | `esp_http_server` (WebSocket gamepad) | 4 | Event-driven |
| 0 | Arduino `loop()` (gamepad poll + battery + telemetry @20 Hz) | 1 | 10 ms tick |
| 1 | `controlTask` "ctrl_800_400" | `configMAX_PRIORITIES-4` | 800 Hz IMU / 400 Hz control |
| 1 | `imuDrdyISR` on GPIO 9 | ISR | 800 Hz (BMI160 DRDY) |

### Inter-core data sharing

| Struct | Owner | Consumer | Protection |
|--------|-------|----------|------------|
| `ControlCmd {vel, yaw}` | Core 0 (`pollGamepad`) | Core 1 (`controlTask`) | `portMUX_TYPE sharedMux` (critical section) |
| `Telemetry {theta,pos,vel,posInt,u,yaw,uYaw}` | Core 1 (`controlTask`) | Core 0 (`pollBatteryAndTelemetry`) | `portMUX_TYPE sharedMux` |

### Bluetooth coexistence

Bluetooth/BLE is **disabled** in production (`CONFIG_BTDM_CTRL_MODE_BTDM` enabled in sdkconfig but `app_main` calls `arduino_bootstrap()` without Bluepad32 BLE activation; `CONFIG_ARDUINO_SELECTIVE_BLE=n`). Wi-Fi owns 100 % of the 2.4 GHz radio with zero BT coexistence jitter. The `hw_test.cpp` build (`-DHW_CONNECTION_TEST`) enables Bluepad32 BLE for hardware validation only.

---

## 2. Bill of Materials & Key Components

| Part | Function | Interface |
|------|----------|-----------|
| ESP32-S3-N16R8 | Main MCU, Wi-Fi, control | — |
| DFRobot Gravity BMI160 (SEN0250) | 6-axis IMU (accel + gyro) | I2C1 @400 kHz |
| TB6612FNG | Dual H-bridge motor driver | PWM + direction GPIOs |
| JGA25-370 130 RPM gearmotor ×2 | Drive wheels | 12 V (VM), 3.3 V logic |
| Quadrature Hall encoders | Wheel position/velocity | PCNT (4× decode) |
| INA226 | Bus voltage + shunt current | I2C0 @400 kHz |
| 3S 18650 pack | Main power (11.1 V nominal) | TB6612FNG VM |

---

## 3. Pinout (ESP32-S3-N16R8)

### I2C1 — BMI160 IMU (dedicated bus, Core 1)

| Signal | GPIO | Notes |
|--------|------|-------|
| SDA | 11 | DFRobot "D" pin |
| SCL | 12 | DFRobot "C" pin |
| INT1 (DRDY) | 9 | Rising-edge, active-high, non-latched |
| VCC | 3.3 V | **NOT 5V** (onboard level-shifter pulls to VIN) |
| GND | GND | — |

I2C address: `0x69` default (SDO pulled high on-board), fallback `0x68`.

### I2C0 — INA226 Battery Monitor

| Signal | GPIO | Notes |
|--------|------|-------|
| SDA | 41 | — |
| SCL | 42 | — |
| ADDR | GND | `0x40` (A0/A1 tied to GND) |
| VCC | 3.3 V | — |

### TB6612FNG Motor Driver

| Signal | GPIO | Motor |
|--------|------|-------|
| PWMA | 4 | Left (A) PWM |
| AIN1 | 5 | Left direction 1 |
| AIN2 | 6 | Left direction 2 |
| PWMB | 7 | Right (B) PWM |
| BIN1 | 15 | Right direction 1 |
| BIN2 | 16 | Right direction 2 |
| STBY | 17 | Standby (active HIGH to enable) |
| VM | 12 V | Motor supply from 3S pack |

PWM: 25 kHz, 10-bit resolution (0–1023).

### Quadrature Encoders (PCNT, 4× decode)

| Signal | GPIO | Wheel |
|--------|------|-------|
| ENC_L_A | 18 | Left channel A |
| ENC_L_B | 21 | Left channel B |
| ENC_R_A | 38 | Right channel A |
| ENC_R_B | 39 | Right channel B |
| VCC | 3.3 V | Encoder power |

Internal GPIO pull-ups enabled for open-collector Hall outputs.

### Dual Serial Logging

| Port | Function | Baud |
|------|----------|------|
| UART0 (USB-C) | Startup messages + 20 Hz telemetry | 115200 |
| USB-Serial-JTAG (HWCDC) | Mirrors UART0 output | 115200 |

---

## 4. Physical & Electrical Parameters

| Symbol | Value | Unit | Description |
|--------|-------|------|-------------|
| `M_BODY` | 0.55 | kg | Body mass excluding wheels |
| `M_WHEEL` | 0.035 | kg | Single 65×26 mm wheel + hub |
| `R_WHEEL` | 0.0325 | m | Wheel radius (65 mm diameter) |
| `HALF_TRACK` | 0.090 | m | Half wheel-to-wheel track (180 mm track) |
| `L_COM` | 0.064 | m | Axle-to-CoM height (top-mounted 3S pack) |
| `I_BODY` | 0.0020 | kg·m² | Body pitch inertia at CoM |
| `I_ROTOR_REFL` | 5.0e-5 | kg·m² | Reflected motor rotor inertia per wheel |
| `R_MOTOR` | 16.0 | Ω | Effective resistance incl. gearbox losses |
| `KT_MOTOR` | 0.88 | V/(rad/s) | Motor torque/back-EMF constant (12 V 130 RPM) |
| `GRAVITY` | 9.81 | m/s² | — |
| `CPR_WHEEL` | 2059.2 | ticks/rev | 11 PPR × 4× × 46.8:1 gearbox |
| `METERS_PER_TICK` | — | m/tick | `2·π·R_WHEEL / CPR_WHEEL` |
| `PWM_FREQ_HZ` | 25000 | Hz | LEDC PWM frequency |
| `PWM_RES_BITS` | 10 | bits | PWM resolution (max 1023) |

### Derived inertia
```
I_WHEEL = 0.5 · M_WHEEL · R_WHEEL² + I_ROTOR_REFL
M_eff   = M_BODY + 2·M_WHEEL + 2·I_WHEEL / R_WHEEL²
J_eff   = I_BODY + M_BODY · L_COM²
det     = M_eff·J_eff − (M_BODY·L_COM)²
```

---

## 5. Control Architecture

### 5.1 Timing hierarchy

| Loop | Rate | Period | Function |
|------|------|--------|----------|
| IMU DRDY | 800 Hz | 1.25 ms | BMI160 burst read + Attitude Kalman |
| Control | 400 Hz | 2.5 ms | PCNT encoders + Velocity Kalman + LQI + yaw PI + motor drive |
| Telemetry | 20 Hz | 50 ms | INA226 poll + Serial + WebSocket JSON push |

The IMU task runs at 800 Hz and decimates 2:1 to run the 400 Hz controller (`decim ^= 1; if (decim) continue;`).

### 5.2 State vector (LQI, 5 states)

`x = [pos, vel, theta, thetaDot, int_pos]`

| Index | State | Source |
|-------|-------|--------|
| 0 | `pos` | Axle position from encoders + pitch coupling `encPos + R_WHEEL·θ` |
| 1 | `vel` | Velocity Kalman filter output |
| 2 | `theta` | Body pitch angle from Attitude Kalman |
| 3 | `thetaDot` | Pitch rate `gyrP − bias` |
| 4 | `int_pos` | Integrated position error (anti-windup clamped, gated near rest) |

### 5.3 Sensors & filtering

**BMI160 configuration (800 Hz ODR):**
- Accel: ±2 g, ODR 800 Hz, BW `OSR4_AVG1`, normal mode
- Gyro: ±500 dps, ODR 800 Hz, BW `OSR2_MODE`, normal mode
- INT1: `ACC_GYRO_DATA_RDY_INT`, push-pull, active-high, level-triggered, non-latched

**Signal chain per 800 Hz sample:**
1. Raw burst read (accel + gyro) via I2C1
2. Reject all-zero burst (stuck SDA detection)
3. Apply axis sign `IMU_XY_SIGN = −1` (IMU rotated 180° about Z)
4. 2nd-order Butterworth biquad LPF: accel 45 Hz, gyro 80 Hz (Q = 0.7071), ESP-DSP accelerated
5. Attitude Kalman: fuses gyro integration with `atan2(−ax, az)` accelerometer pitch; dynamic `R` inflation during linear acceleration/shoves
6. Pitch `θ`, pitch rate `θ̇`; yaw integrated from Z-gyro with slow bias adaptation

**Velocity Kalman (400 Hz):**
- States: `[pos, vel]`; measurement = encoder-derived axle position
- Process noise `Q_pos=1e-6`, `Q_vel=5e-2`; measurement noise `R_pos=1e-5`
- Removes chassis-pitch coupling from raw encoder travel

### 5.4 LQI state-feedback controller

Continuous-time model discretized via 4th-order Taylor ZOH at `Ts = 0.0025 s`. LQR gain `K` solved offline at boot with ESP-DSP accelerated DARE (Discrete Algebraic Riccati Equation), 6000 iterations max, convergence `1e-5`.

Matrices:
```
Ac = [[0, 1, 0, 0, 0],
      [0, −cp·βeff/R, −(M·L)²·g/det,  cp·βeff,  0],
      [0, 0, 0, 1, 0],
      [0,  ct·βeff/R,  M_eff·M·L·g/det, −ct·βeff, 0],
      [1, 0, 0, 0, 0]]
Bc = [0, cp·α, 0, −ct·α, 0]
```
where `α = 2·KT/R_MOTOR`, `βeff = (1 − EMF_COMP_FRAC)·2·KT²/R_MOTOR`.

Tuning presets (`TUNING_PRESET_STANDSTILL`):

| Preset | Q (pos, vel, θ, θ̇, int) | R | Use |
|--------|-------------------------|---|-----|
| Standstill (1) | {200, 10, 600, 1, 65} | 8.0 | Tight hold, minimal jitter |
| Driving (0) | {80, 8, 500, 1, 28} | 7.0 | Snappier driving |

Back-EMF partial decoupling (`EMF_COMP_FRAC = 0.65`) folded into `K[1]` and `K[3]` to prevent fighting gearbox viscous damping and cut HF resonance gain ~3.3×.

Control law (400 Hz):
```
u_emf = (KT/R_WHEEL) · (vRef + (velErrRaw − velErrFb))
u_bal = u_emf − K·x
```
Position error clamped to `±MAX_POS_LAG_M` (0.15 m). Velocity feedback error clamped to `±MAX_VEL_FB_MPS` (0.20 m/s) to prevent shove-induced backflip.

### 5.5 Tilt-priority blending

```
posWeight = clamp((TILT_PRIO_FULL − |θ|) / (TILT_PRIO_FULL − TILT_PRIO_START), 0, 1)
```
| |θ| range | Behavior |
|-----------|-----------|
| < 0.14 rad (~8°) | Full position hold |
| 0.14 – 0.38 rad | Blend position → pitch/velocity priority |
| > 0.38 rad (~22°) | 100 % pitch/velocity priority |

Position integration (`posInt`) only accumulates when holding spot near rest (`|vel| < 0.035 m/s`), anti-windup clamped to `±MAX_POS_INT_MS` (3.5 m·s).

### 5.6 Arming / disarming (failsafes)

**Disarm conditions** (stop motors, `isBalancing = false`, STBY = LOW):
- IMU DRDY timeout (`IMU_DRDY_TIMEOUT_MS = 50 ms`)
- ≥ `IMU_MAX_CONSEC_FAILS` (10) consecutive bad I2C reads
- `|θ| > TILT_CUTOFF_RAD` (0.65 rad ≈ 37°)
- `lowZTicks ≥ 20` (accZ < 0.35 g sustained, ~1 s upside-down)
- `lowBattFault` (Vbatt < 9.9 V for 30 ticks = 1.5 s)

**Re-arm conditions:**
- `|θ| < REENGAGE_TILT_RAD` (0.15 rad ≈ 8.6°)
- `accZ > 0.80 g`
- STBY set HIGH, all references reset to current state

### 5.7 Yaw control (dual mode)

**Active turn** (`|cmd.yaw| ≥ 1e-4`):
- Yaw rate PI: `uYaw = FF + KP_YAW_RATE·err + KI_YAW_RATE·∫err`
- Feedforward `uYawFf = (KT·HALF_TRACK/R_WHEEL) · cmd.yaw`
- `yawRef` tracks current heading; `yawInt` clamped to `±MAX_YAW_INT_RAD` (1.5 rad)

**Heading hold** (`cmd.yaw == 0`):
- Locks heading where turn stopped: `uYaw = KP_YAW_HOLD·angErr + KI_YAW_HOLD·∫angErr − KD_YAW_HOLD·yawRate`
- `yawHoldInt` clamped to `±MAX_YAW_HOLD_INT` (0.80 rad·s)

Yaw voltage limit: `yawLimit = min(MAX_YAW_VOLTS, max(0, vb − |u_bal|))` — yaw borrows remaining battery headroom after balance effort.

Yaw gains:
| Parameter | Value | Unit |
|-----------|-------|------|
| `KP_YAW_RATE` | 1.40 | V/(rad/s) |
| `KI_YAW_RATE` | 3.50 | V/rad |
| `KP_YAW_HOLD` | 4.00 | V/rad |
| `KI_YAW_HOLD` | 3.50 | V/(rad·s) |
| `KD_YAW_HOLD` | 0.45 | V·s/rad |
| `MAX_YAW_VOLTS` | 3.50 | V |
| `MAX_YAW_RADS` | 1.50 | rad/s |

### 5.8 Motor drive & deadband

```
v_signed = voltage · ch.sign
bias     = DEADBAND_DUTY · clamp(|v|/U_DEADBAND_MIN, 0, 1)
duty     = clamp((|v| / vb) + bias, 0, 1)
```
- `DEADBAND_DUTY = 0.015`, `U_DEADBAND_MIN = 0.50 V` — smooth stiction bias across zero crossing
- Direction set by AIN1/AIN2 (or BIN1/BIN2); STBY gated by `isBalancing`
- PWM max = 1023 (10-bit)

### 5.9 Battery protection (INA226, 20 Hz)

| Threshold | Value | Action |
|-----------|-------|--------|
| `V_BATT_CUTOFF` | 9.9 V | Undervoltage fault (3.3 V/cell) |
| `V_BATT_SAFE_FLOOR` | 8.5 V | Divide-by-zero guard |
| `V_BATT_VALID_MIN/MAX` | 6.0 / 14.0 V | Sanity range |
| `LOW_BATT_TICKS` | 30 | 1.5 s debounce before fault |

Exponential smoothing: `vBatt = 0.8·vBatt + 0.2·vMeas`. Fallback `11.4 V` if INA226 absent.

---

## 6. Communication Protocol

### 6.1 Transport
- **Interface:** Wi-Fi SoftAP, ESP-IDF `esp_http_server` + WebSocket
- **AP SSID:** `BalanceBot`
- **AP Password:** `12345678`
- **AP IP:** `192.168.4.1` (netmask `255.255.255.0`)
- **HTTP GET `/`** → serves `kGamepadHtml` (single-page gamepad UI from flash)
- **WebSocket `GET /ws`** → control + telemetry channel
- **TCP_NODELAY** enabled on socket for <5 ms packet delivery
- Wi-Fi modem sleep disabled (`WIFI_PS_NONE`) for minimum jitter
- Server pinned to **Core 0** (task priority 4, stack 6144); control task owns Core 1

### 6.2 WebSocket text frame protocol (browser → robot)

All frames are ASCII text, max 120 bytes. Nagle disabled.

| Frame | Meaning | Example |
|-------|---------|---------|
| `C,v,y` | Velocity + yaw command, `v,y ∈ [−1, +1]` normalized | `C,0.500,-0.200` |
| `S` | E-STOP / Hold (zero motion, clear command) | `S` |
| `P,ts` | Ping — echoes `K,<ts>` back for RTT measurement | `P,1234567` |

- `v` maps linearly to `cmd.vel ∈ [−MAX_SPEED_MPS, +MAX_SPEED_MPS]` (0.25 m/s)
- `y` maps linearly to `cmd.yaw ∈ [−MAX_YAW_RADS, +MAX_YAW_RADS]` (1.50 rad/s)
- Dead-man watchdog: `WS_CMD_TIMEOUT_MS = 350` — if no frame received while moving, command auto-clears to zero

### 6.3 WebSocket text frame protocol (robot → browser)

JSON telemetry pushed asynchronously via `httpd_queue_work` (zero-alloc, Core 0):

```json
{"th":<pitch_deg>,"p":<pos_m>,"v":<vel_mps>,"y":<yaw_deg>,"u":<u_bal_V>,"vb":<batt_V>,"bal":<0|1>,"lb":<0|1>}
```

| Field | Type | Unit | Description |
|-------|------|------|-------------|
| `th` | float | deg | Body pitch angle |
| `p` | float | m | Axle position |
| `v` | float | m/s | Axle velocity |
| `y` | float | deg | Yaw heading |
| `u` | float | V | Balance voltage effort |
| `vb` | float | V | Battery voltage |
| `bal` | int | 0/1 | Balancing armed state |
| `lb` | int | 0/1 | Low-battery fault |

Push rate: 20 Hz (synchronous with Arduino loop tick).

### 6.4 HUD interpretation (browser JS)

- Pitch needle: `px = clamp(th / 35, −1, 1) · 44 px`; color cyan if `|th| ≤ 15°`, amber if `> 15°`
- Battery bar: `pct = clamp((vb − 9.9) / (12.6 − 9.9) · 100, 0, 100)`; green ≥ 11.0 V, amber 10.4–11.0 V, red < 10.4 V
- Badge: `LOW BATT` / `BALANCING` / `DISARMED` / `WAITING`
- Ping RTT measured via `P,ts` → `K,ts` echo

### 6.5 Serial console (UART0 + USB-JTAG)

Same 20 Hz telemetry line printed to both serial ports:
```
th:+0.00deg p:+0.000m v:+0.000m/s z:+0.00 u:+0.00V y:+0.0deg uy:+0.00V Vb:11.40V
```
(`z` = `posInt`, `uy` = yaw voltage effort)

---

## 7. WebSocket Gamepad Command Table

| Command | Direction | Payload | Robot Action |
|---------|-----------|---------|--------------|
| `C,v,y` | Browser → Robot | `C,<float>,<float>` | Set velocity `v·MAX_SPEED_MPS`, yaw `y·MAX_YAW_RADS` |
| `S` | Browser → Robot | `S` | E-STOP: zero velocity/yaw, hold stop |
| `P,ts` | Browser → Robot | `P,<ms_timestamp>` | Ping request |
| `K,ts` | Robot → Browser | `K,<ms_timestamp>` | Ping reply (RTT = now − ts) |
| `{...JSON...}` | Robot → Browser | Telemetry JSON | Live HUD update @20 Hz |
| `>>> [WIFI-PAD] ...` | Robot → Serial | Log ring lines | Status logs popped by Arduino loop |

### Input fusion (browser UI, priority order)

1. **Touch** (multi-touch thumbsticks + LT/RT triggers) — active if any touch input
2. **Physical HTML5 Gamepad** (Gamepad API) — LB/RB step speed cap, button 1 = E-STOP
3. **Keyboard** — W/A/S/D + arrows, Space = E-STOP, 1/2/3 = speed cap 45/75/100 %

### Stick layouts

| Mode | Left stick | Right stick | LT | RT |
|------|-----------|-------------|----|----|
| TWIN | Drive FWD/REV | Steer L/R | Reverse | Gas |
| TRIGGERS | Steer L/R | Aux throttle Y | — | — |
| ARCADE (1-STICK) | Drive + steer | Fine steer X | — | — |

Speed caps: `0.45` (SLOW), `0.75` (MED, default), `1.00` (MAX). Applied via `speedCap` multiplier before sending `C,v,y`.

---

## 8. PID / Control Parameter Tables

### 8.1 LQI gains (recomputed at boot)

| State | Q (standstill) | Q (driving) | K (computed at runtime) |
|-------|----------------|-------------|-------------------------|
| pos | 200.0 | 80.0 | `K_lqi[0]` |
| vel | 10.0 | 8.0 | `K_lqi[1]` (includes EMF fold) |
| theta | 600.0 | 500.0 | `K_lqi[2]` |
| thetaDot | 1.0 | 1.0 | `K_lqi[3]` (includes EMF fold) |
| int_pos | 65.0 | 28.0 | `K_lqi[4]` |

`R_WEIGHT`: 8.0 (standstill) / 7.0 (driving)

### 8.2 Filter parameters

| Filter | Cutoff | Order | Q / notes |
|--------|--------|-------|-----------|
| Accel LPF | 45 Hz | 2nd (biquad) | Butterworth Q=0.7071 |
| Gyro LPF | 80 Hz | 2nd (biquad) | Butterworth Q=0.7071 |
| Attitude Kalman | — | — | Q_angle=2e-5, Q_bias=1e-7, R_base=0.35 |
| Velocity Kalman | — | — | Q_pos=1e-6, Q_vel=5e-2, R_pos=1e-5 |

### 8.3 Yaw PI gains

| Parameter | Value | Unit | Role |
|-----------|-------|------|------|
| `KP_YAW_RATE` | 1.40 | V/(rad/s) | Active turn rate P |
| `KI_YAW_RATE` | 3.50 | V/rad | Active turn rate I |
| `KP_YAW_HOLD` | 4.00 | V/rad | Heading hold P |
| `KI_YAW_HOLD` | 3.50 | V/(rad·s) | Heading hold I |
| `KD_YAW_HOLD` | 0.45 | V·s/rad | Heading hold D (rate damping) |
| `MAX_YAW_VOLTS` | 3.50 | V | Yaw voltage authority cap |
| `MAX_YAW_INT_RAD` | 1.50 | rad | Active-turn I anti-windup |
| `MAX_YAW_HOLD_INT` | 0.80 | rad·s | Heading-hold I anti-windup |
| `YAW_BIAS_TRACK_ALPHA` | 0.002 | — | Z-gyro thermal bias adaptation rate |

### 8.4 Safety / limit parameters

| Parameter | Value | Unit | Role |
|-----------|-------|------|------|
| `MAX_SPEED_MPS` | 0.25 | m/s | Velocity command cap |
| `MAX_ACCEL_MPS2` | 0.50 | m/s² | Velocity reference slew limit |
| `MAX_POS_LAG_M` | 0.15 | m | Position error clamp |
| `MAX_VEL_FB_MPS` | 0.20 | m/s | Velocity feedback clamp |
| `TILT_CUTOFF_RAD` | 0.65 | rad (~37°) | Disarm tilt |
| `REENGAGE_TILT_RAD` | 0.15 | rad (~8.6°) | Re-arm tilt |
| `TILT_PRIO_START_RAD` | 0.14 | rad (~8°) | Position-hold relax start |
| `TILT_PRIO_FULL_RAD` | 0.38 | rad (~22°) | Full pitch priority |
| `DEADBAND_DUTY` | 0.015 | — | Stiction bias |
| `U_DEADBAND_MIN` | 0.50 | V | Deadband ramp window |
| `IMU_DRDY_TIMEOUT_MS` | 50 | ms | IMU failsafe timeout |
| `IMU_MAX_CONSEC_FAILS` | 10 | — | Bad-read cutoff |
| `LOW_BATT_TICKS` | 30 | — | 1.5 s battery debounce |
| `WS_CMD_TIMEOUT_MS` | 350 | ms | WebSocket dead-man timeout |

---

## 9. Software Build & Flash

**Toolchain:** ESP-IDF v6.1 + Arduino-ESP32 component + Bluepad32 + BTstack (submodules)

**PlatformIO (default env `esp32-s3-devkitc-1`):**
```
platformio run          # build
platformio run -t upload # flash
platformio device monitor # serial @115200
```

**ESP-IDF CLI:**
```
idf.py build
idf.py flash monitor
```

**Partitions (`partitions.csv`):**
| Name | Type | SubType | Offset | Size |
|------|------|---------|--------|------|
| nvs | data | nvs | 0x9000 | 0x6000 |
| phy_init | data | phy | 0xf000 | 0x1000 |
| factory | app | factory | 0x10000 | 0x300000 |
| coredump | data | coredump | — | 64 K |

**Key sdkconfig.defaults:**
- `CONFIG_ESPTOOLPY_FLASHSIZE_4MB=y`
- `CONFIG_BTDM_CTRL_MODE_BTDM=y`, modem sleep disabled
- `CONFIG_HTTPD_WS_SUPPORT=y` (WebSocket server)
- `CONFIG_BLUEPAD32_MAX_DEVICES=4`, USB console disabled
- `CONFIG_FREERTOS_HZ=1000`
- `CONFIG_ARDUINO_SELECTIVE_BLE=n` (BLE off in production)
- `CONFIG_AUTOSTART_ARDUINO=n` (manual `app_main`)

---

## 10. Files

| File | Role |
|------|------|
| `main/sketch.cpp` | Production firmware: IMU, LQI, yaw PI, motors, battery, serial |
| `main/wifi_gamepad.cpp` | Wi-Fi AP + WebSocket server + WebSocket gamepad protocol |
| `main/wifi_gamepad.h` | Gamepad API header |
| `main/wifi_gamepad_ui.h` | Embedded single-page gamepad HTML/JS (served at `/`) |
| `main/main.c` | `app_main` entry; boots Arduino framework (BT off in prod) |
| `main/hw_test.cpp` | `-DHW_CONNECTION_TEST` build: static checks + BLE gamepad test menu |
| `main/CMakeLists.txt` | Component registration (requires bluepad32, INA226, BMI160_SensorAPI, etc.) |
| `components/INA226/INA226.{h,cpp}` | INA226 driver (RobTillaart) |
| `components/BMI160_SensorAPI/bmi160.{h,defs.h}` | Bosch BMI160 SensorAPI driver |
| `components/bluepad32/` | Bluepad32 BLE gamepad stack (test build only) |
| `components/bluepad32_arduino/` | Arduino glue for Bluepad32 |
| `platformio.ini` | PlatformIO project config |
| `sdkconfig.defaults` | Kconfig defaults |
| `partitions.csv` | Flash partition table |

---

End of documentation.