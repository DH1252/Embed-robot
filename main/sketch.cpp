#ifndef HW_CONNECTION_TEST

#include <Arduino.h>
#include <INA226.h>
#include <Wire.h>
#include <bmi160.h>
#include <math.h>
#include <stdarg.h>
#include "driver/gpio.h"
#include "driver/pulse_cnt.h"
#include "esp_dsp.h"
#include "soc/soc_caps.h"
#include "wifi_gamepad.h"

#if SOC_USB_SERIAL_JTAG_SUPPORTED
#include <HWCDC.h>
#endif

// ==================== DUAL SERIAL LOGGING (UART0 + NATIVE USB-JTAG) ====================
// Mirrors startup messages & 20 Hz telemetry to both ESP32-S3 USB-C ports (non-blocking).
#if SOC_USB_SERIAL_JTAG_SUPPORTED
static HWCDC usbLog;
#endif

static void initLogSerial() {
    Serial.begin(115200);
#if SOC_USB_SERIAL_JTAG_SUPPORTED
    usbLog.begin();
    usbLog.setTxTimeoutMs(1);
#endif
}

static void logPrintln(const char *s) {
    Serial.println(s);
#if SOC_USB_SERIAL_JTAG_SUPPORTED
    if (usbLog.isConnected()) usbLog.println(s);
#endif
}

static void logPrintf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void logPrintf(const char *fmt, ...) {
    char buf[192];
    va_list args;
    va_start(args, fmt);
    int len = vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    if (len <= 0) return;
    size_t n = ((size_t)len < sizeof(buf)) ? (size_t)len : (sizeof(buf) - 1);
    Serial.write((const uint8_t *)buf, n);
#if SOC_USB_SERIAL_JTAG_SUPPORTED
    if (usbLog.isConnected()) usbLog.write((const uint8_t *)buf, n);
#endif
}

// ==================== PIN DEFINITIONS (ESP32-S3-N16R8) ====================
// DFRobot Gravity BMI160 (SEN0250) on dedicated I2C1 / Wire1 (Core 1)
// Wire: + -> 3.3V (NOT 5V, onboard level-shifter pulls SDA/SCL to VIN), - -> GND,
//       D (SDA) -> GPIO 11, C (SCL) -> GPIO 12, INT1 -> GPIO 9 (CSB & SDO pulled high on-board -> 0x69)
constexpr int PIN_IMU_SDA  = 11;
constexpr int PIN_IMU_SCL  = 12;
constexpr int PIN_IMU_INT1 = 9;

// TB6612FNG
constexpr int PIN_PWMA = 4;
constexpr int PIN_AIN1 = 5;
constexpr int PIN_AIN2 = 6;
constexpr int PIN_PWMB = 7;
constexpr int PIN_BIN1 = 15;
constexpr int PIN_BIN2 = 16;
constexpr int PIN_STBY = 17;

// Quadrature Encoders (3.3V powered)
constexpr int PIN_ENC_L_A = 18;
constexpr int PIN_ENC_L_B = 21;
constexpr int PIN_ENC_R_A = 38;
constexpr int PIN_ENC_R_B = 39;

// INA226 (I2C0, polled at 20 Hz in Arduino loop)
constexpr int PIN_I2C_SDA = 41;
constexpr int PIN_I2C_SCL = 42;

// ==================== TIMING & PHYSICAL PARAMETERS ====================
constexpr float  FS_IMU      = 800.0f;         // BMI160 I2C1 + Biquad + Attitude KF (Hz)
constexpr float  DT_IMU      = 1.0f / FS_IMU;  // 0.00125 s
constexpr double TS_CTRL     = 0.0025;         // 400 Hz LQI + Velocity KF (2:1 decimation)
constexpr uint32_t IMU_DRDY_TIMEOUT_MS = 50;   // Failsafe motor cutoff if IMU stops firing
constexpr int      IMU_MAX_CONSEC_FAILS = 10;  // Failsafe cutoff after 10 bad I2C reads (~12.5 ms)

constexpr double M_BODY      = 0.55;           // Body mass excl. wheels (kg)
constexpr double M_WHEEL     = 0.035;          // Single 65x26 mm wheel + hub mass (kg)
constexpr double R_WHEEL     = 0.0325;         // Wheel radius (m) -> 65 mm diameter
constexpr double HALF_TRACK  = 0.090;          // Half wheel-to-wheel track (m) -> 180 mm track
constexpr double L_COM       = 0.064;          // Axle-to-CoM height (m) with top-mounted 3S 18650 pack
constexpr double I_BODY      = 0.0020;         // Body pitch inertia at CoM (kg*m^2) with top 3S pack
constexpr double I_ROTOR_REFL = 5.0e-5;        // Reflected 1:46.8 motor rotor inertia per wheel (kg*m^2)
constexpr double I_WHEEL     = 0.5 * M_WHEEL * R_WHEEL * R_WHEEL + I_ROTOR_REFL;
constexpr double R_MOTOR     = 16.0;           // Effective resistance incl. 1:46.8 gearbox losses (calibrated from floor tests)
constexpr double KT_MOTOR    = 0.88;           // 12V 130 RPM (13.6 rad/s no-load) -> Ke = 0.88 V/(rad/s)
constexpr double EMF_COMP_FRAC = 0.65;         // Partial back-EMF decoupling before DARE (prevents fighting 1:46.8 viscous damping & cuts HF resonance gain 3.3x)
constexpr double GRAVITY     = 9.81;

// 4x quadrature CPR: 11 PPR * 4 * 46.8 = 2059.2 (130 RPM JGA25-370, 1:46.8)
constexpr float CPR_WHEEL       = 2059.2f;
constexpr float METERS_PER_TICK = (2.0f * (float)M_PI * (float)R_WHEEL) / CPR_WHEEL;

// Set true if 'l' in hw_test spins the wheel on your RIGHT when facing the +th forward direction
constexpr bool  SWAP_LR_SIDE   = false;
constexpr int   LEFT_ENC_SIGN  = SWAP_LR_SIDE ? -1 :  1;
constexpr int   RIGHT_ENC_SIGN = SWAP_LR_SIDE ?  1 : -1;
// BMI160 mounted flat face-up (+Z up) rotated 180 deg around Z -> negate X & Y axes (+Z yaw unchanged)
constexpr float IMU_XY_SIGN    = -1.0f;

struct MotorChannel {
    int in1;
    int in2;
    int pwm;
    int sign;
};

constexpr MotorChannel MOTOR_L = SWAP_LR_SIDE
    ? MotorChannel{ PIN_BIN1, PIN_BIN2, PIN_PWMB, -1 }
    : MotorChannel{ PIN_AIN1, PIN_AIN2, PIN_PWMA,  1 };
constexpr MotorChannel MOTOR_R = SWAP_LR_SIDE
    ? MotorChannel{ PIN_AIN1, PIN_AIN2, PIN_PWMA,  1 }
    : MotorChannel{ PIN_BIN1, PIN_BIN2, PIN_PWMB, -1 };

// ==================== LQI, FILTER, BATTERY & GAMEPAD SETTINGS ====================
// 1 = Tight standstill hold (minimal in-place jitter), 0 = Snappier balanced driving
#define TUNING_PRESET_STANDSTILL 1

constexpr int   LQI_STATES         = 5;        // [pos, vel, theta, thetaDot, int_pos]
#if TUNING_PRESET_STANDSTILL
constexpr float Q_DIAG[LQI_STATES] = { 200.0f, 10.0f, 600.0f, 1.0f, 65.0f };
constexpr float R_WEIGHT           = 8.0f;
#else
constexpr float Q_DIAG[LQI_STATES] = { 80.0f, 8.0f, 500.0f, 1.0f, 28.0f };
constexpr float R_WEIGHT           = 7.0f;
#endif
constexpr float MAX_POS_INT_MS     = 3.5f;     // Anti-windup clamp (m*s, ample CoM/slope trim headroom)

constexpr float ACC_LPF_HZ         = 45.0f;
constexpr float GYR_LPF_HZ         = 80.0f;
constexpr float BUTTERWORTH_Q      = 0.70710678f;

constexpr float THETA_OFFSET_RAD   = 0.0f;
constexpr float TILT_CUTOFF_RAD    = 0.65f;    // ~37 deg shutdown
constexpr float REENGAGE_TILT_RAD  = 0.15f;    // ~8.6 deg upright re-arm
constexpr float TILT_PRIO_START_RAD = 0.14f;   // ~8 deg: start relaxing position hold
constexpr float TILT_PRIO_FULL_RAD  = 0.38f;   // ~22 deg: 100% pitch/velocity priority
constexpr float DEADBAND_DUTY      = 0.015f;   // Smooth stiction bias across zero crossing
constexpr float U_DEADBAND_MIN     = 0.50f;    // Smooth ramp window (V) through zero crossing

// 3S 18650 INA226 voltage protection
constexpr float V_BATT_FALLBACK    = 11.4f;    // Used if INA226 fails to respond
constexpr float V_BATT_CUTOFF      = 9.9f;     // 3.3 V/cell undervoltage cutoff
constexpr float V_BATT_SAFE_FLOOR  = 8.5f;     // Guard against divide-by-zero / bad read
constexpr float V_BATT_VALID_MIN   = 6.0f;
constexpr float V_BATT_VALID_MAX   = 14.0f;
constexpr int   LOW_BATT_TICKS     = 30;       // 30 * 50 ms = 1.5 s debounce

// Gamepad & yaw PI limits (130 RPM + 65 mm wheels -> 0.42 m/s no-load @ 11.4 V; cap at 0.25 m/s)
constexpr float MAX_SPEED_MPS      = 0.25f;
constexpr float MAX_ACCEL_MPS2     = 0.50f;
constexpr float MAX_POS_LAG_M      = 0.15f;
constexpr float MAX_VEL_FB_MPS     = 0.20f;    // Cap excess velocity-braking error to prevent shove backflip
constexpr float ACC_1G_LSB         = 16384.0f; // BMI160 ±2g scale (LSB/g) for upright accZ check
constexpr float ACC_MPS2_TO_LSB    = ACC_1G_LSB / (float)GRAVITY;
constexpr float ACC_LSB_TO_MPS2    = (float)GRAVITY / ACC_1G_LSB;
constexpr float ATT_KF_R_BASE      = 0.08f;    // Nominal pitch-accel variance (~1.2 s recovery vs old 3.8 s)
constexpr float ATT_KF_R_DYN       = 18.0f;    // Dynamic variance gain during linear accel / shove impacts
constexpr float GYRO_Z_TO_Y_LEAK_INIT = -0.013f; // Initial BMI160 Z->Y gyro cross-coupling (adapts real-time in 3-state KF)
constexpr float MAX_GYRO_LEAK      = 0.15f;    // Physical clamp on real-time learned gyro Z->Y leak (~+-8.5 deg)
constexpr float ATT_KF_Q_LEAK      = 1.0e-6f;  // Slow online leak drift tracking while actively turning
constexpr float ATT_KF_P_LEAK_INIT = 1.6e-3f;  // Initial 1-sigma +-2.3 deg uncertainty (learns exact leak in 1-2 turns)
constexpr float ATT_KF_P_LEAK_MAX  = 2.5e-3f;  // Covariance cap (prevents windup)
constexpr float ATT_KF_LEAK_TILT_MAX = 0.25f;  // Only adapt leak while upright (< ~14 deg) and balancing
constexpr float ATT_KF_LEAK_YAW_MIN  = 0.15f;  // Add Q_leak only while turning (> ~8.6 deg/s)
constexpr float A_AXLE_MAX_MPS2    = 12.0f;    // Clamp encoder-derived axle acceleration before gravity compensation
constexpr float POS_INT_VEL_GATE_MPS = 0.035f; // Integrate CoM/slope trim only near rest (not during driving/shoves)
constexpr float POS_INT_DRIVE_DECAY  = 0.996f; // Bleed stale heading-dependent slope trim during drive/turns (~0.6 s tau at 400 Hz)
constexpr float STOP_SETTLE_VEL_MPS  = 0.025f;
constexpr float STOP_SHOVE_DV_MPS    = 0.03f;
constexpr int   STOP_SETTLE_MAX_TICKS = 120;   // Max 0.30 s braking settle window before anchoring pRef
constexpr float MAX_YAW_RADS       = 1.50f;    // Matches 130 RPM + 65 mm wheel MAX_YAW_VOLTS linearly
constexpr float KP_YAW_RATE        = 1.40f;
constexpr float KI_YAW_RATE        = 3.50f;
constexpr float KP_YAW_HOLD        = 4.00f;    // Calm heading-lock P gain when cmd.yaw == 0 (V/rad, backlash-safe)
constexpr float KI_YAW_HOLD        = 3.50f;    // Heading-lock I gain to cancel L/R motor mismatch driving straight
constexpr float KD_YAW_HOLD        = 0.45f;    // Heading-lock D damping on yaw rate (V/(rad/s))
constexpr float MAX_YAW_VOLTS      = 3.50f;
constexpr float MAX_YAW_INT_RAD    = 1.50f;    // Active-turn yaw PI anti-windup clamp (rad)
constexpr float MAX_YAW_HOLD_INT   = 0.80f;    // Heading-lock integral anti-windup clamp (rad*s -> up to 2.8 V trim)
constexpr float YAW_RAD_PER_TICK_DIFF = METERS_PER_TICK / (2.0f * (float)HALF_TRACK);
constexpr float YAW_KF_Q_ANGLE     = 1.0e-5f;  // Yaw angle process noise (rad^2/s)
constexpr float YAW_KF_Q_BIAS      = 1.0e-5f;  // Live Z-gyro bias drift tracking (rad^2/s^3)
constexpr float YAW_KF_R_BASE      = 0.02f;    // Standstill encoder heading variance (rad^2, backlash-smooth)
constexpr float YAW_KF_R_DYN       = 2.0f;     // Dynamic variance inflation during standstill rocking
constexpr float YAW_ENC_VEL_MAX    = 0.12f;    // Max |vel| (m/s) for standstill encoder yaw fusion
constexpr float YAW_ENC_ACC_MAX    = 2.5f;     // Max |aAxle| (m/s^2) for standstill encoder yaw fusion
constexpr float YAW_ENC_UNLOCK_VEL = 0.22f;    // Unlock encoder anchor on hard shove (wheel-skid guard)
constexpr float YAW_ENC_UNLOCK_ACC = 4.0f;     // Unlock encoder anchor on hard acceleration impact
constexpr float YAW_ENC_LOCK_RATE  = 0.10f;    // Lock encoder anchor once turn brake settles (< ~5.7 deg/s)
constexpr int   YAW_ENC_LOCK_FALLBACK_TICKS = 160; // 0.40 s failsafe lock if large gyro bias prevents settling

constexpr int   PWM_FREQ_HZ        = 25000;
constexpr int   PWM_RES_BITS       = 10;
constexpr int   PWM_MAX            = (1 << PWM_RES_BITS) - 1;

constexpr float   GYRO_LSB_TO_RADS    = ((float)M_PI / 180.0f) / 65.6f; // ±500 dps
constexpr uint8_t BMI160_ADDR_PRIMARY = 0x69;            // DFRobot Gravity SEN0250 default (SDO pulled high)
constexpr uint8_t BMI160_ADDR_ALT     = BMI160_I2C_ADDR; // 0x68 if SDO tied to GND
constexpr uint8_t INA226_ADDR         = 0x40;

// ==================== UTILITIES & DATA TYPES ====================
static inline float clampf(float x, float lo, float hi) {
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

static inline float wrapPi(float a) {
    while (a >  (float)M_PI) a -= 2.0f * (float)M_PI;
    while (a < -(float)M_PI) a += 2.0f * (float)M_PI;
    return a;
}

static inline float tiltPosWeight(float absTheta) {
    return clampf((TILT_PRIO_FULL_RAD - absTheta) / (TILT_PRIO_FULL_RAD - TILT_PRIO_START_RAD), 0.0f, 1.0f);
}

struct ImuSample {
    float gyrP;
    float gyrY;
    float accX;
    float accZ;
};

struct ControlCmd {
    float vel = 0.0f;
    float yaw = 0.0f;
};

struct Telemetry {
    float theta  = 0.0f;
    float pos    = 0.0f;
    float vel    = 0.0f;
    float posInt = 0.0f;
    float u      = 0.0f;
    float yaw    = 0.0f;
    float uYaw   = 0.0f;
    float leak   = GYRO_Z_TO_Y_LEAK_INIT;
};

// ==================== INLINE FPU KALMAN FILTERS ====================
// 3-state linear time-varying Attitude KF: x = [pitch, gyro_bias, gyro_z_to_y_leak]
// Learns exact yaw->pitch gyro cross-coupling in real time directly from pitch accel innovations
// during turns (zero dependence on accY zero-g offset; frozen whenever disarmed or tilted).
struct AttitudeKalman {
    float angle = 0.0f, bias = 0.0f, leak = GYRO_Z_TO_Y_LEAK_INIT;
    float P00 = 1e-4f, P01 = 0.0f, P02 = 0.0f;
    float P11 = 1e-6f, P12 = 0.0f, P22 = ATT_KF_P_LEAK_INIT;
    float Q_angle = 5e-5f, Q_bias = 1e-7f, Q_leak = ATT_KF_Q_LEAK, R_measure = ATT_KF_R_BASE;

    float update(float accelAngle, float gyroPitch, float yawRate, float dt,
                 float rMeas = ATT_KF_R_BASE, bool adaptLeak = false) {
        angle += dt * (gyroPitch - bias - leak * yawRate);

        float f02 = 0.0f;
        if (adaptLeak) {
            f02 = -dt * yawRate;
        } else {
            P02 = 0.0f;
            P12 = 0.0f;
        }

        // Covariance prediction: Pp = F * P * F^T + Q * dt, with F = [[1, -dt, f02], [0, 1, 0], [0, 0, 1]]
        float fp00 = P00 - dt * P01 + f02 * P02;
        float fp01 = P01 - dt * P11 + f02 * P12;
        float fp02 = P02 - dt * P12 + f02 * P22;

        float p00 = fp00 - dt * fp01 + f02 * fp02 + Q_angle * dt;
        float p01 = fp01;
        float p02 = fp02;
        float p11 = P11 + Q_bias * dt;
        float p12 = P12;
        float p22 = P22;
        if (adaptLeak && fabsf(yawRate) > ATT_KF_LEAK_YAW_MIN) {
            p22 = fminf(ATT_KF_P_LEAK_MAX, p22 + Q_leak * dt);
        }

        float S    = p00 + rMeas;
        float invS = 1.0f / S;
        float K0   = p00 * invS;
        float K1   = p01 * invS;
        float K2   = adaptLeak ? (p02 * invS) : 0.0f;
        float y    = accelAngle - angle;
        // Wrap innovation to [-pi, +pi] so tumbles past +-180 deg never corrupt bias
        while (y >  (float)M_PI) y -= 2.0f * (float)M_PI;
        while (y < -(float)M_PI) y += 2.0f * (float)M_PI;

        angle += K0 * y;
        while (angle >  (float)M_PI) angle -= 2.0f * (float)M_PI;
        while (angle < -(float)M_PI) angle += 2.0f * (float)M_PI;
        bias  += K1 * y;
        if (adaptLeak) {
            leak = clampf(leak + K2 * y, -MAX_GYRO_LEAK, MAX_GYRO_LEAK);
        }

        // Exact Joseph-form symmetric covariance update for H = [1, 0, 0]
        float omk0 = 1.0f - K0;
        P00 = fmaxf(1e-12f, omk0 * omk0 * p00 + K0 * K0 * rMeas);
        P01 = omk0 * p01;
        P02 = omk0 * p02;
        P11 = fmaxf(1e-12f, p11 - K1 * p01);
        P12 = p12 - K1 * p02;
        P22 = clampf(p22 - K2 * p02, 1e-8f, ATT_KF_P_LEAK_MAX);
        return angle;
    }
};

// 2-state Yaw KF: x = [yawAngle, yawGyroBias]
// Predicts at 800 Hz from Z-gyro; anchors to cumulative differential encoder heading
// at 400 Hz during standstill holding mode (zero drift + live Z-gyro bias learning).
struct YawKalman {
    float angle = 0.0f, bias = 0.0f;
    float P00 = 1e-4f, P01 = 0.0f, P11 = 2e-4f;
    float Q_angle = YAW_KF_Q_ANGLE, Q_bias = YAW_KF_Q_BIAS;

    void reset(float initAngle, float initBias, bool keepP11 = false) {
        angle = initAngle;
        bias  = initBias;
        P00   = 1e-4f;
        P01   = 0.0f;
        P11   = keepP11 ? fmaxf(P11, 1e-4f) : 2e-4f;
    }

    float predict(float gyroYaw, float dt) {
        angle = wrapPi(angle + dt * (gyroYaw - bias));
        return angle;
    }

    float update(float encYaw, float dt, float rMeas = YAW_KF_R_BASE) {
        float fp00 = P00 - dt * P01;
        float fp01 = P01 - dt * P11;
        float p00  = fp00 - dt * fp01 + Q_angle * dt;
        float p01  = fp01;
        float p11  = P11 + Q_bias * dt;

        float invS = 1.0f / (p00 + rMeas);
        float K0   = p00 * invS;
        float K1   = p01 * invS;
        float y    = wrapPi(encYaw - angle);

        angle = wrapPi(angle + K0 * y);
        bias  = clampf(bias + K1 * y, -0.5f, 0.5f);

        // Exact Joseph-form symmetric covariance update for H = [1, 0]
        float omk0 = 1.0f - K0;
        P00 = fmaxf(1e-12f, omk0 * omk0 * p00 + K0 * K0 * rMeas);
        P01 = omk0 * p01;
        P11 = clampf(p11 - K1 * p01, 1e-12f, 1e-3f);
        return angle;
    }
};

struct VelocityKalman {
    float pos = 0.0f, vel = 0.0f;
    float P00 = 1e-4f, P01 = 0.0f, P10 = 0.0f, P11 = 1e-2f;
    float Q_pos = 1e-6f, Q_vel = 5e-2f, R_pos = 1e-5f;

    float update(float measPos, float dt) {
        pos += dt * vel;
        float p00 = P00 + dt * (P10 + P01) + dt * dt * P11 + Q_pos;
        float p01 = P01 + dt * P11;
        float p10 = P10 + dt * P11;
        float p11 = P11 + Q_vel;

        float S  = p00 + R_pos;
        float K0 = p00 / S;
        float K1 = p10 / S;
        float y  = measPos - pos;

        pos += K0 * y;
        vel += K1 * y;

        P00 = (1.0f - K0) * p00;
        P01 = (1.0f - K0) * p01;
        P10 = p10 - K1 * p00;
        P11 = p11 - K1 * p01;
        return vel;
    }

    void reset(float initPos = 0.0f) {
        pos = initPos;
        vel = 0.0f;
        P00 = 1e-4f;
        P01 = P10 = 0.0f;
        P11 = 1e-2f;
    }
};

// ==================== GLOBALS ====================
alignas(16) float K_lqi[LQI_STATES] = {0};
alignas(16) float coefAcc[5], coefGyr[5];
alignas(16) float wAccX[2] = {0}, wAccZ[2] = {0};
alignas(16) float wGyrP[2] = {0}, wGyrY[2] = {0};

AttitudeKalman attKF;
YawKalman      yawKF;
VelocityKalman velKF;
float yawGyroBias = 0.0f;

struct bmi160_dev bmi160Dev = {};
INA226 ina226(INA226_ADDR, &Wire);

pcnt_unit_handle_t pcntLeft  = nullptr;
pcnt_unit_handle_t pcntRight = nullptr;

TaskHandle_t ctrlTaskHandle = nullptr;

portMUX_TYPE sharedMux = portMUX_INITIALIZER_UNLOCKED;
ControlCmd sharedCmd;
Telemetry  sharedTel;

volatile float vBatt        = V_BATT_FALLBACK;
volatile bool  inaOk        = false;
volatile bool  lowBattFault = false;
volatile bool  isBalancing  = false;

static inline float safeBatteryVoltage() {
    float vb = vBatt;
    return (vb < V_BATT_SAFE_FLOOR) ? V_BATT_SAFE_FLOOR : vb;
}

// ==================== INA226 I2C0 DRIVER (RobTillaart/INA226) ====================
bool initINA226() {
    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, 400000);
    Wire.setTimeOut(5); // Prevent an I2C bus fault from stalling loop/BLE

    if (!ina226.begin()) return false;
    ina226.setAverage(INA226_16_SAMPLES);
    ina226.setBusVoltageConversionTime(INA226_1100_us);
    ina226.setModeBusContinuous();
    return (ina226.getLastError() == 0);
}

bool readValidBatteryVoltage(float &voltsOut) {
    float v = ina226.getBusVoltage();
    if (ina226.getLastError() != 0) return false;
    if (v <= V_BATT_VALID_MIN || v >= V_BATT_VALID_MAX) return false;
    voltsOut = v;
    return true;
}

// ==================== ESP-DSP ACCELERATED 5-STATE LQI DARE SOLVER ====================
static void matMul5Double(const double A[LQI_STATES][LQI_STATES],
                          const double B[LQI_STATES][LQI_STATES],
                          double C[LQI_STATES][LQI_STATES]) {
    for (int i = 0; i < LQI_STATES; ++i) {
        for (int j = 0; j < LQI_STATES; ++j) {
            double sum = 0.0;
            for (int k = 0; k < LQI_STATES; ++k) sum += A[i][k] * B[k][j];
            C[i][j] = sum;
        }
    }
}

void computeLQI_ESPDSP(float K_out[LQI_STATES]) {
    double M_eff = M_BODY + 2.0 * M_WHEEL + (2.0 * I_WHEEL) / (R_WHEEL * R_WHEEL);
    double J_eff = I_BODY + M_BODY * L_COM * L_COM;
    double det   = M_eff * J_eff - (M_BODY * L_COM) * (M_BODY * L_COM);

    double alpha = (2.0 * KT_MOTOR) / R_MOTOR;
    double beta  = (2.0 * KT_MOTOR * KT_MOTOR) / R_MOTOR;
    double betaEff = (1.0 - EMF_COMP_FRAC) * beta; // Decoupled viscous back-EMF for DARE
    double c_p   = (J_eff / R_WHEEL + M_BODY * L_COM) / det;
    double c_th  = (M_eff + M_BODY * L_COM / R_WHEEL) / det;

    // Augmented state x = [pos, vel, theta, thetaDot, int_pos], d(int_pos)/dt = pos
    double Ac[LQI_STATES][LQI_STATES] = {
        {0.0, 1.0, 0.0, 0.0, 0.0},
        {0.0, -c_p * betaEff / R_WHEEL, -(M_BODY * L_COM) * (M_BODY * L_COM) * GRAVITY / det,  c_p * betaEff, 0.0},
        {0.0, 0.0, 0.0, 1.0, 0.0},
        {0.0,  c_th * betaEff / R_WHEEL, M_eff * M_BODY * GRAVITY * L_COM / det,              -c_th * betaEff, 0.0},
        {1.0, 0.0, 0.0, 0.0, 0.0}
    };
    double Bc[LQI_STATES] = { 0.0, c_p * alpha, 0.0, -c_th * alpha, 0.0 };

    // 4th-order Taylor ZOH discretization: Ad = exp(Ac*Ts), Bd = (int_0^Ts exp(Ac*t) dt) * Bc
    double Ad_d[LQI_STATES][LQI_STATES] = {{0}}, term[LQI_STATES][LQI_STATES] = {{0}};
    double next[LQI_STATES][LQI_STATES] = {{0}}, B_acc[LQI_STATES][LQI_STATES] = {{0}};
    for (int i = 0; i < LQI_STATES; ++i) {
        Ad_d[i][i]  = 1.0;
        term[i][i]  = 1.0;
        B_acc[i][i] = TS_CTRL;
    }
    for (int n = 1; n <= 4; ++n) {
        matMul5Double(term, Ac, next);
        double scale = TS_CTRL / (double)n;
        for (int i = 0; i < LQI_STATES; ++i) {
            for (int j = 0; j < LQI_STATES; ++j) {
                term[i][j]  = next[i][j] * scale;
                Ad_d[i][j] += term[i][j];
                if (n < 4) B_acc[i][j] += term[i][j] * (TS_CTRL / (double)(n + 1));
            }
        }
    }

    constexpr int N2 = LQI_STATES * LQI_STATES;
    alignas(16) float Ad[N2], AdT[N2], Bd[LQI_STATES];
    alignas(16) float P[N2] = {0}, PA[N2], AtPA[N2], Kterm[N2];
    alignas(16) float PB[LQI_STATES], AtPB[LQI_STATES], BtPA[LQI_STATES], K[LQI_STATES] = {0};

    for (int i = 0; i < LQI_STATES; ++i) {
        double bd = 0.0;
        for (int j = 0; j < LQI_STATES; ++j) {
            Ad[i * LQI_STATES + j]  = (float)Ad_d[i][j];
            AdT[j * LQI_STATES + i] = (float)Ad_d[i][j];
            bd += B_acc[i][j] * Bc[j];
        }
        Bd[i] = (float)bd;
        P[i * LQI_STATES + i] = Q_DIAG[i];
    }

    for (int iter = 0; iter < 6000; ++iter) {
        dspm_mult_f32(P, Bd, PB, LQI_STATES, LQI_STATES, 1);

        float bt_pb = 0.0f;
        dsps_dotprod_f32(Bd, PB, &bt_pb, LQI_STATES);
        float invS = 1.0f / (R_WEIGHT + bt_pb);

        dspm_mult_f32(P, Ad, PA, LQI_STATES, LQI_STATES, LQI_STATES);
        dspm_mult_f32(AdT, PA, AtPA, LQI_STATES, LQI_STATES, LQI_STATES);
        dspm_mult_f32(AdT, PB, AtPB, LQI_STATES, LQI_STATES, 1);
        dspm_mult_f32(Bd, PA, BtPA, 1, LQI_STATES, LQI_STATES);

        for (int j = 0; j < LQI_STATES; ++j) K[j] = BtPA[j] * invS;

        dspm_mult_f32(AtPB, K, Kterm, LQI_STATES, 1, LQI_STATES);

        float maxDiff = 0.0f, maxVal = 1.0f;
        for (int i = 0; i < LQI_STATES; ++i) {
            for (int j = i; j < LQI_STATES; ++j) {
                float q_ij = (i == j) ? Q_DIAG[i] : 0.0f;
                float v1   = q_ij + AtPA[i * LQI_STATES + j] - Kterm[i * LQI_STATES + j];
                float v2   = q_ij + AtPA[j * LQI_STATES + i] - Kterm[j * LQI_STATES + i];
                float sym  = 0.5f * (v1 + v2);

                float diff = fabsf(sym - P[i * LQI_STATES + j]);
                if (diff > maxDiff) maxDiff = diff;
                if (fabsf(sym) > maxVal) maxVal = fabsf(sym);

                P[i * LQI_STATES + j] = sym;
                P[j * LQI_STATES + i] = sym;
            }
        }
        if (maxDiff < 1e-5f * maxVal) break;
    }

    for (int i = 0; i < LQI_STATES; ++i) K_out[i] = K[i];
    // Fold inner partial back-EMF loop u_emf = EMF_COMP_FRAC * (KT/r * v - KT * thetaDot) into u = -K_out * x
    K_out[1] -= (float)(EMF_COMP_FRAC * (KT_MOTOR / R_WHEEL));
    K_out[3] += (float)(EMF_COMP_FRAC * KT_MOTOR);
}

// ==================== BMI160 I2C1 DRIVER (800 HZ ODR, Bosch BMI160_SensorAPI) ====================
static int8_t bmiI2cRead(uint8_t devAddr, uint8_t regAddr, uint8_t *data, uint16_t len) {
    Wire1.beginTransmission(devAddr);
    Wire1.write(regAddr);
    if (Wire1.endTransmission(false) != 0) return BMI160_E_COM_FAIL;

    size_t got = Wire1.requestFrom(devAddr, (size_t)len, true);
    if (got != (size_t)len) return BMI160_E_COM_FAIL;

    for (uint16_t i = 0; i < len; ++i) {
        data[i] = (uint8_t)Wire1.read();
    }
    return BMI160_OK;
}

static int8_t bmiI2cWrite(uint8_t devAddr, uint8_t regAddr, uint8_t *data, uint16_t len) {
    Wire1.beginTransmission(devAddr);
    Wire1.write(regAddr);
    if (Wire1.write(data, len) != len) return BMI160_E_COM_FAIL;
    return (Wire1.endTransmission(true) == 0) ? BMI160_OK : BMI160_E_COM_FAIL;
}

static void bmiDelayMs(uint32_t periodMs) {
    delay(periodMs);
}

bool initBMI160() {
    // Dedicated I2C1 bus at 400 kHz Fast-Mode (isolated from Core 0 INA226 on I2C0)
    if (!Wire1.begin(PIN_IMU_SDA, PIN_IMU_SCL, 400000)) return false;
    Wire1.setTimeOut(2); // Keep balance loop bounded if a bus glitch occurs
    delay(10);

    bmi160Dev.intf     = BMI160_I2C_INTF;
    bmi160Dev.read     = bmiI2cRead;
    bmi160Dev.write    = bmiI2cWrite;
    bmi160Dev.delay_ms = bmiDelayMs;

    // Auto-detect DFRobot Gravity default (0x69) or SDO=GND (0x68)
    bmi160Dev.id = BMI160_ADDR_PRIMARY;
    if (bmi160_init(&bmi160Dev) != BMI160_OK) {
        bmi160Dev.id = BMI160_ADDR_ALT;
        if (bmi160_init(&bmi160Dev) != BMI160_OK) return false;
    }
    logPrintf("BMI160 I2C1 OK at 0x%02X\n", bmi160Dev.id);

    // 800 Hz ODR: Accel OSR4 ±2g, Gyro OSR2 ±500 dps
    bmi160Dev.accel_cfg.odr   = BMI160_ACCEL_ODR_800HZ;
    bmi160Dev.accel_cfg.range = BMI160_ACCEL_RANGE_2G;
    bmi160Dev.accel_cfg.bw    = BMI160_ACCEL_BW_OSR4_AVG1;
    bmi160Dev.accel_cfg.power = BMI160_ACCEL_NORMAL_MODE;

    bmi160Dev.gyro_cfg.odr    = BMI160_GYRO_ODR_800HZ;
    bmi160Dev.gyro_cfg.range  = BMI160_GYRO_RANGE_500_DPS;
    bmi160Dev.gyro_cfg.bw     = BMI160_GYRO_BW_OSR2_MODE;
    bmi160Dev.gyro_cfg.power  = BMI160_GYRO_NORMAL_MODE;

    if (bmi160_set_sens_conf(&bmi160Dev) != BMI160_OK) return false;

    struct bmi160_int_settg intCfg   = {};
    intCfg.int_channel               = BMI160_INT_CHANNEL_1;
    intCfg.int_type                  = BMI160_ACC_GYRO_DATA_RDY_INT;
    intCfg.int_pin_settg.output_en   = BMI160_ENABLE;
    intCfg.int_pin_settg.output_mode = BMI160_DISABLE; // Push-pull
    intCfg.int_pin_settg.output_type = BMI160_ENABLE;  // Active-high
    intCfg.int_pin_settg.edge_ctrl   = BMI160_DISABLE; // Level trigger (non-latched DRDY)
    intCfg.int_pin_settg.input_en    = BMI160_DISABLE;
    intCfg.int_pin_settg.latch_dur   = BMI160_LATCH_DUR_NONE;

    return (bmi160_set_int_config(&intCfg, &bmi160Dev) == BMI160_OK);
}

static bool readFilteredIMU(ImuSample &out) {
    struct bmi160_sensor_data accel = {}, gyro = {};
    if (bmi160_get_sensor_data(BMI160_ACCEL_SEL | BMI160_GYRO_SEL, &accel, &gyro, &bmi160Dev) != BMI160_OK) {
        return false;
    }
    // Reject impossible all-zero burst (indicates stuck-low I2C SDA line)
    if (accel.x == 0 && accel.y == 0 && accel.z == 0 &&
        gyro.x == 0 && gyro.y == 0 && gyro.z == 0) {
        return false;
    }

    float inGyrP = IMU_XY_SIGN * (float)gyro.y * GYRO_LSB_TO_RADS;
    float inGyrY = (float)gyro.z * GYRO_LSB_TO_RADS;
    float inAccX = IMU_XY_SIGN * (float)accel.x;
    float inAccZ = (float)accel.z;

    dsps_biquad_f32(&inGyrP, &out.gyrP, 1, coefGyr, wGyrP);
    dsps_biquad_f32(&inGyrY, &out.gyrY, 1, coefGyr, wGyrY);
    dsps_biquad_f32(&inAccX, &out.accX, 1, coefAcc, wAccX);
    dsps_biquad_f32(&inAccZ, &out.accZ, 1, coefAcc, wAccZ);
    return true;
}

static void calibrateIMU() {
    // Prime biquad delay lines and estimate stationary gyro biases + initial pitch (~1 s at 800 Hz).
    // Retry automatically if the robot is bumped/moved during calibration so bias is never corrupted.
    constexpr int   CAL_SAMPLES     = 800;
    constexpr int   PRIME_SKIP      = 100;
    constexpr float MAX_STILL_P2P   = 0.15f; // ~8.6 deg/s max peak-to-peak gyro motion while still
    constexpr int   MAX_CAL_ATTEMPTS = 5;

    for (int attempt = 1; attempt <= MAX_CAL_ATTEMPTS; ++attempt) {
        double sumGyrP = 0.0, sumGyrY = 0.0, sumAccAngle = 0.0;
        float minP =  1e9f, maxP = -1e9f;
        float minY =  1e9f, maxY = -1e9f;
        int count = 0;

        for (int i = 0; i < CAL_SAMPLES; ++i) {
            ImuSample s = {};
            if (readFilteredIMU(s) && i >= PRIME_SKIP) {
                sumGyrP     += (double)s.gyrP;
                sumGyrY     += (double)s.gyrY;
                // Right-handed BMI160 (+X fwd, +Y left, +Z up): +pitch gives +gyrY and -accX
                sumAccAngle += atan2(-(double)s.accX, (double)s.accZ) - THETA_OFFSET_RAD;
                if (s.gyrP < minP) minP = s.gyrP;
                if (s.gyrP > maxP) maxP = s.gyrP;
                if (s.gyrY < minY) minY = s.gyrY;
                if (s.gyrY > maxY) maxY = s.gyrY;
                ++count;
            }
            delayMicroseconds(1250);
        }

        if (count > 0) {
            attKF.bias  = (float)(sumGyrP / count);
            attKF.angle = (float)(sumAccAngle / count);
            yawGyroBias = (float)(sumGyrY / count);
            yawKF.reset(0.0f, yawGyroBias);
            if ((maxP - minP) <= MAX_STILL_P2P && (maxY - minY) <= MAX_STILL_P2P) {
                logPrintf("IMU cal OK (pitch=%.2fdeg, bP=%.4f, bY=%.4f rad/s)\n",
                          attKF.angle * 57.2958f, attKF.bias, yawGyroBias);
                return;
            }
            logPrintf("IMU moved during cal (%d/%d) — hold robot still...\n", attempt, MAX_CAL_ATTEMPTS);
        }
        delay(200);
    }
    logPrintln("IMU cal finished after max retries.");
}

// ==================== HARDWARE PCNT QUADRATURE ====================
static pcnt_unit_handle_t initPCNTUnit(int pinA, int pinB) {
    pcnt_unit_handle_t unit = nullptr;
    pcnt_unit_config_t ucfg = {};
    ucfg.low_limit  = -30000;
    ucfg.high_limit =  30000;
    ESP_ERROR_CHECK(pcnt_new_unit(&ucfg, &unit));

    pcnt_glitch_filter_config_t fcfg = {};
    fcfg.max_glitch_ns = 1000;
    ESP_ERROR_CHECK(pcnt_unit_set_glitch_filter(unit, &fcfg));

    pcnt_chan_config_t cfgA = {};
    cfgA.edge_gpio_num  = pinA;
    cfgA.level_gpio_num = pinB;
    pcnt_channel_handle_t chA = nullptr;
    ESP_ERROR_CHECK(pcnt_new_channel(unit, &cfgA, &chA));

    pcnt_chan_config_t cfgB = {};
    cfgB.edge_gpio_num  = pinB;
    cfgB.level_gpio_num = pinA;
    pcnt_channel_handle_t chB = nullptr;
    ESP_ERROR_CHECK(pcnt_new_channel(unit, &cfgB, &chB));

    ESP_ERROR_CHECK(pcnt_channel_set_edge_action(chA, PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE));
    ESP_ERROR_CHECK(pcnt_channel_set_level_action(chA, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE));
    ESP_ERROR_CHECK(pcnt_channel_set_edge_action(chB, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE));
    ESP_ERROR_CHECK(pcnt_channel_set_level_action(chB, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE));

    // Enable internal pull-ups for open-collector Hall encoder outputs
    gpio_pullup_en((gpio_num_t)pinA);
    gpio_pullup_en((gpio_num_t)pinB);

    ESP_ERROR_CHECK(pcnt_unit_enable(unit));
    ESP_ERROR_CHECK(pcnt_unit_clear_count(unit));
    ESP_ERROR_CHECK(pcnt_unit_start(unit));
    return unit;
}

static void initEncoders() {
    if (SWAP_LR_SIDE) {
        pcntLeft  = initPCNTUnit(PIN_ENC_R_A, PIN_ENC_R_B);
        pcntRight = initPCNTUnit(PIN_ENC_L_A, PIN_ENC_L_B);
    } else {
        pcntLeft  = initPCNTUnit(PIN_ENC_L_A, PIN_ENC_L_B);
        pcntRight = initPCNTUnit(PIN_ENC_R_A, PIN_ENC_R_B);
    }
}

static void readEncoderDeltas(int &dL, int &dR) {
    pcnt_unit_get_count(pcntLeft,  &dL);
    pcnt_unit_clear_count(pcntLeft);
    pcnt_unit_get_count(pcntRight, &dR);
    pcnt_unit_clear_count(pcntRight);
}

// ==================== TB6612FNG ACTUATOR ====================
static void initMotors() {
    pinMode(PIN_AIN1, OUTPUT);
    pinMode(PIN_AIN2, OUTPUT);
    pinMode(PIN_BIN1, OUTPUT);
    pinMode(PIN_BIN2, OUTPUT);
    pinMode(PIN_STBY, OUTPUT);
    digitalWrite(PIN_STBY, LOW);

    ledcAttach(PIN_PWMA, PWM_FREQ_HZ, PWM_RES_BITS);
    ledcAttach(PIN_PWMB, PWM_FREQ_HZ, PWM_RES_BITS);
    ledcWrite(PIN_PWMA, 0);
    ledcWrite(PIN_PWMB, 0);
}

static void driveMotor(const MotorChannel &ch, float voltage, float vb) {
    float v    = voltage * (float)ch.sign;
    float absV = fabsf(v);
    float bias = DEADBAND_DUTY * clampf(absV / U_DEADBAND_MIN, 0.0f, 1.0f);
    float duty = clampf((absV / vb) + bias, 0.0f, 1.0f);

    if (v >= 0.0f) {
        digitalWrite(ch.in1, HIGH);
        digitalWrite(ch.in2, LOW);
    } else {
        digitalWrite(ch.in1, LOW);
        digitalWrite(ch.in2, HIGH);
    }
    ledcWrite(ch.pwm, (uint32_t)lroundf(duty * (float)PWM_MAX));
}

static void stopMotors() {
    digitalWrite(PIN_STBY, LOW);
    ledcWrite(PIN_PWMA, 0);
    ledcWrite(PIN_PWMB, 0);
    digitalWrite(PIN_AIN1, LOW);
    digitalWrite(PIN_AIN2, LOW);
    digitalWrite(PIN_BIN1, LOW);
    digitalWrite(PIN_BIN2, LOW);
}

// ==================== 800 HZ IMU / 400 HZ LQI TASK (CORE 1) ====================
void IRAM_ATTR imuDrdyISR() {
    BaseType_t hpw = pdFALSE;
    vTaskNotifyGiveFromISR(ctrlTaskHandle, &hpw);
    if (hpw) portYIELD_FROM_ISR();
}

void controlTask(void*) {
    int64_t totalTicksL = 0, totalTicksR = 0, yawEncRefTicksDiff = 0;
    float vRef = 0.0f, pRef = 0.0f, posInt = 0.0f, yawInt = 0.0f, prevCmdYaw = 0.0f;
    float yawHoldInt = 0.0f, yawAngle = 0.0f, yawRef = 0.0f, yawRateEnc = 0.0f, yawEncLockAngle = 0.0f;
    float prevVel = 0.0f, aAxle = 0.0f, settlePeakV = 0.0f;
    bool wasDriving = false, yawEncLocked = false;
    int settleTicks = 0, yawUnlockTicks = 0;
    uint8_t decim = 0;
    int lowZTicks = 0;
    int imuFailCount = 0;
    const float dtCtrl = (float)TS_CTRL;
    const float maxDv  = MAX_ACCEL_MPS2 * dtCtrl;
    alignas(16) float err[LQI_STATES] = {0};

    auto disarm = [&](float initPos) {
        stopMotors();
        isBalancing = false;
        totalTicksL = totalTicksR = yawEncRefTicksDiff = 0;
        vRef = pRef = posInt = yawInt = prevCmdYaw = 0.0f;
        yawHoldInt = yawAngle = yawRef = yawRateEnc = yawEncLockAngle = 0.0f;
        yawKF.reset(0.0f, yawKF.bias, true);
        prevVel = aAxle = settlePeakV = 0.0f;
        wasDriving = yawEncLocked = false;
        settleTicks = yawUnlockTicks = 0;
        velKF.reset(initPos);
    };

    while (true) {
        if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(IMU_DRDY_TIMEOUT_MS)) == 0) {
            // Failsafe: stop motors if IMU DRDY interrupt stops arriving; clear any unread DRDY latch
            disarm((float)R_WHEEL * attKF.angle);
            ImuSample dummy = {};
            readFilteredIMU(dummy);
            continue;
        }

        // 1. 800 Hz BMI160 I2C1 burst read + Butterworth biquads
        ImuSample imu = {};
        if (!readFilteredIMU(imu)) {
            if (++imuFailCount >= IMU_MAX_CONSEC_FAILS) {
                disarm((float)R_WHEEL * attKF.angle);
            }
            continue;
        }
        imuFailCount = 0;

        // 2. 800 Hz 3-state Attitude Kalman (real-time gyro Z->Y leak learning) + 2-state Yaw KF predict
        float yawRate = imu.gyrY - yawKF.bias;
        if (isBalancing) {
            yawAngle = yawKF.predict(imu.gyrY, DT_IMU);
        }

        // Subtract encoder-derived axle acceleration from proper gravity and inflate R during accel/impacts
        float axGrav = imu.accX;
        float azGrav = imu.accZ;
        float rMeas  = ATT_KF_R_BASE;
        if (isBalancing) {
            float aUse   = clampf(aAxle, -A_AXLE_MAX_MPS2, A_AXLE_MAX_MPS2);
            float aLsb   = aUse * ACC_MPS2_TO_LSB;
            axGrav      -= aLsb * cosf(attKF.angle);
            azGrav      -= aLsb * sinf(attKF.angle);
            float accMagErr = fabsf(hypotf(imu.accX, imu.accZ) * ACC_LSB_TO_MPS2 - (float)GRAVITY);
            rMeas = ATT_KF_R_BASE + ATT_KF_R_DYN * (aUse * aUse + accMagErr * accMagErr);
        }
        float accAngle  = atan2f(-axGrav, azGrav) - THETA_OFFSET_RAD;
        bool  adaptLeak = isBalancing && (fabsf(attKF.angle) < ATT_KF_LEAK_TILT_MAX) && (imu.accZ > 0.80f * ACC_1G_LSB);
        float theta     = attKF.update(accAngle, imu.gyrP, yawRate, DT_IMU, rMeas, adaptLeak);
        float thetaDot  = imu.gyrP - attKF.bias - attKF.leak * yawRate;

        // 3. Decimate 2:1 -> 400 Hz PCNT + Velocity Kalman + LQI
        decim ^= 1;
        if (decim) continue;

        int dL = 0, dR = 0;
        readEncoderDeltas(dL, dR);
        int dLSigned = dL * LEFT_ENC_SIGN;
        int dRSigned = dR * RIGHT_ENC_SIGN;
        totalTicksL += (int64_t)dLSigned;
        totalTicksR += (int64_t)dRSigned;

        // Convert relative wheel-encoder travel into world axle position (removes chassis-pitch coupling)
        float encPos = 0.5f * (float)(totalTicksL + totalTicksR) * METERS_PER_TICK;
        float pos    = encPos + (float)R_WHEEL * theta;
        float vel    = velKF.update(pos, dtCtrl);
        aAxle        = 0.95f * aAxle + 0.05f * ((vel - prevVel) / dtCtrl);
        prevVel      = vel;
        float yawRateEncRaw = ((float)(dRSigned - dLSigned) * METERS_PER_TICK) / (2.0f * (float)HALF_TRACK * dtCtrl);
        yawRateEnc = 0.95f * yawRateEnc + 0.05f * yawRateEncRaw;

        portENTER_CRITICAL(&sharedMux);
        ControlCmd cmd = sharedCmd;
        portEXIT_CRITICAL(&sharedMux);

        // Disarm on pitch cutoff, low battery, or sustained sideways/upside-down fall (50 ms debounce)
        if (imu.accZ < 0.35f * ACC_1G_LSB) {
            ++lowZTicks;
        } else {
            lowZTicks = 0;
        }

        float uBal = 0.0f;
        float uYaw = 0.0f;
        if (lowBattFault || fabsf(theta) > TILT_CUTOFF_RAD || lowZTicks >= 20) {
            disarm((float)R_WHEEL * theta);
        } else {
            if (!isBalancing && fabsf(theta) < REENGAGE_TILT_RAD && imu.accZ > 0.80f * ACC_1G_LSB) {
                digitalWrite(PIN_STBY, HIGH);
                isBalancing = true;
                vRef   = 0.0f;
                pRef   = pos;
                posInt = 0.0f;
                yawInt = 0.0f;
                yawHoldInt  = 0.0f;
                yawKF.reset(0.0f, yawKF.bias, true);
                yawAngle    = 0.0f;
                yawRef      = 0.0f;
                yawRateEnc  = 0.0f;
                yawEncLocked       = false;
                yawEncRefTicksDiff = 0;
                yawEncLockAngle    = 0.0f;
                yawUnlockTicks     = 0;
                wasDriving  = false;
                settleTicks = 0;
                settlePeakV = 0.0f;
                aAxle       = 0.0f;
                prevVel     = vel;
            }
            if (isBalancing) {
                vRef += clampf(cmd.vel - vRef, -maxDv, maxDv);
                if (fabsf(vRef) > 0.005f) {
                    // Pure velocity-tracking while driving (zero position-lag fight, zero posInt windup)
                    wasDriving  = true;
                    settleTicks = 0;
                    settlePeakV = fabsf(vel);
                    pRef        = pos;
                } else if (wasDriving) {
                    // Track pos while decelerating to halt; anchor immediately if settled or shoved mid-stop
                    ++settleTicks;
                    float absV = fabsf(vel);
                    if (absV < STOP_SETTLE_VEL_MPS ||
                        absV > settlePeakV + STOP_SHOVE_DV_MPS ||
                        settleTicks >= STOP_SETTLE_MAX_TICKS) {
                        wasDriving = false;
                    } else {
                        pRef = pos;
                        if (absV < settlePeakV) settlePeakV = absV;
                    }
                }

                // Tilt-priority scaling + clamped excess velocity-braking error (full back-EMF preserved)
                bool  holdingSpot = !wasDriving;
                float posWeight   = tiltPosWeight(fabsf(theta));
                float posErr      = clampf(pos - pRef, -MAX_POS_LAG_M, MAX_POS_LAG_M);
                float velErrRaw   = vel - vRef;
                float velErrFb    = clampf(velErrRaw, -MAX_VEL_FB_MPS, MAX_VEL_FB_MPS);
                err[0] = posWeight * posErr;
                err[1] = velErrFb;
                err[2] = theta;
                err[3] = thetaDot;
                err[4] = posWeight * posInt;

                float kx = 0.0f;
                dsps_dotprod_f32(K_lqi, err, &kx, LQI_STATES);
                float uEmf = (float)(KT_MOTOR / R_WHEEL) * (vRef + (velErrRaw - velErrFb));
                uBal = uEmf - kx;

                // Integrate CoM/slope trim at rest; bleed stale heading-dependent slope trim while driving or turning
                float vb = safeBatteryVoltage();
                bool balSaturated   = (fabsf(uBal) >= vb);
                bool turningInPlace = (fabsf(cmd.yaw) >= 1e-4f);
                if (holdingSpot && !turningInPlace && fabsf(vel) < POS_INT_VEL_GATE_MPS &&
                    (!balSaturated || (uBal * posErr < 0.0f))) {
                    posInt = clampf(posInt + posWeight * posErr * dtCtrl, -MAX_POS_INT_MS, MAX_POS_INT_MS);
                } else if (fabsf(vRef) > 0.01f || turningInPlace) {
                    posInt *= POS_INT_DRIVE_DECAY;
                }

                // 400 Hz YawKalman standstill encoder-heading anchor (zero heading drift + live Z-gyro bias learning)
                bool hardDisturbance = (fabsf(vel) > YAW_ENC_UNLOCK_VEL || fabsf(theta) > ATT_KF_LEAK_TILT_MAX ||
                                        fabsf(aAxle) > YAW_ENC_UNLOCK_ACC || imu.accZ <= 0.80f * ACC_1G_LSB);
                if (!holdingSpot || turningInPlace || hardDisturbance) {
                    yawEncLocked   = false;
                    yawUnlockTicks = 0;
                } else {
                    bool calmForEnc = (fabsf(vel) < YAW_ENC_VEL_MAX && fabsf(aAxle) < YAW_ENC_ACC_MAX);
                    if (!yawEncLocked) {
                        if (calmForEnc) {
                            ++yawUnlockTicks;
                            if (fabsf(yawRateEnc) < YAW_ENC_LOCK_RATE || yawUnlockTicks >= YAW_ENC_LOCK_FALLBACK_TICKS) {
                                yawEncRefTicksDiff = totalTicksR - totalTicksL;
                                yawEncLockAngle    = yawKF.angle;
                                yawEncLocked       = true;
                                yawUnlockTicks     = 0;
                            }
                        }
                    } else if (calmForEnc) {
                        int64_t dTicksYaw  = (totalTicksR - totalTicksL) - yawEncRefTicksDiff;
                        float   encYawMeas = wrapPi(yawEncLockAngle + (float)dTicksYaw * YAW_RAD_PER_TICK_DIFF);
                        float   rYaw       = YAW_KF_R_BASE + YAW_KF_R_DYN * (vel * vel + 0.05f * aAxle * aAxle);
                        yawAngle    = yawKF.update(encYawMeas, dtCtrl, rYaw);
                        yawGyroBias = yawKF.bias;
                        yawRate     = imu.gyrY - yawKF.bias;
                    }
                }

                float yawLimit = fminf(MAX_YAW_VOLTS, fmaxf(0.0f, vb - fabsf(uBal)));
                if (fabsf(cmd.yaw) >= 1e-4f) {
                    // Active turn command: Yaw Rate PI + back-EMF feedforward; yawRef tracks heading
                    yawRef     = yawAngle;
                    yawHoldInt = 0.0f;
                    float yawErr  = cmd.yaw - yawRate;
                    float uYawFf  = (float)(KT_MOTOR * HALF_TRACK / R_WHEEL) * cmd.yaw;
                    float uYawRaw = uYawFf + KP_YAW_RATE * yawErr + KI_YAW_RATE * yawInt;
                    uYaw          = clampf(uYawRaw, -yawLimit, yawLimit);

                    bool yawSaturated = (fabsf(uYawRaw) > yawLimit);
                    if (!yawSaturated || (uYawRaw * yawErr < 0.0f)) {
                        yawInt = clampf(yawInt + yawErr * dtCtrl, -MAX_YAW_INT_RAD, MAX_YAW_INT_RAD);
                    }
                } else {
                    // Yaw command == 0: lock exact heading where turning stopped (or startup heading)
                    if (fabsf(prevCmdYaw) >= 1e-4f) {
                        yawInt     = 0.0f;
                        yawHoldInt = 0.0f;
                        yawRef     = yawAngle;
                    }
                    float yawAngErr = wrapPi(yawRef - yawAngle);
                    float uYawRaw   = KP_YAW_HOLD * yawAngErr + KI_YAW_HOLD * yawHoldInt - KD_YAW_HOLD * yawRate;
                    uYaw            = clampf(uYawRaw, -yawLimit, yawLimit);

                    bool yawSaturated = (fabsf(uYawRaw) > yawLimit);
                    if (!yawSaturated || (uYawRaw * yawAngErr < 0.0f)) {
                        yawHoldInt = clampf(yawHoldInt + yawAngErr * dtCtrl, -MAX_YAW_HOLD_INT, MAX_YAW_HOLD_INT);
                    }
                }
                prevCmdYaw = cmd.yaw;

                driveMotor(MOTOR_L, uBal - uYaw, vb);
                driveMotor(MOTOR_R, uBal + uYaw, vb);
            }
        }

        portENTER_CRITICAL(&sharedMux);
        sharedTel = { theta, pos, vel, posInt, uBal, yawAngle, uYaw, attKF.leak };
        portEXIT_CRITICAL(&sharedMux);
    }
}

// ==================== ARDUINO LOOP HELPERS (LOW PRIORITY) ====================
static void pollGamepad() {
    ControlCmd cmd = {};
    float joyVel = 0.0f, joyYaw = 0.0f;
    if (wifiGamepadGetCmd(MAX_SPEED_MPS, MAX_YAW_RADS, joyVel, joyYaw)) {
        cmd.vel = joyVel;
        cmd.yaw = joyYaw;
    }

    char joyLog[144];
    while (wifiGamepadPopLog(joyLog, sizeof(joyLog))) {
        logPrintln(joyLog);
    }

    portENTER_CRITICAL(&sharedMux);
    sharedCmd = cmd;
    portEXIT_CRITICAL(&sharedMux);
}

static void pollBatteryAndTelemetry() {
    static int lowBattCount = 0;

    if (inaOk) {
        float vMeas = 0.0f;
        if (readValidBatteryVoltage(vMeas)) {
            vBatt = 0.8f * vBatt + 0.2f * vMeas;
            if (vBatt < V_BATT_CUTOFF) {
                if (++lowBattCount >= LOW_BATT_TICKS) lowBattFault = true;
            } else {
                lowBattCount = 0;
            }
        }
    }

    portENTER_CRITICAL(&sharedMux);
    Telemetry tel = sharedTel;
    portEXIT_CRITICAL(&sharedMux);

    float thetaDeg = tel.theta * 57.2958f;
    float yawDeg   = tel.yaw   * 57.2958f;
    wifiGamepadPushTelemetry(thetaDeg, tel.pos, tel.vel, yawDeg, tel.u, vBatt, isBalancing, lowBattFault);

    logPrintf("th:%.2fdeg p:%.3fm v:%.3fm/s z:%.2f u:%.2fV y:%.1fdeg uy:%.2fV lk:%.3f Vb:%.2fV%s\n",
              thetaDeg, tel.pos, tel.vel, tel.posInt, tel.u,
              yawDeg, tel.uYaw, tel.leak, vBatt,
              lowBattFault ? " [LOW BATT]" : "");
}

// ==================== SETUP & LOOP ====================
void setup() {
    initLogSerial();
    initMotors();

    inaOk = initINA226();
    if (inaOk) {
        delay(25); // Wait one 16x averaged conversion (~17.6 ms)
        float vInit = 0.0f;
        if (readValidBatteryVoltage(vInit)) {
            vBatt = vInit;
            logPrintf("INA226 OK, Vbatt = %.2f V\n", vBatt);
            if (vInit < V_BATT_CUTOFF) {
                lowBattFault = true;
                logPrintln("LOW BATTERY at boot (< 9.9 V) — motors locked out!");
            }
        }
    } else {
        logPrintln("INA226 not found (using nominal 11.4 V fallback).");
    }

    dsps_biquad_gen_lpf_f32(coefAcc, ACC_LPF_HZ / FS_IMU, BUTTERWORTH_Q);
    dsps_biquad_gen_lpf_f32(coefGyr, GYR_LPF_HZ / FS_IMU, BUTTERWORTH_Q);

    computeLQI_ESPDSP(K_lqi);
    logPrintf("esp-dsp LQI K = [%.3f, %.3f, %.3f, %.3f, %.3f]\n",
              K_lqi[0], K_lqi[1], K_lqi[2], K_lqi[3], K_lqi[4]);

    while (!initBMI160()) {
        logPrintln("BMI160 init failed — retrying in 1 s...");
        delay(1000);
    }
    calibrateIMU();
    velKF.reset((float)R_WHEEL * attKF.angle);
    initEncoders();

    wifiGamepadBegin();

    // Clear any pending BMI160 DRDY before starting controlTask (keeps Wire1 single-owner)
    ImuSample prime = {};
    readFilteredIMU(prime);

    // Priority below ESP-IDF ipc1 (24) & esp_timer (22), well above Arduino loop (1)
    xTaskCreatePinnedToCore(controlTask, "ctrl_800_400", 6144, nullptr,
                            configMAX_PRIORITIES - 4, &ctrlTaskHandle, 1);

    pinMode(PIN_IMU_INT1, INPUT);
    attachInterrupt(digitalPinToInterrupt(PIN_IMU_INT1), imuDrdyISR, RISING);
}

void loop() {
    static uint8_t tickDiv = 0;

    pollGamepad();

    if (++tickDiv >= 5) { // 20 Hz INA226 polling + Serial & WebSocket telemetry
        tickDiv = 0;
        pollBatteryAndTelemetry();
    }
    delay(10);
}

#endif // !HW_CONNECTION_TEST
