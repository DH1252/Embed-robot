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
#include "freertos/semphr.h"
#include "robot_params.h"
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
constexpr float YAW_KF_Q_BIAS      = 1.0e-8f;  // Ultra-slow Z-gyro bias drift variance (rad^2/s^3)
constexpr float YAW_ZUPT_R_RATE    = 0.04f;    // ZUPT stationary Z-gyro rate variance (rad^2/s^2)
constexpr int   YAW_ZUPT_TICKS     = 80;       // 0.20 s at 400 Hz of dead-still encoders before ZUPT bias update
constexpr float YAW_ZUPT_THETADOT_MAX = 0.06f; // Max |thetaDot| (rad/s) for ZUPT bias update
constexpr float YAW_ZUPT_GYRO_MAX  = 0.06f;    // Max |gyrY - bias| (rad/s) for ZUPT bias update
constexpr float YAW_ENC_RATE_WEIGHT = 0.85f;   // Max encoder-delta fusion weight at calm standstill (0 = pure gyro)
constexpr float YAW_ENC_VEL_MAX    = 0.15f;    // Smooth fade-out ceiling on |vel| (m/s) for encoder-delta fusion
constexpr float YAW_ENC_THETADOT_MAX = 0.80f;  // Smooth fade-out ceiling on |thetaDot| (rad/s) for encoder-delta fusion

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

static inline float tiltPosWeight(float absTheta, float prioStartRad, float prioFullRad) {
    float span = fmaxf(0.01f, prioFullRad - prioStartRad);
    return clampf((prioFullRad - absTheta) / span, 0.0f, 1.0f);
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
    float theta     = 0.0f;
    float pos       = 0.0f;
    float vel       = 0.0f;
    float posInt    = 0.0f;
    float u         = 0.0f;
    float yaw       = 0.0f;
    float uYaw      = 0.0f;
    float leak      = GYRO_Z_TO_Y_LEAK_INIT;
    float yawBias   = 0.0f;
    float pitchBias = 0.0f;
};

struct RuntimeConfig {
    RobotParams params;
    alignas(16) float K_lqi[LQI_STATES] = {0};
    alignas(16) float coefAcc[5]        = {0};
    alignas(16) float coefGyr[5]        = {0};
    float metersPerTick     = METERS_PER_TICK;
    float yawRadPerTickDiff = YAW_RAD_PER_TICK_DIFF;
    float thetaOffsetRad    = THETA_OFFSET_RAD;
    float tiltCutoffRad     = TILT_CUTOFF_RAD;
    float reengageTiltRad   = REENGAGE_TILT_RAD;
    float tiltPrioStartRad  = TILT_PRIO_START_RAD;
    float tiltPrioFullRad   = TILT_PRIO_FULL_RAD;
    uint32_t rev        = 0;
    uint32_t leakResetC = 0;
    uint32_t zeroYawC   = 0;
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
    float maxLeak = MAX_GYRO_LEAK, leakYawMin = ATT_KF_LEAK_YAW_MIN;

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
        if (adaptLeak && fabsf(yawRate) > leakYawMin) {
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
            leak = clampf(leak + K2 * y, -maxLeak, maxLeak);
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

// Yaw estimator: 800 Hz Z-gyro predict + 400 Hz smooth encoder-delta fusion (no hard lock/unlock)
// + strict ZUPT-only Z-gyro bias tracking (never adapts bias during standstill rocking).
struct YawKalman {
    float angle  = 0.0f;
    float bias   = 0.0f;
    float P_bias = 1e-5f;
    float Q_bias = YAW_KF_Q_BIAS;
    float R_zupt = YAW_ZUPT_R_RATE;

    void reset(float initAngle, float initBias, bool keepPBias = false) {
        angle = initAngle;
        bias  = initBias;
        if (!keepPBias) P_bias = 1e-5f;
    }

    float predict(float gyroYaw, float dt) {
        angle = wrapPi(angle + dt * (gyroYaw - bias));
        return angle;
    }

    float fuseEncoderDelta(float dEncYaw, float dGyroYaw, float weight) {
        if (weight > 0.0f) {
            angle = wrapPi(angle + weight * (dEncYaw - dGyroYaw));
        }
        return angle;
    }

    void stepBiasCov(float dt) {
        P_bias = fminf(1e-3f, P_bias + Q_bias * dt);
    }

    void updateBiasZupt(float gyroYaw, float dt) {
        stepBiasCov(dt);
        float invS = 1.0f / (P_bias + R_zupt);
        float Kb   = P_bias * invS;
        bias   = clampf(bias + Kb * (gyroYaw - bias), -0.5f, 0.5f);
        P_bias = clampf((1.0f - Kb) * P_bias, 1e-10f, 1e-3f);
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

portMUX_TYPE      sharedMux   = portMUX_INITIALIZER_UNLOCKED;
SemaphoreHandle_t gParamMutex = nullptr;
ControlCmd        sharedCmd;
Telemetry         sharedTel;
RuntimeConfig     sharedCfg;
RuntimeConfig     core0Cfg;
bool              core0SavedInNvs = false;

volatile float vBatt        = V_BATT_FALLBACK;
volatile bool  inaOk        = false;
volatile bool  lowBattFault = false;
volatile bool  isBalancing  = false;

static inline float safeBatteryVoltage(float floorV) {
    float vb = vBatt;
    return (vb < floorV) ? floorV : vb;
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

bool computeLQI_ESPDSP(const RobotParams &p, float K_out[LQI_STATES]) {
    double mBody   = (double)p.m_body;
    double mWheel  = (double)p.m_wheel;
    double rWheel  = (double)p.r_wheel;
    double lCom    = (double)p.l_com;
    double iBody   = (double)p.i_body;
    double iWheel  = 0.5 * mWheel * rWheel * rWheel + (double)p.i_rotor_refl;
    double rMotor  = (double)p.r_motor;
    double ktMotor = (double)p.kt_motor;
    double emfFrac = (double)p.emf_comp_frac;
    float  qDiag[LQI_STATES] = { p.q_pos, p.q_vel, p.q_theta, p.q_theta_dot, p.q_int_pos };
    float  rWeight = p.r_weight;

    double M_eff = mBody + 2.0 * mWheel + (2.0 * iWheel) / (rWheel * rWheel);
    double J_eff = iBody + mBody * lCom * lCom;
    double det   = M_eff * J_eff - (mBody * lCom) * (mBody * lCom);
    if (det <= 1e-12) return false;

    double alpha   = (2.0 * ktMotor) / rMotor;
    double beta    = (2.0 * ktMotor * ktMotor) / rMotor;
    double betaEff = (1.0 - emfFrac) * beta; // Decoupled viscous back-EMF for DARE
    double c_p     = (J_eff / rWheel + mBody * lCom) / det;
    double c_th    = (M_eff + mBody * lCom / rWheel) / det;

    // Augmented state x = [pos, vel, theta, thetaDot, int_pos], d(int_pos)/dt = pos
    double Ac[LQI_STATES][LQI_STATES] = {
        {0.0, 1.0, 0.0, 0.0, 0.0},
        {0.0, -c_p * betaEff / rWheel, -(mBody * lCom) * (mBody * lCom) * GRAVITY / det,  c_p * betaEff, 0.0},
        {0.0, 0.0, 0.0, 1.0, 0.0},
        {0.0,  c_th * betaEff / rWheel, M_eff * mBody * GRAVITY * lCom / det,             -c_th * betaEff, 0.0},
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
        P[i * LQI_STATES + i] = qDiag[i];
    }

    for (int iter = 0; iter < 6000; ++iter) {
        dspm_mult_f32(P, Bd, PB, LQI_STATES, LQI_STATES, 1);

        float bt_pb = 0.0f;
        dsps_dotprod_f32(Bd, PB, &bt_pb, LQI_STATES);
        float denom = rWeight + bt_pb;
        if (!isfinite(denom) || denom <= 1e-9f) return false;
        float invS = 1.0f / denom;

        dspm_mult_f32(P, Ad, PA, LQI_STATES, LQI_STATES, LQI_STATES);
        dspm_mult_f32(AdT, PA, AtPA, LQI_STATES, LQI_STATES, LQI_STATES);
        dspm_mult_f32(AdT, PB, AtPB, LQI_STATES, LQI_STATES, 1);
        dspm_mult_f32(Bd, PA, BtPA, 1, LQI_STATES, LQI_STATES);

        for (int j = 0; j < LQI_STATES; ++j) K[j] = BtPA[j] * invS;

        dspm_mult_f32(AtPB, K, Kterm, LQI_STATES, 1, LQI_STATES);

        float maxDiff = 0.0f, maxVal = 1.0f;
        for (int i = 0; i < LQI_STATES; ++i) {
            for (int j = i; j < LQI_STATES; ++j) {
                float q_ij = (i == j) ? qDiag[i] : 0.0f;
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

    for (int i = 0; i < LQI_STATES; ++i) {
        if (!isfinite(K[i])) return false;
        K_out[i] = K[i];
    }
    // Fold inner partial back-EMF loop u_emf = emfFrac * (KT/r * v - KT * thetaDot) into u = -K_out * x
    K_out[1] -= (float)(emfFrac * (ktMotor / rWheel));
    K_out[3] += (float)(emfFrac * ktMotor);
    return isfinite(K_out[1]) && isfinite(K_out[3]);
}

static bool buildAndPublishConfig(const RobotParams &nextParams, bool recomputeLqi,
                                  bool recomputeLpf, bool triggerLeakReset, bool triggerZeroYaw) {
    RuntimeConfig next = core0Cfg;
    next.params = nextParams;
    robotParamsSanitize(next.params);

    if (recomputeLqi) {
        alignas(16) float newK[LQI_STATES] = {0};
        if (!computeLQI_ESPDSP(next.params, newK)) return false;
        for (int i = 0; i < LQI_STATES; ++i) next.K_lqi[i] = newK[i];
    }
    if (recomputeLpf) {
        dsps_biquad_gen_lpf_f32(next.coefAcc, next.params.acc_lpf_hz / FS_IMU, BUTTERWORTH_Q);
        dsps_biquad_gen_lpf_f32(next.coefGyr, next.params.gyr_lpf_hz / FS_IMU, BUTTERWORTH_Q);
    }

    constexpr float D2R = (float)M_PI / 180.0f;
    next.metersPerTick     = (2.0f * (float)M_PI * next.params.r_wheel) / next.params.cpr_wheel;
    next.yawRadPerTickDiff = next.metersPerTick / (2.0f * next.params.half_track);
    next.thetaOffsetRad    = next.params.theta_offset_deg * D2R;
    next.tiltCutoffRad     = next.params.tilt_cutoff_deg * D2R;
    next.reengageTiltRad   = next.params.reengage_tilt_deg * D2R;
    next.tiltPrioStartRad  = next.params.tilt_prio_start_deg * D2R;
    next.tiltPrioFullRad   = next.params.tilt_prio_full_deg * D2R;

    next.rev = core0Cfg.rev + 1;
    if (triggerLeakReset) next.leakResetC = core0Cfg.leakResetC + 1;
    if (triggerZeroYaw)   next.zeroYawC   = core0Cfg.zeroYawC + 1;

    core0Cfg = next;
    portENTER_CRITICAL(&sharedMux);
    sharedCfg = next;
    portEXIT_CRITICAL(&sharedMux);

    if (!inaOk) {
        vBatt = next.params.v_batt_fallback;
    } else if (lowBattFault && vBatt > next.params.v_batt_cutoff + 0.1f) {
        lowBattFault = false;
    }
    return true;
}

static int formatCore0ParamsJsonLocked(char *outJson, size_t outSize) {
    portENTER_CRITICAL(&sharedMux);
    Telemetry tel = sharedTel;
    portEXIT_CRITICAL(&sharedMux);
    return robotParamsFormatJson(core0Cfg.params, core0Cfg.K_lqi,
                                 tel.leak, tel.yawBias, tel.pitchBias,
                                 core0SavedInNvs, outJson, outSize);
}

static int onWebGetParams(char *outJson, size_t outSize) {
    if (!gParamMutex || xSemaphoreTake(gParamMutex, pdMS_TO_TICKS(500)) != pdTRUE) return -1;
    int n = formatCore0ParamsJsonLocked(outJson, outSize);
    xSemaphoreGive(gParamMutex);
    return n;
}

static int onWebSetParams(const char *inJson, char *outJson, size_t outSize) {
    if (!gParamMutex || xSemaphoreTake(gParamMutex, pdMS_TO_TICKS(500)) != pdTRUE) return -1;
    RobotParams next = core0Cfg.params;
    ParamPatchResult patch = robotParamsApplyJson(next, inJson);
    bool ok = true;
    if (patch.updatedCount > 0) {
        ok = buildAndPublishConfig(next, patch.needsLqi, patch.needsLpf, patch.leakReset, false);
        if (ok) {
            core0SavedInNvs = false;
            logPrintf("[CFG] Applied %d param(s)%s%s -> K=[%.2f,%.2f,%.2f,%.2f,%.2f]\n",
                      patch.updatedCount,
                      patch.needsLqi ? " [LQI]" : "",
                      patch.needsLpf ? " [LPF]" : "",
                      core0Cfg.K_lqi[0], core0Cfg.K_lqi[1], core0Cfg.K_lqi[2],
                      core0Cfg.K_lqi[3], core0Cfg.K_lqi[4]);
        }
    }
    int n = ok ? formatCore0ParamsJsonLocked(outJson, outSize) : -1;
    xSemaphoreGive(gParamMutex);
    return n;
}

static int onWebAction(const char *action, char *outJson, size_t outSize) {
    if (!action || !gParamMutex || xSemaphoreTake(gParamMutex, pdMS_TO_TICKS(500)) != pdTRUE) return -1;
    bool ok = true;
    if (strstr(action, "save")) {
        ok = robotParamsSaveNvs(core0Cfg.params);
        if (ok) {
            core0SavedInNvs = true;
            logPrintln("[CFG] Saved parameters to NVS flash.");
        }
    } else if (strstr(action, "reset_leak")) {
        ok = buildAndPublishConfig(core0Cfg.params, false, false, true, false);
        if (ok) logPrintln("[CFG] Reset Attitude KF leak to gyro_leak_init.");
    } else if (strstr(action, "zero_yaw")) {
        ok = buildAndPublishConfig(core0Cfg.params, false, false, false, true);
        if (ok) logPrintln("[CFG] Zeroed yaw heading reference.");
    } else if (strstr(action, "preset_standstill")) {
        RobotParams next = core0Cfg.params;
        robotParamsApplyPresetStandstill(next);
        ok = buildAndPublishConfig(next, true, false, false, false);
        if (ok) {
            core0SavedInNvs = false;
            logPrintln("[CFG] Loaded STANDSTILL LQI preset.");
        }
    } else if (strstr(action, "preset_balanced")) {
        RobotParams next = core0Cfg.params;
        robotParamsApplyPresetBalanced(next);
        ok = buildAndPublishConfig(next, true, false, false, false);
        if (ok) {
            core0SavedInNvs = false;
            logPrintln("[CFG] Loaded BALANCED LQI preset.");
        }
    } else if (strstr(action, "reset")) {
        RobotParams def;
        robotParamsSetDefaults(def);
        robotParamsClearNvs();
        ok = buildAndPublishConfig(def, true, true, true, false);
        if (ok) {
            core0SavedInNvs = false;
            logPrintln("[CFG] Restored factory default parameters & cleared NVS.");
        }
    } else {
        ok = false;
    }
    int n = ok ? formatCore0ParamsJsonLocked(outJson, outSize) : -1;
    xSemaphoreGive(gParamMutex);
    return n;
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

static bool readFilteredIMU(ImuSample &out, float cAcc[5], float cGyr[5]) {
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

    dsps_biquad_f32(&inGyrP, &out.gyrP, 1, cGyr, wGyrP);
    dsps_biquad_f32(&inGyrY, &out.gyrY, 1, cGyr, wGyrY);
    dsps_biquad_f32(&inAccX, &out.accX, 1, cAcc, wAccX);
    dsps_biquad_f32(&inAccZ, &out.accZ, 1, cAcc, wAccZ);
    return true;
}

static void calibrateIMU(RuntimeConfig &cfg) {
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
            if (readFilteredIMU(s, cfg.coefAcc, cfg.coefGyr) && i >= PRIME_SKIP) {
                sumGyrP     += (double)s.gyrP;
                sumGyrY     += (double)s.gyrY;
                // Right-handed BMI160 (+X fwd, +Y left, +Z up): +pitch gives +gyrY and -accX
                sumAccAngle += atan2(-(double)s.accX, (double)s.accZ) - (double)cfg.thetaOffsetRad;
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
            attKF.leak  = cfg.params.gyro_leak_init;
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

static void driveMotor(const MotorChannel &ch, float voltage, float vb,
                       float deadbandDuty, float uDeadbandMin) {
    float v    = voltage * (float)ch.sign;
    float absV = fabsf(v);
    float bias = deadbandDuty * clampf(absV / uDeadbandMin, 0.0f, 1.0f);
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
    int64_t totalTicksL = 0, totalTicksR = 0;
    float vRef = 0.0f, pRef = 0.0f, posInt = 0.0f, yawInt = 0.0f, prevCmdYaw = 0.0f;
    float yawHoldInt = 0.0f, yawAngle = 0.0f, yawRef = 0.0f, yawGyroStep = 0.0f;
    float prevVel = 0.0f, aAxle = 0.0f, settlePeakV = 0.0f;
    bool wasDriving = false;
    int settleTicks = 0, yawZuptTicks = 0;
    uint8_t decim = 0;
    int lowZTicks = 0;
    int imuFailCount = 0;
    const float dtCtrl = (float)TS_CTRL;
    alignas(16) float err[LQI_STATES] = {0};

    RuntimeConfig cfg;
    uint32_t lastLeakResetC = 0;
    uint32_t lastZeroYawC   = 0;

    auto syncConfig = [&]() {
        portENTER_CRITICAL(&sharedMux);
        bool changed = (sharedCfg.rev != cfg.rev);
        if (changed) cfg = sharedCfg;
        portEXIT_CRITICAL(&sharedMux);
        if (!changed) return;

        const RobotParams &p = cfg.params;
        attKF.Q_angle    = p.att_q_angle;
        attKF.Q_bias     = p.att_q_bias;
        attKF.Q_leak     = p.att_q_leak;
        attKF.R_measure  = p.att_r_base;
        attKF.maxLeak    = p.max_gyro_leak;
        attKF.leakYawMin = p.att_leak_yaw_min;
        attKF.leak       = clampf(attKF.leak, -p.max_gyro_leak, p.max_gyro_leak);

        yawKF.Q_bias     = p.yaw_kf_q_bias;
        yawKF.R_zupt     = p.yaw_zupt_r_rate;

        velKF.Q_pos      = p.vel_q_pos;
        velKF.Q_vel      = p.vel_q_vel;
        velKF.R_pos      = p.vel_r_pos;

        if (cfg.leakResetC != lastLeakResetC) {
            lastLeakResetC = cfg.leakResetC;
            attKF.leak = clampf(p.gyro_leak_init, -p.max_gyro_leak, p.max_gyro_leak);
            attKF.P02  = 0.0f;
            attKF.P12  = 0.0f;
            attKF.P22  = ATT_KF_P_LEAK_INIT;
        }
        if (cfg.zeroYawC != lastZeroYawC) {
            lastZeroYawC = cfg.zeroYawC;
            yawKF.reset(0.0f, yawKF.bias, true);
            yawAngle    = 0.0f;
            yawRef      = 0.0f;
            yawInt      = 0.0f;
            yawHoldInt  = 0.0f;
            yawGyroStep = 0.0f;
        }
    };
    syncConfig();

    auto disarm = [&](float initPos) {
        stopMotors();
        isBalancing = false;
        totalTicksL = totalTicksR = 0;
        vRef = pRef = posInt = yawInt = prevCmdYaw = 0.0f;
        yawHoldInt = yawAngle = yawRef = yawGyroStep = 0.0f;
        yawKF.reset(0.0f, yawKF.bias, true);
        prevVel = aAxle = settlePeakV = 0.0f;
        wasDriving = false;
        settleTicks = yawZuptTicks = 0;
        velKF.reset(initPos);
    };

    while (true) {
        const RobotParams &p = cfg.params;
        if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS((uint32_t)p.imu_drdy_timeout_ms)) == 0) {
            // Failsafe: stop motors if IMU DRDY interrupt stops arriving; clear any unread DRDY latch
            disarm(p.r_wheel * attKF.angle);
            ImuSample dummy = {};
            readFilteredIMU(dummy, cfg.coefAcc, cfg.coefGyr);
            syncConfig();
            continue;
        }

        // 1. 800 Hz BMI160 I2C1 burst read + Butterworth biquads
        ImuSample imu = {};
        if (!readFilteredIMU(imu, cfg.coefAcc, cfg.coefGyr)) {
            if (++imuFailCount >= p.imu_max_fails) {
                disarm(p.r_wheel * attKF.angle);
            }
            continue;
        }
        imuFailCount = 0;

        // 2. 800 Hz 3-state Attitude Kalman (real-time gyro Z->Y leak learning) + Yaw predict
        float yawRate = imu.gyrY - yawKF.bias;
        if (isBalancing) {
            yawGyroStep += yawRate * DT_IMU;
            yawAngle     = yawKF.predict(imu.gyrY, DT_IMU);
        }

        // Subtract encoder-derived axle acceleration from proper gravity and inflate R during accel/impacts
        float axGrav = imu.accX;
        float azGrav = imu.accZ;
        float rMeas  = p.att_r_base;
        if (isBalancing) {
            float aUse   = clampf(aAxle, -p.a_axle_max, p.a_axle_max);
            float aLsb   = aUse * ACC_MPS2_TO_LSB;
            axGrav      -= aLsb * cosf(attKF.angle);
            azGrav      -= aLsb * sinf(attKF.angle);
            float accMagErr = fabsf(hypotf(imu.accX, imu.accZ) * ACC_LSB_TO_MPS2 - (float)GRAVITY);
            rMeas = p.att_r_base + p.att_r_dyn * (aUse * aUse + accMagErr * accMagErr);
        }
        float accAngle  = atan2f(-axGrav, azGrav) - cfg.thetaOffsetRad;
        bool  adaptLeak = isBalancing && (fabsf(attKF.angle) < p.att_leak_tilt_max) && (imu.accZ > 0.80f * ACC_1G_LSB);
        float theta     = attKF.update(accAngle, imu.gyrP, yawRate, DT_IMU, rMeas, adaptLeak);
        float thetaDot  = imu.gyrP - attKF.bias - attKF.leak * yawRate;

        // 3. Decimate 2:1 -> 400 Hz PCNT + Velocity Kalman + LQI
        decim ^= 1;
        if (decim) continue;

        syncConfig();

        int dL = 0, dR = 0;
        readEncoderDeltas(dL, dR);
        int dLSigned = dL * LEFT_ENC_SIGN;
        int dRSigned = dR * RIGHT_ENC_SIGN;
        totalTicksL += (int64_t)dLSigned;
        totalTicksR += (int64_t)dRSigned;

        // Convert relative wheel-encoder travel into world axle position (removes chassis-pitch coupling)
        float encPos = 0.5f * (float)(totalTicksL + totalTicksR) * cfg.metersPerTick;
        float pos    = encPos + p.r_wheel * theta;
        float vel    = velKF.update(pos, dtCtrl);
        aAxle        = 0.95f * aAxle + 0.05f * ((vel - prevVel) / dtCtrl);
        prevVel      = vel;
        float dGyroYaw = yawGyroStep;
        yawGyroStep    = 0.0f;

        // ZUPT-only Z-gyro bias update: adapt bias ONLY when both wheels are dead still for yaw_zupt_ticks
        bool zuptStill = (dL == 0 && dR == 0 &&
                          fabsf(thetaDot) < p.yaw_zupt_tdot_max &&
                          fabsf(imu.gyrY - yawKF.bias) < p.yaw_zupt_gyro_max &&
                          imu.accZ > 0.80f * ACC_1G_LSB);
        if (zuptStill) {
            if (yawZuptTicks < p.yaw_zupt_ticks) ++yawZuptTicks;
            if (yawZuptTicks >= p.yaw_zupt_ticks) {
                yawKF.updateBiasZupt(imu.gyrY, dtCtrl);
                yawGyroBias = yawKF.bias;
                yawRate     = imu.gyrY - yawKF.bias;
            } else {
                yawKF.stepBiasCov(dtCtrl);
            }
        } else {
            yawZuptTicks = 0;
            yawKF.stepBiasCov(dtCtrl);
        }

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
        bool justArmed = false;
        if (lowBattFault || fabsf(theta) > cfg.tiltCutoffRad || lowZTicks >= 20) {
            disarm(p.r_wheel * theta);
        } else {
            if (!isBalancing && fabsf(theta) < cfg.reengageTiltRad && imu.accZ > 0.80f * ACC_1G_LSB) {
                digitalWrite(PIN_STBY, HIGH);
                isBalancing = true;
                justArmed   = true;
                vRef   = 0.0f;
                pRef   = pos;
                posInt = 0.0f;
                yawInt = 0.0f;
                yawHoldInt  = 0.0f;
                yawKF.reset(0.0f, yawKF.bias, true);
                yawAngle    = 0.0f;
                yawRef      = 0.0f;
                yawGyroStep = 0.0f;
                wasDriving  = false;
                settleTicks = 0;
                settlePeakV = 0.0f;
                aAxle       = 0.0f;
                prevVel     = vel;
            }
            if (isBalancing) {
                float maxDv = p.max_accel * dtCtrl;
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
                    if (absV < p.stop_settle_vel ||
                        absV > settlePeakV + p.stop_shove_dv ||
                        settleTicks >= p.stop_settle_ticks) {
                        wasDriving = false;
                    } else {
                        pRef = pos;
                        if (absV < settlePeakV) settlePeakV = absV;
                    }
                }

                // Tilt-priority scaling + clamped excess velocity-braking error (full back-EMF preserved)
                bool  holdingSpot = !wasDriving;
                float posWeight   = tiltPosWeight(fabsf(theta), cfg.tiltPrioStartRad, cfg.tiltPrioFullRad);
                float posErr      = clampf(pos - pRef, -p.max_pos_lag, p.max_pos_lag);
                float velErrRaw   = vel - vRef;
                float velErrFb    = clampf(velErrRaw, -p.max_vel_fb, p.max_vel_fb);
                err[0] = posWeight * posErr;
                err[1] = velErrFb;
                err[2] = theta;
                err[3] = thetaDot;
                err[4] = posWeight * posInt;

                float kx = 0.0f;
                dsps_dotprod_f32(cfg.K_lqi, err, &kx, LQI_STATES);
                float uEmf = (p.kt_motor / p.r_wheel) * (vRef + (velErrRaw - velErrFb));
                uBal = uEmf - kx;

                // Integrate CoM/slope trim at rest; bleed stale heading-dependent slope trim while driving or turning
                float vb = safeBatteryVoltage(p.v_batt_safe_floor);
                bool balSaturated   = (fabsf(uBal) >= vb);
                bool turningInPlace = (fabsf(cmd.yaw) >= 1e-4f);
                if (holdingSpot && !turningInPlace && fabsf(vel) < p.pos_int_vel_gate &&
                    (!balSaturated || (uBal * posErr < 0.0f))) {
                    posInt = clampf(posInt + posWeight * posErr * dtCtrl, -p.max_pos_int, p.max_pos_int);
                } else if (fabsf(vRef) > 0.01f || turningInPlace) {
                    posInt *= p.pos_int_drive_decay;
                }

                // 400 Hz smooth gyro + encoder-delta yaw fusion (no hard lock/unlock re-anchoring)
                float dEncYaw = (float)(dRSigned - dLSigned) * cfg.yawRadPerTickDiff;
                if (!justArmed && holdingSpot && !turningInPlace &&
                    fabsf(theta) < p.att_leak_tilt_max && imu.accZ > 0.80f * ACC_1G_LSB) {
                    float velFactor      = clampf(1.0f - fabsf(vel) / p.yaw_enc_vel_max, 0.0f, 1.0f);
                    float tiltRateFactor = clampf(1.0f - fabsf(thetaDot) / p.yaw_enc_tdot_max, 0.0f, 1.0f);
                    float encWeight      = p.yaw_enc_weight * velFactor * tiltRateFactor;
                    yawAngle             = yawKF.fuseEncoderDelta(dEncYaw, dGyroYaw, encWeight);
                }

                float yawLimit = fminf(p.max_yaw_volts, fmaxf(0.0f, vb - fabsf(uBal)));
                if (fabsf(cmd.yaw) >= 1e-4f) {
                    // Active turn command: Yaw Rate PI + back-EMF feedforward; yawRef tracks heading
                    yawRef     = yawAngle;
                    yawHoldInt = 0.0f;
                    float yawErr  = cmd.yaw - yawRate;
                    float uYawFf  = (p.kt_motor * p.half_track / p.r_wheel) * cmd.yaw;
                    float uYawRaw = uYawFf + p.kp_yaw_rate * yawErr + p.ki_yaw_rate * yawInt;
                    uYaw          = clampf(uYawRaw, -yawLimit, yawLimit);

                    bool yawSaturated = (fabsf(uYawRaw) > yawLimit);
                    if (!yawSaturated || (uYawRaw * yawErr < 0.0f)) {
                        yawInt = clampf(yawInt + yawErr * dtCtrl, -p.max_yaw_int, p.max_yaw_int);
                    }
                } else {
                    // Yaw command == 0: lock exact heading where turning stopped (or startup heading)
                    if (fabsf(prevCmdYaw) >= 1e-4f) {
                        yawInt     = 0.0f;
                        yawHoldInt = 0.0f;
                        yawRef     = yawAngle;
                    }
                    float yawAngErr = wrapPi(yawRef - yawAngle);
                    float uYawRaw   = p.kp_yaw_hold * yawAngErr + p.ki_yaw_hold * yawHoldInt - p.kd_yaw_hold * yawRate;
                    uYaw            = clampf(uYawRaw, -yawLimit, yawLimit);

                    bool yawSaturated = (fabsf(uYawRaw) > yawLimit);
                    if (!yawSaturated || (uYawRaw * yawAngErr < 0.0f)) {
                        yawHoldInt = clampf(yawHoldInt + yawAngErr * dtCtrl, -p.max_yaw_hold_int, p.max_yaw_hold_int);
                    }
                }
                prevCmdYaw = cmd.yaw;

                driveMotor(MOTOR_L, uBal - uYaw, vb, p.deadband_duty, p.u_deadband_min);
                driveMotor(MOTOR_R, uBal + uYaw, vb, p.deadband_duty, p.u_deadband_min);
            }
        }

        portENTER_CRITICAL(&sharedMux);
        sharedTel = { theta, pos, vel, posInt, uBal, yawAngle, uYaw, attKF.leak, yawKF.bias, attKF.bias };
        portEXIT_CRITICAL(&sharedMux);
    }
}

// ==================== ARDUINO LOOP HELPERS (LOW PRIORITY) ====================
static void pollGamepad() {
    float maxSpd = MAX_SPEED_MPS, maxYaw = MAX_YAW_RADS;
    portENTER_CRITICAL(&sharedMux);
    maxSpd = sharedCfg.params.max_speed;
    maxYaw = sharedCfg.params.max_yaw_rads;
    portEXIT_CRITICAL(&sharedMux);

    ControlCmd cmd = {};
    float joyVel = 0.0f, joyYaw = 0.0f;
    if (wifiGamepadGetCmd(maxSpd, maxYaw, joyVel, joyYaw)) {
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

    float vCutoff = V_BATT_CUTOFF;
    int   lbTicks = LOW_BATT_TICKS;
    portENTER_CRITICAL(&sharedMux);
    vCutoff = sharedCfg.params.v_batt_cutoff;
    lbTicks = sharedCfg.params.low_batt_ticks;
    portEXIT_CRITICAL(&sharedMux);

    if (inaOk) {
        float vMeas = 0.0f;
        if (readValidBatteryVoltage(vMeas)) {
            vBatt = 0.8f * vBatt + 0.2f * vMeas;
            if (vBatt < vCutoff) {
                if (++lowBattCount >= lbTicks) lowBattFault = true;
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

    gParamMutex = xSemaphoreCreateMutex();
    RobotParams bootParams;
    robotParamsSetDefaults(bootParams);
    core0SavedInNvs = robotParamsLoadNvs(bootParams);
    logPrintln(core0SavedInNvs ? "Loaded saved parameters from NVS flash."
                               : "Using default firmware parameters.");

    buildAndPublishConfig(bootParams, true, true, false, false);
    logPrintf("esp-dsp LQI K = [%.3f, %.3f, %.3f, %.3f, %.3f]\n",
              core0Cfg.K_lqi[0], core0Cfg.K_lqi[1], core0Cfg.K_lqi[2],
              core0Cfg.K_lqi[3], core0Cfg.K_lqi[4]);

    inaOk = initINA226();
    if (inaOk) {
        delay(25); // Wait one 16x averaged conversion (~17.6 ms)
        float vInit = 0.0f;
        if (readValidBatteryVoltage(vInit)) {
            vBatt = vInit;
            logPrintf("INA226 OK, Vbatt = %.2f V\n", vBatt);
            if (vInit < core0Cfg.params.v_batt_cutoff) {
                lowBattFault = true;
                logPrintf("LOW BATTERY at boot (< %.2f V) — motors locked out!\n",
                          core0Cfg.params.v_batt_cutoff);
            }
        }
    } else {
        vBatt = core0Cfg.params.v_batt_fallback;
        logPrintf("INA226 not found (using nominal %.2f V fallback).\n", vBatt);
    }

    while (!initBMI160()) {
        logPrintln("BMI160 init failed — retrying in 1 s...");
        delay(1000);
    }
    calibrateIMU(core0Cfg);
    velKF.reset(core0Cfg.params.r_wheel * attKF.angle);
    initEncoders();

    wifiGamepadSetParamHooks(onWebGetParams, onWebSetParams, onWebAction);
    wifiGamepadBegin();

    // Clear any pending BMI160 DRDY before starting controlTask (keeps Wire1 single-owner)
    ImuSample prime = {};
    readFilteredIMU(prime, core0Cfg.coefAcc, core0Cfg.coefGyr);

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
