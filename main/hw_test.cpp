#ifdef HW_CONNECTION_TEST

#include <Arduino.h>
#include <Bluepad32.h>
#include <INA226.h>
#include <Wire.h>
#include <bmi160.h>
#include <math.h>
#include <stdarg.h>
#include "driver/gpio.h"
#include "driver/pulse_cnt.h"
#include "soc/soc_caps.h"

#if SOC_USB_SERIAL_JTAG_SUPPORTED
#include <HWCDC.h>
#endif

// ==================== DUAL SERIAL TERMINAL (UART0 + NATIVE USB-JTAG) ====================
// Mirrors output and accepts single-key commands on BOTH the ESP32-S3 'UART' and 'USB' ports.
class DualTerm {
public:
    void begin(unsigned long baud) {
        Serial.begin(baud);
#if SOC_USB_SERIAL_JTAG_SUPPORTED
        usb_.begin();
        usb_.setTxTimeoutMs(2);
#endif
    }

    bool usbConnected() {
#if SOC_USB_SERIAL_JTAG_SUPPORTED
        return usb_.isConnected();
#else
        return false;
#endif
    }

    int available() {
        int n = Serial.available();
#if SOC_USB_SERIAL_JTAG_SUPPORTED
        n += usb_.available();
#endif
        return n;
    }

    int readWithSource(const char *&src) {
        if (Serial.available()) {
            src = "UART0";
            return Serial.read();
        }
#if SOC_USB_SERIAL_JTAG_SUPPORTED
        if (usb_.available()) {
            src = "USB-CDC";
            return usb_.read();
        }
#endif
        src = "NONE";
        return -1;
    }

    int read() {
        const char *unused = nullptr;
        return readWithSource(unused);
    }

    void print(const char *s) {
        Serial.print(s);
#if SOC_USB_SERIAL_JTAG_SUPPORTED
        if (usb_.isConnected()) usb_.print(s);
#endif
    }

    void println(const char *s = "") {
        Serial.println(s);
#if SOC_USB_SERIAL_JTAG_SUPPORTED
        if (usb_.isConnected()) usb_.println(s);
#endif
    }

    void printf(const char *fmt, ...) __attribute__((format(printf, 2, 3))) {
        char buf[256];
        va_list args;
        va_start(args, fmt);
        int len = vsnprintf(buf, sizeof(buf), fmt, args);
        va_end(args);
        if (len <= 0) return;
        size_t n = ((size_t)len < sizeof(buf)) ? (size_t)len : (sizeof(buf) - 1);
        Serial.write((const uint8_t *)buf, n);
#if SOC_USB_SERIAL_JTAG_SUPPORTED
        if (usb_.isConnected()) usb_.write((const uint8_t *)buf, n);
#endif
    }

private:
#if SOC_USB_SERIAL_JTAG_SUPPORTED
    HWCDC usb_;
#endif
};

static DualTerm Term;

// ==================== PIN DEFINITIONS (mirrors main/sketch.cpp) ====================
// DFRobot Gravity BMI160 (SEN0250) on dedicated I2C1 / Wire1 (+ -> 3.3V, NOT 5V)
constexpr int PIN_IMU_SDA  = 11;
constexpr int PIN_IMU_SCL  = 12;
constexpr int PIN_IMU_INT1 = 9;

// TB6612FNG Motor Driver
constexpr int PIN_PWMA = 4;
constexpr int PIN_AIN1 = 5;
constexpr int PIN_AIN2 = 6;
constexpr int PIN_PWMB = 7;
constexpr int PIN_BIN1 = 15;
constexpr int PIN_BIN2 = 16;
constexpr int PIN_STBY = 17;

// Quadrature Encoders (3.3V powered, 130 RPM JGA25-370 1:46.8 -> 2059.2 CPR)
constexpr int PIN_ENC_L_A = 18;
constexpr int PIN_ENC_L_B = 21;
constexpr int PIN_ENC_R_A = 38;
constexpr int PIN_ENC_R_B = 39;

// INA226 Battery Monitor (I2C0 / Wire)
constexpr int PIN_I2C_SDA = 41;
constexpr int PIN_I2C_SCL = 42;

// ==================== HARDWARE CONSTANTS ====================
constexpr float   CPR_WHEEL           = 2059.2f; // 11 PPR * 4x * 46.8:1
constexpr int     LEFT_ENC_SIGN       =  1;
constexpr int     RIGHT_ENC_SIGN      = -1;
// BMI160 mounted flat face-up (+Z up) rotated 180 deg around Z -> negate X & Y axes (+Z yaw unchanged)
constexpr float   IMU_XY_SIGN         = -1.0f;
constexpr int     PWM_FREQ_HZ         = 25000;
constexpr int     PWM_RES_BITS        = 10;
constexpr int     PWM_MAX             = (1 << PWM_RES_BITS) - 1;
constexpr float   ACC_1G_LSB          = 16384.0f; // ±2g
constexpr float   GYRO_LSB_TO_DPS     = 1.0f / 65.6f; // ±500 dps
constexpr float   MAX_SPEED_MPS       = 0.25f;
constexpr float   MAX_YAW_RADS        = 1.50f;
constexpr float   TRIGGER_DEADZONE    = 0.05f;
constexpr float   STICK_DEADZONE      = 0.08f;
constexpr uint8_t BMI160_ADDR_PRIMARY = 0x69;
constexpr uint8_t BMI160_ADDR_ALT     = BMI160_I2C_ADDR; // 0x68
constexpr uint8_t INA226_ADDR         = 0x40;

struct MotorChannel {
    const char *name;
    int in1;
    int in2;
    int pwm;
    int sign;
};

constexpr MotorChannel MOTOR_L = { "LEFT (A)",  PIN_AIN1, PIN_AIN2, PIN_PWMA,  1 };
constexpr MotorChannel MOTOR_R = { "RIGHT (B)", PIN_BIN1, PIN_BIN2, PIN_PWMB, -1 };

enum StreamMode {
    MODE_IDLE = 0,
    MODE_IMU,
    MODE_ENC,
    MODE_BATT,
    MODE_GAMEPAD
};

// ==================== GLOBALS ====================
struct bmi160_dev bmi160Dev = {};
INA226 ina226(INA226_ADDR, &Wire);

pcnt_unit_handle_t pcntLeft  = nullptr;
pcnt_unit_handle_t pcntRight = nullptr;
ControllerPtr      activeCtl = nullptr;

volatile uint32_t imuIntCount = 0;
bool inaOk   = false;
bool imuOk   = false;
bool encOk   = false;
bool usbSeen = false;

StreamMode streamMode   = MODE_IDLE;
int64_t    streamTicksL = 0;
int64_t    streamTicksR = 0;
uint32_t   lastStreamMs = 0;
uint32_t   lastIntSnap  = 0;

// ==================== UTILITIES ====================
static float applyDeadzone(float val, float dz) {
    float mag = fabsf(val);
    if (mag < dz) return 0.0f;
    float scaled = (mag - dz) / (1.0f - dz);
    return (val > 0.0f) ? scaled : -scaled;
}

static int scanI2CBus(TwoWire &bus, const char *label, int sda, int scl) {
    Term.printf("  Scanning %s (SDA=GPIO %d, SCL=GPIO %d): ", label, sda, scl);
    int found = 0;
    for (uint8_t addr = 0x03; addr <= 0x77; ++addr) {
        bus.beginTransmission(addr);
        if (bus.endTransmission(true) == 0) {
            Term.printf("0x%02X ", addr);
            ++found;
        }
    }
    if (found == 0) {
        Term.println("NONE FOUND");
    } else {
        Term.printf("(%d device%s)\n", found, found == 1 ? "" : "s");
    }
    return found;
}

// ==================== TB6612FNG ACTUATORS ====================
static void stopMotors() {
    digitalWrite(PIN_STBY, LOW);
    ledcWrite(PIN_PWMA, 0);
    ledcWrite(PIN_PWMB, 0);
    digitalWrite(PIN_AIN1, LOW);
    digitalWrite(PIN_AIN2, LOW);
    digitalWrite(PIN_BIN1, LOW);
    digitalWrite(PIN_BIN2, LOW);
}

static void initMotors() {
    pinMode(PIN_AIN1, OUTPUT);
    pinMode(PIN_AIN2, OUTPUT);
    pinMode(PIN_BIN1, OUTPUT);
    pinMode(PIN_BIN2, OUTPUT);
    pinMode(PIN_STBY, OUTPUT);
    ledcAttach(PIN_PWMA, PWM_FREQ_HZ, PWM_RES_BITS);
    ledcAttach(PIN_PWMB, PWM_FREQ_HZ, PWM_RES_BITS);
    stopMotors();
}

static void setMotorDuty(const MotorChannel &ch, float signedDuty) {
    float d = signedDuty * (float)ch.sign;
    if (d >  1.0f) d =  1.0f;
    if (d < -1.0f) d = -1.0f;
    if (d >= 0.0f) {
        digitalWrite(ch.in1, HIGH);
        digitalWrite(ch.in2, LOW);
    } else {
        digitalWrite(ch.in1, LOW);
        digitalWrite(ch.in2, HIGH);
    }
    digitalWrite(PIN_STBY, HIGH);
    ledcWrite(ch.pwm, (uint32_t)lroundf(fabsf(d) * (float)PWM_MAX));
}

// ==================== HARDWARE PCNT QUADRATURE ====================
static pcnt_unit_handle_t initPCNTUnit(int pinA, int pinB) {
    pcnt_unit_handle_t unit = nullptr;
    pcnt_unit_config_t ucfg = {};
    ucfg.low_limit  = -30000;
    ucfg.high_limit =  30000;
    if (pcnt_new_unit(&ucfg, &unit) != ESP_OK) return nullptr;

    pcnt_glitch_filter_config_t fcfg = {};
    fcfg.max_glitch_ns = 1000;
    pcnt_unit_set_glitch_filter(unit, &fcfg);

    pcnt_chan_config_t cfgA = {};
    cfgA.edge_gpio_num  = pinA;
    cfgA.level_gpio_num = pinB;
    pcnt_channel_handle_t chA = nullptr;
    if (pcnt_new_channel(unit, &cfgA, &chA) != ESP_OK) return nullptr;

    pcnt_chan_config_t cfgB = {};
    cfgB.edge_gpio_num  = pinB;
    cfgB.level_gpio_num = pinA;
    pcnt_channel_handle_t chB = nullptr;
    if (pcnt_new_channel(unit, &cfgB, &chB) != ESP_OK) return nullptr;

    pcnt_channel_set_edge_action(chA, PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE);
    pcnt_channel_set_level_action(chA, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);
    pcnt_channel_set_edge_action(chB, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE);
    pcnt_channel_set_level_action(chB, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);

    gpio_pullup_en((gpio_num_t)pinA);
    gpio_pullup_en((gpio_num_t)pinB);

    pcnt_unit_enable(unit);
    pcnt_unit_clear_count(unit);
    pcnt_unit_start(unit);
    return unit;
}

static bool initEncoders() {
    if (!pcntLeft)  pcntLeft  = initPCNTUnit(PIN_ENC_L_A, PIN_ENC_L_B);
    if (!pcntRight) pcntRight = initPCNTUnit(PIN_ENC_R_A, PIN_ENC_R_B);
    return (pcntLeft != nullptr && pcntRight != nullptr);
}

static void clearEncoders() {
    if (pcntLeft)  pcnt_unit_clear_count(pcntLeft);
    if (pcntRight) pcnt_unit_clear_count(pcntRight);
}

static void readSignedEncoderDeltas(int &dL, int &dR) {
    int rawL = 0, rawR = 0;
    if (pcntLeft) {
        pcnt_unit_get_count(pcntLeft, &rawL);
        pcnt_unit_clear_count(pcntLeft);
    }
    if (pcntRight) {
        pcnt_unit_get_count(pcntRight, &rawR);
        pcnt_unit_clear_count(pcntRight);
    }
    dL = rawL * LEFT_ENC_SIGN;
    dR = rawR * RIGHT_ENC_SIGN;
}

// ==================== BMI160 I2C1 DRIVER ====================
static int8_t bmiI2cRead(uint8_t devAddr, uint8_t regAddr, uint8_t *data, uint16_t len) {
    Wire1.beginTransmission(devAddr);
    Wire1.write(regAddr);
    if (Wire1.endTransmission(false) != 0) return BMI160_E_COM_FAIL;
    if (Wire1.requestFrom(devAddr, (size_t)len, true) != (size_t)len) return BMI160_E_COM_FAIL;
    for (uint16_t i = 0; i < len; ++i) data[i] = (uint8_t)Wire1.read();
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

void IRAM_ATTR imuDrdyISR() {
    imuIntCount = imuIntCount + 1;
}

// ==================== BLUEPAD32 CALLBACKS ====================
void onConnectedController(ControllerPtr ctl) {
    if (activeCtl == nullptr) {
        activeCtl = ctl;
        Term.printf("\n[BLE] Gamepad CONNECTED: %s\n", ctl->getModelName().c_str());
    }
}

void onDisconnectedController(ControllerPtr ctl) {
    if (activeCtl == ctl) {
        activeCtl = nullptr;
        Term.println("\n[BLE] Gamepad DISCONNECTED.");
    }
}

// ==================== CONNECTION SELF-TESTS ====================
static bool testINA226() {
    Term.println("\n[1/5] INA226 Battery Monitor (I2C0: SDA=41, SCL=42, addr=0x40)");
    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, 400000);
    Wire.setTimeOut(10);
    scanI2CBus(Wire, "I2C0", PIN_I2C_SDA, PIN_I2C_SCL);

    if (!ina226.begin()) {
        Term.println("  [FAIL] INA226 not responding at 0x40 (check 3.3V, GND, SDA=41, SCL=42, A0/A1=GND).");
        return false;
    }
    ina226.setAverage(INA226_16_SAMPLES);
    ina226.setBusVoltageConversionTime(INA226_1100_us);
    ina226.setShuntVoltageConversionTime(INA226_1100_us);
    ina226.setModeShuntBusContinuous();
    delay(40);

    uint16_t mfg = ina226.getManufacturerID();
    uint16_t die = ina226.getDieID();
    float vBus   = ina226.getBusVoltage();
    float vShunt = ina226.getShuntVoltage_mV();
    int err      = ina226.getLastError();

    Term.printf("  IDs: Mfg=0x%04X (expect 0x5449), Die=0x%04X (expect 0x2260), err=%d\n", mfg, die, err);
    Term.printf("  Vbus = %.3f V (%.2f V/cell for 3S) | Vshunt = %.3f mV\n", vBus, vBus / 3.0f, vShunt);

    if (err != 0 || mfg != 0x5449 || die != 0x2260) {
        Term.println("  [FAIL] Unexpected INA226 ID or I2C read error.");
        return false;
    }
    if (vBus < 6.0f) {
        Term.println("  [WARN] INA226 I2C OK, but Vbus < 6.0 V (3S battery disconnected or switch OFF).");
    } else if (vBus < 9.9f) {
        Term.println("  [WARN] INA226 OK, but 3S battery is LOW (< 9.9 V / 3.3 V per cell) — charge pack!");
    } else if (vBus > 13.0f) {
        Term.println("  [WARN] Vbus > 13.0 V — verify 3S pack voltage and VBS wiring!");
    } else {
        Term.println("  [PASS] INA226 wiring & 3S pack voltage healthy.");
    }
    return true;
}

static bool testBMI160() {
    Term.println("\n[2/5] DFRobot Gravity BMI160 IMU (I2C1: SDA=11, SCL=12, INT1=9)");
    Wire1.begin(PIN_IMU_SDA, PIN_IMU_SCL, 400000);
    Wire1.setTimeOut(5);
    delay(10);
    scanI2CBus(Wire1, "I2C1", PIN_IMU_SDA, PIN_IMU_SCL);

    bmi160Dev.intf     = BMI160_I2C_INTF;
    bmi160Dev.read     = bmiI2cRead;
    bmi160Dev.write    = bmiI2cWrite;
    bmi160Dev.delay_ms = bmiDelayMs;

    bmi160Dev.id = BMI160_ADDR_PRIMARY;
    if (bmi160_init(&bmi160Dev) != BMI160_OK) {
        bmi160Dev.id = BMI160_ADDR_ALT;
        if (bmi160_init(&bmi160Dev) != BMI160_OK) {
            Term.println("  [FAIL] BMI160 not found at 0x69 or 0x68 (check + -> 3.3V, GND, D->11, C->12).");
            return false;
        }
    }
    Term.printf("  BMI160 detected at 0x%02X | Chip ID = 0x%02X (expect 0xD1)\n",
                bmi160Dev.id, bmi160Dev.chip_id);

    bmi160Dev.accel_cfg.odr   = BMI160_ACCEL_ODR_800HZ;
    bmi160Dev.accel_cfg.range = BMI160_ACCEL_RANGE_2G;
    bmi160Dev.accel_cfg.bw    = BMI160_ACCEL_BW_OSR4_AVG1;
    bmi160Dev.accel_cfg.power = BMI160_ACCEL_NORMAL_MODE;

    bmi160Dev.gyro_cfg.odr    = BMI160_GYRO_ODR_800HZ;
    bmi160Dev.gyro_cfg.range  = BMI160_GYRO_RANGE_500_DPS;
    bmi160Dev.gyro_cfg.bw     = BMI160_GYRO_BW_OSR2_MODE;
    bmi160Dev.gyro_cfg.power  = BMI160_GYRO_NORMAL_MODE;

    if (bmi160_set_sens_conf(&bmi160Dev) != BMI160_OK) {
        Term.println("  [FAIL] Failed to configure BMI160 800 Hz accel/gyro ODR.");
        return false;
    }

    struct bmi160_int_settg intCfg   = {};
    intCfg.int_channel               = BMI160_INT_CHANNEL_1;
    intCfg.int_type                  = BMI160_ACC_GYRO_DATA_RDY_INT;
    intCfg.int_pin_settg.output_en   = BMI160_ENABLE;
    intCfg.int_pin_settg.output_mode = BMI160_DISABLE; // Push-pull
    intCfg.int_pin_settg.output_type = BMI160_ENABLE;  // Active-high
    intCfg.int_pin_settg.edge_ctrl   = BMI160_DISABLE; // Non-latched DRDY
    intCfg.int_pin_settg.input_en    = BMI160_DISABLE;
    intCfg.int_pin_settg.latch_dur   = BMI160_LATCH_DUR_NONE;
    if (bmi160_set_int_config(&intCfg, &bmi160Dev) != BMI160_OK) {
        Term.println("  [FAIL] Failed to configure BMI160 INT1 DRDY.");
        return false;
    }

    // Measure INT1 interrupt frequency over 500 ms
    pinMode(PIN_IMU_INT1, INPUT);
    detachInterrupt(digitalPinToInterrupt(PIN_IMU_INT1));
    imuIntCount = 0;
    attachInterrupt(digitalPinToInterrupt(PIN_IMU_INT1), imuDrdyISR, RISING);
    delay(500);
    uint32_t pulses = imuIntCount;
    float intHz = (float)pulses * 2.0f;

    // Average 100 samples to check gravity vector and gyro zero-rate
    double sx = 0, sy = 0, sz = 0, gx = 0, gy = 0, gz = 0;
    int okReads = 0;
    for (int i = 0; i < 100; ++i) {
        struct bmi160_sensor_data acc = {}, gyr = {};
        if (bmi160_get_sensor_data(BMI160_ACCEL_SEL | BMI160_GYRO_SEL, &acc, &gyr, &bmi160Dev) == BMI160_OK) {
            sx += (double)(IMU_XY_SIGN * acc.x) / ACC_1G_LSB;
            sy += (double)(IMU_XY_SIGN * acc.y) / ACC_1G_LSB;
            sz += (double)acc.z / ACC_1G_LSB;
            gx += (double)(IMU_XY_SIGN * gyr.x) * GYRO_LSB_TO_DPS;
            gy += (double)(IMU_XY_SIGN * gyr.y) * GYRO_LSB_TO_DPS;
            gz += (double)gyr.z * GYRO_LSB_TO_DPS;
            ++okReads;
        }
        delayMicroseconds(1250);
    }

    if (okReads < 80) {
        Term.printf("  [FAIL] Only %d/100 IMU burst reads succeeded.\n", okReads);
        return false;
    }

    double ax = sx / okReads, ay = sy / okReads, az = sz / okReads;
    double gMag  = sqrt(ax * ax + ay * ay + az * az);
    double pitch = atan2(-ax, az) * 57.29578;
    double roll  = atan2(ay, az) * 57.29578;
    Term.printf("  INT1 (GPIO %d): %.1f Hz (expect ~800 Hz)\n", PIN_IMU_INT1, intHz);
    Term.printf("  Accel: X=%+.3fg Y=%+.3fg Z=%+.3fg | |g|=%.3fg | Pitch=%+.2fdeg Roll=%+.2fdeg\n",
                ax, ay, az, gMag, pitch, roll);
    Term.printf("  Gyro : X=%+.2f Y(pitch)=%+.2f Z(yaw)=%+.2f deg/s\n",
                gx / okReads, gy / okReads, gz / okReads);

    bool intOk  = (intHz >= 650.0f && intHz <= 950.0f);
    bool gravOk = (gMag >= 0.85 && gMag <= 1.15);
    if (!intOk) {
        Term.println("  [FAIL] INT1 pulse rate out of range — check BMI160 INT1 -> GPIO 9 wire!");
    }
    if (!gravOk) {
        Term.println("  [FAIL] Gravity magnitude abnormal — check BMI160 power/orientation!");
    }
    if (intOk && gravOk) {
        Term.println("  [PASS] BMI160 I2C1, 800 Hz INT1 DRDY, and accel/gyro readings OK.");
        if (az < 0.70) {
            Term.println("  [NOTE] accZ < 0.70g right now — hold robot upright to check zero pitch/roll.");
        }
    }
    return (intOk && gravOk);
}

static bool testEncodersStatic() {
    Term.println("\n[3/5] Quadrature Encoders (PCNT 4x: L=18/21, R=38/39)");
    bool ok = initEncoders();
    delay(5);
    int la = gpio_get_level((gpio_num_t)PIN_ENC_L_A);
    int lb = gpio_get_level((gpio_num_t)PIN_ENC_L_B);
    int ra = gpio_get_level((gpio_num_t)PIN_ENC_R_A);
    int rb = gpio_get_level((gpio_num_t)PIN_ENC_R_B);
    Term.printf("  PCNT init: %s | Idle pin levels (pull-ups ON): LA=%d LB=%d | RA=%d RB=%d\n",
                ok ? "OK" : "FAIL", la, lb, ra, rb);
    if (ok) {
        Term.println("  [PASS] PCNT hardware counters ready (press 'e' to spin wheels by hand, 'm' for motor check).");
    } else {
        Term.println("  [FAIL] Failed to initialize ESP32-S3 PCNT units.");
    }
    return ok;
}

static void runAllStaticChecks() {
    stopMotors();
    streamMode = MODE_IDLE;
    Term.println("\n================================================================");
    Term.println("  ESP32-S3 SELF-BALANCING ROBOT — HARDWARE CONNECTION TEST");
    Term.println("  Safety: TB6612FNG STBY=LOW (motors stay OFF until you press m/l/r/d)");
    Term.println("================================================================");

    inaOk = testINA226();
    imuOk = testBMI160();
    encOk = testEncodersStatic();

    Term.println("\n[4/5] TB6612FNG Motor Driver Pins (STBY=17, L=4/5/6, R=7/15/16)");
    Term.println("  [PASS] PWM (25 kHz 10-bit) & direction GPIOs initialized, STBY=LOW (safe).");

    Term.println("\n[5/5] Bluepad32 BLE Gamepad");
    if (activeCtl && activeCtl->isConnected()) {
        Term.printf("  [PASS] Connected: %s\n", activeCtl->getModelName().c_str());
    } else {
        Term.println("  [INFO] BLE active — put controller in pairing mode and press 'g' to test sticks/triggers.");
    }

    Term.println("\n---------------------------- SUMMARY ---------------------------");
    Term.printf("  INA226 (I2C0 41/42)        : %s\n", inaOk ? "PASS" : "FAIL");
    Term.printf("  BMI160 + INT1 (11/12/9)    : %s\n", imuOk ? "PASS" : "FAIL");
    Term.printf("  Encoders PCNT (18/21/38/39): %s\n", encOk ? "PASS" : "FAIL");
    Term.println("  TB6612FNG + Motors         : Run 'm' (LIFT WHEELS OFF FLOOR FIRST!)");
    Term.printf("  BLE Gamepad                : %s\n", (activeCtl && activeCtl->isConnected()) ? "CONNECTED" : "WAITING (press 'g')");
    Term.println("----------------------------------------------------------------");
}

// ==================== MOTOR + ENCODER CLOSED-LOOP TEST ====================
static bool testAborted = false;

static void drainTermInput() {
    while (Term.available()) {
        Term.read();
    }
}

static bool abortRequested() {
    if (testAborted) return true;
    while (Term.available()) {
        const char *src = nullptr;
        int c = Term.readWithSource(src);
        if (c == 's' || c == 'S' || c == ' ') {
            stopMotors();
            testAborted = true;
            Term.printf("\n  [ABORT] Emergency STOP triggered! (reason: received '%c' [0x%02X] on %s)\n",
                        (char)c, (unsigned)(c & 0xFF), src);
            return true;
        }
    }
    return false;
}

static bool runMotorPulse(const MotorChannel &ch, bool expectLeft, float duty, const char *dirLabel) {
    float vBefore = inaOk ? ina226.getBusVoltage() : 0.0f;
    clearEncoders();
    setMotorDuty(ch, duty);

    uint32_t t0 = millis();
    float vMin = vBefore;
    while (millis() - t0 < 600) {
        if (abortRequested()) return false;
        if (inaOk) {
            float v = ina226.getBusVoltage();
            if (v > 0.1f && v < vMin) vMin = v;
        }
        BP32.update();
        delay(20);
    }
    stopMotors();
    delay(250);

    int dL = 0, dR = 0;
    readSignedEncoderDeltas(dL, dR);

    int expectedSign = (duty > 0.0f) ? 1 : -1;
    int primary   = expectLeft ? dL : dR;
    int secondary = expectLeft ? dR : dL;

    Term.printf("  %s %-3s (duty=%+.0f%%): dL=%+6d, dR=%+6d", ch.name, dirLabel, duty * 100.0f, dL, dR);
    if (inaOk) {
        Term.printf(" | Vb=%.2f->%.2fV", vBefore, vMin);
    }
    Term.print(" => ");

    if (primary * expectedSign > 50 && abs(secondary) < 30) {
        Term.println("[PASS] Direction & encoder match!");
        return true;
    } else if (primary * expectedSign < -50 && abs(secondary) < 30) {
        Term.println("[FAIL] POLARITY REVERSED! Swap motor +/- wires OR flip sign in sketch.cpp.");
        return false;
    } else if (abs(secondary) > 50 && abs(primary) < 30) {
        Term.println("[FAIL] LEFT/RIGHT ENCODERS SWAPPED! (wrong encoder counted).");
        return false;
    } else if (abs(dL) < 20 && abs(dR) < 20) {
        Term.println("[FAIL] NO MOTION DETECTED (check 12V VM power, STBY=17, PWM/IN pins, or encoder 3.3V/A/B).");
        return false;
    } else {
        Term.println("[WARN] Unexpected counts on both wheels — check wiring/grounding.");
        return false;
    }
}

static void testSingleMotor(const MotorChannel &ch, bool expectLeft, bool resetAbort = true) {
    stopMotors();
    streamMode = MODE_IDLE;
    if (resetAbort) {
        testAborted = false;
        drainTermInput();
    }
    Term.printf("\n--- Motor + Encoder Test: %s (LIFT WHEELS OFF FLOOR! Press 's' to abort) ---\n", ch.name);
    if (inaOk) {
        float vb = ina226.getBusVoltage();
        if (vb < 6.0f) {
            Term.printf("  [WARN] Vbus=%.2f V (< 6 V). Motors need 3S 18650 pack connected to TB6612FNG VM!\n", vb);
        }
    }
    delay(300);
    if (abortRequested()) return;
    bool okFwd = runMotorPulse(ch, expectLeft, +0.25f, "FWD");
    if (testAborted || abortRequested()) {
        Term.printf("  Result %s: ABORTED\n", ch.name);
        return;
    }
    delay(300);
    if (abortRequested()) {
        Term.printf("  Result %s: ABORTED\n", ch.name);
        return;
    }
    bool okRev = runMotorPulse(ch, expectLeft, -0.25f, "REV");
    stopMotors();
    if (testAborted) {
        Term.printf("  Result %s: ABORTED\n", ch.name);
        return;
    }
    Term.printf("  Result %s: %s\n", ch.name, (okFwd && okRev) ? "PASS" : "CHECK WIRING ABOVE");
}

static void measureBreakawayDeadband() {
    stopMotors();
    streamMode  = MODE_IDLE;
    testAborted = false;
    drainTermInput();
    Term.println("\n--- Measuring Motor Breakaway Duty (0% -> 30% in 0.5% steps, press 's' to abort) ---");

    const MotorChannel channels[2] = { MOTOR_L, MOTOR_R };
    for (int m = 0; m < 2; ++m) {
        bool isLeft = (m == 0);
        for (int dir = 0; dir < 2; ++dir) {
            float sign = (dir == 0) ? 1.0f : -1.0f;
            float foundDuty = -1.0f;
            clearEncoders();
            for (int step = 1; step <= 60; ++step) {
                if (abortRequested()) return;
                float duty = step * 0.005f;
                setMotorDuty(channels[m], sign * duty);
                delay(45);
                int dL = 0, dR = 0;
                readSignedEncoderDeltas(dL, dR);
                int moved = isLeft ? abs(dL) : abs(dR);
                if (moved >= 5) {
                    foundDuty = duty;
                    break;
                }
            }
            stopMotors();
            delay(350);
            if (foundDuty > 0.0f) {
                Term.printf("  %s %-3s breakaway: %.1f%% (suggested DEADBAND_DUTY ~85%% = %.3f)\n",
                            channels[m].name, dir == 0 ? "FWD" : "REV",
                            foundDuty * 100.0f, foundDuty * 0.85f);
            } else {
                Term.printf("  %s %-3s breakaway: >30%% (no motion — check VM power / encoder)\n",
                            channels[m].name, dir == 0 ? "FWD" : "REV");
            }
        }
    }
}

// ==================== MENU & LIVE STREAMS ====================
static void printHelp() {
    Term.println("\n========================= TEST MENU ============================");
    Term.println("  [a] Run all non-destructive connection checks (INA226/BMI160/INT1/Enc/BLE)");
    Term.println("  [i] Live IMU stream (tilt FWD -> +pitch & +gyrP; turn LEFT -> +gyrY)");
    Term.println("  [e] Live Encoder manual spin (1 FWD turn -> ~+2059 ticks each wheel)");
    Term.println("  [b] Live INA226 battery voltage & shunt monitor");
    Term.println("  [g] Live BLE Gamepad monitor (RT throttle, LT brake, Left Stick X)");
    Term.println("  [m] Guided Motor+Encoder test BOTH wheels (LIFT ROBOT OFF FLOOR!)");
    Term.println("  [l] Test LEFT motor + encoder only  (LIFT ROBOT OFF FLOOR!)");
    Term.println("  [r] Test RIGHT motor + encoder only (LIFT ROBOT OFF FLOOR!)");
    Term.println("  [d] Measure exact motor breakaway DEADBAND_DUTY (0% -> 30%)");
    Term.println("  [s] or [Space] EMERGENCY STOP motors & stop live stream");
    Term.println("  [h] Print this menu & pinout");
    Term.println("----------------------------------------------------------------");
    Term.println("  Pinout: BMI160 SDA=11 SCL=12 INT1=9 (+3.3V!) | INA226 SDA=41 SCL=42");
    Term.println("          TB6612 STBY=17 L(PWMA=4,AIN=5/6) R(PWMB=7,BIN=15/16)");
    Term.println("          Encoders L=18/21 R=38/39 (+3.3V)");
    Term.println("================================================================");
}

static void handleSerialCommand() {
    while (Term.available()) {
        int raw = Term.read();
        if (raw < 0) break;
        char c = (char)raw;
        if (c == '\r' || c == '\n') continue;

        switch (c) {
            case 's':
            case 'S':
            case ' ':
                stopMotors();
                streamMode = MODE_IDLE;
                Term.println("\n[STOP] Motors OFF (STBY=LOW), live stream stopped.");
                break;
            case 'a':
            case 'A':
                runAllStaticChecks();
                printHelp();
                break;
            case 'i':
            case 'I':
                stopMotors();
                streamMode   = MODE_IMU;
                lastIntSnap  = imuIntCount;
                lastStreamMs = millis();
                Term.println("\n[IMU STREAM] Tilt FWD -> expect +pitch & +gyrP | Turn LEFT -> +gyrY (press 's' to stop)");
                break;
            case 'e':
            case 'E':
                stopMotors();
                clearEncoders();
                streamTicksL = 0;
                streamTicksR = 0;
                streamMode   = MODE_ENC;
                lastStreamMs = millis();
                Term.println("\n[ENCODER STREAM] Spin wheels forward by hand (~+2059 ticks/rev; press 's' to stop)");
                break;
            case 'b':
            case 'B':
                stopMotors();
                streamMode   = MODE_BATT;
                lastStreamMs = millis();
                Term.println("\n[BATTERY STREAM] Live INA226 readings (press 's' to stop)");
                break;
            case 'g':
            case 'G':
                stopMotors();
                streamMode   = MODE_GAMEPAD;
                lastStreamMs = millis();
                Term.println("\n[GAMEPAD STREAM] Pair BLE gamepad & move RT/LT/Left-Stick (press 's' to stop)");
                break;
            case 'm':
            case 'M':
                testAborted = false;
                drainTermInput();
                testSingleMotor(MOTOR_L, true, false);
                if (!testAborted && !abortRequested()) {
                    delay(400);
                    if (!abortRequested()) {
                        testSingleMotor(MOTOR_R, false, false);
                    }
                }
                break;
            case 'l':
            case 'L':
                testSingleMotor(MOTOR_L, true);
                break;
            case 'r':
            case 'R':
                testSingleMotor(MOTOR_R, false);
                break;
            case 'd':
            case 'D':
                measureBreakawayDeadband();
                break;
            case 'h':
            case 'H':
            case '?':
                printHelp();
                break;
            default:
                Term.printf("Unknown command '%c' (press 'h' for help).\n", c);
                break;
        }
    }
}

static void tickLiveStream() {
    uint32_t now = millis();
    if (streamMode == MODE_IDLE) return;

    if (streamMode == MODE_IMU && (now - lastStreamMs >= 100)) {
        uint32_t dtMs   = now - lastStreamMs;
        uint32_t curInt = imuIntCount;
        float intHz     = (dtMs > 0) ? ((float)(curInt - lastIntSnap) * 1000.0f / (float)dtMs) : 0.0f;
        lastIntSnap     = curInt;
        lastStreamMs    = now;

        struct bmi160_sensor_data acc = {}, gyr = {};
        if (imuOk && bmi160_get_sensor_data(BMI160_ACCEL_SEL | BMI160_GYRO_SEL, &acc, &gyr, &bmi160Dev) == BMI160_OK) {
            float ax    = (IMU_XY_SIGN * (float)acc.x) / ACC_1G_LSB;
            float ay    = (IMU_XY_SIGN * (float)acc.y) / ACC_1G_LSB;
            float az    = (float)acc.z / ACC_1G_LSB;
            float pitch = atan2f(-ax, az) * 57.29578f;
            float roll  = atan2f(ay, az) * 57.29578f;
            float gp    = (IMU_XY_SIGN * (float)gyr.y) * GYRO_LSB_TO_DPS;
            float gy    = (float)gyr.z * GYRO_LSB_TO_DPS;
            Term.printf("IMU | pitch=%+6.2fdeg roll=%+6.2fdeg | acc=(%+.2f,%+.2f,%+.2f)g | gyrP=%+6.1f gyrY=%+6.1fdps | INT1=%.0fHz\n",
                        pitch, roll, ax, ay, az, gp, gy, intHz);
        } else {
            Term.println("IMU | [FAIL] Read error (press 'a' to re-init BMI160)");
        }
    } else if (streamMode == MODE_ENC && (now - lastStreamMs >= 100)) {
        lastStreamMs = now;
        int dL = 0, dR = 0;
        readSignedEncoderDeltas(dL, dR);
        streamTicksL += dL;
        streamTicksR += dR;
        int la = gpio_get_level((gpio_num_t)PIN_ENC_L_A);
        int lb = gpio_get_level((gpio_num_t)PIN_ENC_L_B);
        int ra = gpio_get_level((gpio_num_t)PIN_ENC_R_A);
        int rb = gpio_get_level((gpio_num_t)PIN_ENC_R_B);
        Term.printf("ENC | L=%+7lld (%+5.2f rev, pins %d%d) | R=%+7lld (%+5.2f rev, pins %d%d)\n",
                    (long long)streamTicksL, (float)streamTicksL / CPR_WHEEL, la, lb,
                    (long long)streamTicksR, (float)streamTicksR / CPR_WHEEL, ra, rb);
    } else if (streamMode == MODE_BATT && (now - lastStreamMs >= 200)) {
        lastStreamMs = now;
        if (inaOk) {
            float vb = ina226.getBusVoltage();
            float vs = ina226.getShuntVoltage_mV();
            int err  = ina226.getLastError();
            Term.printf("INA226 | Vbus=%6.3f V (%.2f V/cell) | Vshunt=%+7.3f mV | err=%d\n",
                        vb, vb / 3.0f, vs, err);
        } else {
            Term.println("INA226 | [FAIL] Not detected at 0x40 (press 'a' to rescan)");
        }
    } else if (streamMode == MODE_GAMEPAD && (now - lastStreamMs >= 100)) {
        lastStreamMs = now;
        if (activeCtl && activeCtl->isConnected() && activeCtl->isGamepad()) {
            int32_t rtRaw = activeCtl->throttle();
            int32_t ltRaw = activeCtl->brake();
            int32_t sxRaw = activeCtl->axisX();
            float thr = applyDeadzone((float)rtRaw / 1023.0f, TRIGGER_DEADZONE);
            float brk = applyDeadzone((float)ltRaw / 1023.0f, TRIGGER_DEADZONE);
            float str = applyDeadzone((float)sxRaw / 512.0f,  STICK_DEADZONE);
            float cmdVel = (thr - brk) * MAX_SPEED_MPS;
            float cmdYaw = -str * MAX_YAW_RADS;
            Term.printf("BLE | RT=%4ld LT=%4ld LX=%+4ld | vel=%+.3fm/s yaw=%+.2frad/s | btn=0x%04X dpad=0x%02X\n",
                        (long)rtRaw, (long)ltRaw, (long)sxRaw,
                        cmdVel, cmdYaw, activeCtl->buttons(), activeCtl->dpad());
        } else {
            Term.println("BLE | Waiting for gamepad connection (put BLE controller in pairing mode)...");
        }
    }
}

// ==================== SETUP & LOOP ====================
void setup() {
    Term.begin(115200);
    delay(800); // Allow USB-Serial / UART monitor to attach cleanly
    initMotors();

    BP32.setup(&onConnectedController, &onDisconnectedController);
    BP32.enableVirtualDevice(false);

    usbSeen = Term.usbConnected();
    runAllStaticChecks();
    printHelp();
}

void loop() {
    BP32.update();

    // If user opens the native USB-Serial/JTAG monitor after boot, show summary & menu right away
    bool usbNow = Term.usbConnected();
    if (usbNow && !usbSeen) {
        delay(100);
        runAllStaticChecks();
        printHelp();
    }
    usbSeen = usbNow;

    handleSerialCommand();
    tickLiveStream();
    delay(10);
}

#endif // HW_CONNECTION_TEST
