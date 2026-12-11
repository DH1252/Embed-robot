#pragma once

#include <stddef.h>
#include <stdint.h>

// Complete set of live-tunable robot parameters (exposed via Web UI & persisted in NVS).
struct RobotParams {
    // 1. Physical plant & motor model (triggers LQI DARE recompute)
    float m_body        = 0.55f;     // Body mass excl. wheels (kg)
    float m_wheel       = 0.035f;    // Single wheel + hub mass (kg)
    float r_wheel       = 0.0325f;   // Wheel radius (m)
    float half_track    = 0.090f;    // Half wheel-to-wheel track (m)
    float l_com         = 0.064f;    // Axle-to-CoM height (m)
    float i_body        = 0.0020f;   // Body pitch inertia at CoM (kg*m^2)
    float i_rotor_refl  = 5.0e-5f;   // Reflected rotor inertia per wheel (kg*m^2)
    float r_motor       = 16.0f;     // Effective motor+gearbox resistance (Ohm)
    float kt_motor      = 0.88f;     // Motor torque / back-EMF constant (V/(rad/s))
    float emf_comp_frac = 0.65f;     // Partial back-EMF decoupling before DARE
    float cpr_wheel     = 2059.2f;   // 4x quadrature CPR per wheel rev

    // 2. LQI balance weights (triggers LQI DARE recompute)
    float q_pos       = 200.0f;
    float q_vel       = 10.0f;
    float q_theta     = 600.0f;
    float q_theta_dot = 1.0f;
    float q_int_pos   = 65.0f;
    float r_weight    = 8.0f;
    float max_pos_int = 3.5f;        // Anti-windup clamp (m*s)

    // 3. Balance setpoint, tilt priority & deadband
    float theta_offset_deg    = 0.0f;     // Balance angle offset (deg)
    float tilt_cutoff_deg     = 37.24f;   // ~0.65 rad shutdown
    float reengage_tilt_deg   = 8.59f;    // ~0.15 rad upright re-arm
    float tilt_prio_start_deg = 8.02f;    // ~0.14 rad start relaxing position hold
    float tilt_prio_full_deg  = 21.77f;   // ~0.38 rad 100% pitch/vel priority
    float deadband_duty       = 0.015f;   // Smooth stiction bias across zero crossing
    float u_deadband_min      = 0.50f;    // Smooth ramp window (V)

    // 4. Drive, braking & position hold
    float max_speed           = 0.25f;    // Max forward/reverse speed (m/s)
    float max_accel           = 0.50f;    // Max linear accel ramp (m/s^2)
    float max_pos_lag         = 0.15f;    // Position error clamp (m)
    float max_vel_fb          = 0.20f;    // Excess velocity-braking error cap (m/s)
    float pos_int_vel_gate    = 0.035f;   // Integrate posInt only below this speed (m/s)
    float pos_int_drive_decay = 0.996f;   // Decay factor per 400 Hz tick while driving/turning
    float stop_settle_vel     = 0.025f;   // Velocity threshold to lock pRef after drive (m/s)
    float stop_shove_dv       = 0.03f;    // Shove velocity jump threshold during settle (m/s)
    int32_t stop_settle_ticks = 120;      // Max braking settle ticks at 400 Hz (0.30 s)

    // 5. Yaw controller & yaw estimator
    float max_yaw_rads      = 1.50f;      // Max commanded yaw rate (rad/s)
    float kp_yaw_rate       = 1.40f;      // Active turn P gain
    float ki_yaw_rate       = 3.50f;      // Active turn I gain
    float kp_yaw_hold       = 4.00f;      // Heading-lock P gain
    float ki_yaw_hold       = 3.50f;      // Heading-lock I gain
    float kd_yaw_hold       = 0.45f;      // Heading-lock D gain
    float max_yaw_volts     = 3.50f;      // Max yaw differential voltage (V)
    float max_yaw_int       = 1.50f;      // Active turn integral clamp (rad)
    float max_yaw_hold_int  = 0.80f;      // Heading-lock integral clamp (rad*s)
    float yaw_kf_q_bias     = 1.0e-8f;    // Z-gyro bias drift variance (rad^2/s^3)
    float yaw_zupt_r_rate   = 0.04f;      // ZUPT stationary gyro variance (rad^2/s^2)
    int32_t yaw_zupt_ticks  = 80;         // Dead-still ticks before ZUPT (0.20 s)
    float yaw_zupt_tdot_max = 0.06f;      // Max |thetaDot| for ZUPT (rad/s)
    float yaw_zupt_gyro_max = 0.06f;      // Max |gyrY - bias| for ZUPT (rad/s)
    float yaw_enc_weight    = 0.85f;      // Max encoder-delta fusion weight
    float yaw_enc_vel_max   = 0.15f;      // Smooth fade-out |vel| ceiling (m/s)
    float yaw_enc_tdot_max  = 0.80f;      // Smooth fade-out |thetaDot| ceiling (rad/s)

    // 6. IMU biquads & Attitude / Velocity Kalman filters
    float acc_lpf_hz        = 45.0f;      // Accel Butterworth cutoff (Hz)
    float gyr_lpf_hz        = 80.0f;      // Gyro Butterworth cutoff (Hz)
    float att_q_angle       = 5.0e-5f;    // Attitude KF Q_angle
    float att_q_bias        = 1.0e-7f;    // Attitude KF Q_bias
    float att_q_leak        = 1.0e-6f;    // Attitude KF Q_leak
    float att_r_base        = 0.08f;      // Attitude KF nominal R
    float att_r_dyn         = 18.0f;      // Attitude KF dynamic accel variance gain
    float gyro_leak_init    = -0.013f;    // Initial Z->Y gyro cross-axis leak
    float max_gyro_leak     = 0.15f;      // Physical clamp on learned leak
    float att_leak_tilt_max = 0.25f;      // Max |theta| for leak adaptation (rad)
    float att_leak_yaw_min  = 0.15f;      // Min |yawRate| to add Q_leak (rad/s)
    float a_axle_max        = 12.0f;      // Clamp on encoder axle accel (m/s^2)
    float vel_q_pos         = 1.0e-6f;    // Velocity KF Q_pos
    float vel_q_vel         = 5.0e-2f;    // Velocity KF Q_vel
    float vel_r_pos         = 1.0e-5f;    // Velocity KF R_pos

    // 7. Battery & safety cutoffs
    float v_batt_fallback       = 11.4f;  // Fallback voltage if INA226 absent (V)
    float v_batt_cutoff         = 9.9f;   // Undervoltage cutoff (V)
    float v_batt_safe_floor     = 8.5f;   // Divide-by-zero floor (V)
    int32_t low_batt_ticks      = 30;     // 20 Hz debounce ticks (1.5 s)
    int32_t imu_drdy_timeout_ms = 50;     // IMU DRDY watchdog timeout (ms)
    int32_t imu_max_fails       = 10;     // Consecutive bad I2C reads before disarm
};

enum ParamFlags : uint8_t {
    PF_NONE      = 0,
    PF_INT       = 1 << 0,
    PF_NEEDS_LQI = 1 << 1,
    PF_NEEDS_LPF = 1 << 2,
    PF_LEAK_INIT = 1 << 3,
};

struct ParamDesc {
    const char *key;
    size_t      offset;
    float       minVal;
    float       maxVal;
    uint8_t     flags;
};

struct ParamPatchResult {
    int  updatedCount = 0;
    bool needsLqi     = false;
    bool needsLpf     = false;
    bool leakReset    = false;
};

void robotParamsSetDefaults(RobotParams &p);
void robotParamsSanitize(RobotParams &p);
void robotParamsApplyPresetStandstill(RobotParams &p);
void robotParamsApplyPresetBalanced(RobotParams &p);

// Parses a flat JSON object {"key":number,...} and updates matching fields in-place.
ParamPatchResult robotParamsApplyJson(RobotParams &p, const char *json);

// Formats full JSON response: {"params":{...},"k":[...],"live":{...},"saved":bool}
int robotParamsFormatJson(const RobotParams &p, const float K[5],
                          float liveLeak, float liveYawBias, float livePitchBias,
                          bool savedInNvs, char *out, size_t outSize);

// NVS persistence (namespace "bb_cfg")
bool robotParamsLoadNvs(RobotParams &p);
bool robotParamsSaveNvs(const RobotParams &p);
bool robotParamsClearNvs();
