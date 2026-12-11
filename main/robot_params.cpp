#include "robot_params.h"

#include <Preferences.h>
#include <ctype.h>
#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

namespace {

constexpr uint32_t NVS_MAGIC   = 0x42425031UL; // "BBP1"
constexpr uint16_t NVS_VERSION = 1;
constexpr const char *NVS_NS   = "bb_cfg";
constexpr const char *NVS_KEY  = "params";

struct NvsBlob {
    uint32_t    magic;
    uint16_t    version;
    uint16_t    size;
    RobotParams params;
};

static inline float clampfLocal(float x, float lo, float hi) {
    if (!isfinite(x)) return lo;
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

#define P_FLT(name, lo, hi, fl) { #name, offsetof(RobotParams, name), (lo), (hi), (uint8_t)(fl) }
#define P_INT(name, lo, hi, fl) { #name, offsetof(RobotParams, name), (lo), (hi), (uint8_t)((fl) | PF_INT) }

constexpr ParamDesc kParamTable[] = {
    // 1. Physical plant & motor model
    P_FLT(m_body,        0.10f,   5.0f,    PF_NEEDS_LQI),
    P_FLT(m_wheel,       0.005f,  1.0f,    PF_NEEDS_LQI),
    P_FLT(r_wheel,       0.010f,  0.15f,   PF_NEEDS_LQI),
    P_FLT(half_track,    0.030f,  0.40f,   PF_NONE),
    P_FLT(l_com,         0.010f,  0.30f,   PF_NEEDS_LQI),
    P_FLT(i_body,        1.0e-4f, 0.10f,   PF_NEEDS_LQI),
    P_FLT(i_rotor_refl,  0.0f,    5.0e-3f, PF_NEEDS_LQI),
    P_FLT(r_motor,       1.0f,    60.0f,   PF_NEEDS_LQI),
    P_FLT(kt_motor,      0.05f,   5.0f,    PF_NEEDS_LQI),
    P_FLT(emf_comp_frac, 0.0f,    1.0f,    PF_NEEDS_LQI),
    P_FLT(cpr_wheel,     100.0f,  20000.0f, PF_NONE),

    // 2. LQI balance weights
    P_FLT(q_pos,         0.1f,    5000.0f, PF_NEEDS_LQI),
    P_FLT(q_vel,         0.1f,    500.0f,  PF_NEEDS_LQI),
    P_FLT(q_theta,       1.0f,    5000.0f, PF_NEEDS_LQI),
    P_FLT(q_theta_dot,   0.01f,   200.0f,  PF_NEEDS_LQI),
    P_FLT(q_int_pos,     0.0f,    2000.0f, PF_NEEDS_LQI),
    P_FLT(r_weight,      0.1f,    200.0f,  PF_NEEDS_LQI),
    P_FLT(max_pos_int,   0.0f,    20.0f,   PF_NONE),

    // 3. Balance setpoint, tilt priority & deadband
    P_FLT(theta_offset_deg,    -15.0f, 15.0f, PF_NONE),
    P_FLT(tilt_cutoff_deg,      15.0f, 65.0f, PF_NONE),
    P_FLT(reengage_tilt_deg,     2.0f, 25.0f, PF_NONE),
    P_FLT(tilt_prio_start_deg,   1.0f, 30.0f, PF_NONE),
    P_FLT(tilt_prio_full_deg,    5.0f, 50.0f, PF_NONE),
    P_FLT(deadband_duty,         0.0f,  0.20f, PF_NONE),
    P_FLT(u_deadband_min,        0.05f, 3.0f,  PF_NONE),

    // 4. Drive, braking & position hold
    P_FLT(max_speed,           0.05f, 1.0f,   PF_NONE),
    P_FLT(max_accel,           0.05f, 3.0f,   PF_NONE),
    P_FLT(max_pos_lag,         0.02f, 1.0f,   PF_NONE),
    P_FLT(max_vel_fb,          0.05f, 1.0f,   PF_NONE),
    P_FLT(pos_int_vel_gate,    0.005f, 0.30f, PF_NONE),
    P_FLT(pos_int_drive_decay, 0.90f,  1.0f,  PF_NONE),
    P_FLT(stop_settle_vel,     0.005f, 0.20f, PF_NONE),
    P_FLT(stop_shove_dv,       0.005f, 0.30f, PF_NONE),
    P_INT(stop_settle_ticks,   10.0f,  600.0f, PF_NONE),

    // 5. Yaw controller & yaw estimator
    P_FLT(max_yaw_rads,      0.20f,  5.0f,   PF_NONE),
    P_FLT(kp_yaw_rate,       0.0f,   15.0f,  PF_NONE),
    P_FLT(ki_yaw_rate,       0.0f,   30.0f,  PF_NONE),
    P_FLT(kp_yaw_hold,       0.0f,   25.0f,  PF_NONE),
    P_FLT(ki_yaw_hold,       0.0f,   30.0f,  PF_NONE),
    P_FLT(kd_yaw_hold,       0.0f,   5.0f,   PF_NONE),
    P_FLT(max_yaw_volts,     0.5f,   8.0f,   PF_NONE),
    P_FLT(max_yaw_int,       0.0f,   10.0f,  PF_NONE),
    P_FLT(max_yaw_hold_int,  0.0f,   5.0f,   PF_NONE),
    P_FLT(yaw_kf_q_bias,     0.0f,   1.0e-3f, PF_NONE),
    P_FLT(yaw_zupt_r_rate,   1.0e-3f, 2.0f,  PF_NONE),
    P_INT(yaw_zupt_ticks,    10.0f,  800.0f, PF_NONE),
    P_FLT(yaw_zupt_tdot_max, 0.01f,  0.50f,  PF_NONE),
    P_FLT(yaw_zupt_gyro_max, 0.01f,  0.50f,  PF_NONE),
    P_FLT(yaw_enc_weight,    0.0f,   1.0f,   PF_NONE),
    P_FLT(yaw_enc_vel_max,   0.02f,  1.0f,   PF_NONE),
    P_FLT(yaw_enc_tdot_max,  0.05f,  3.0f,   PF_NONE),

    // 6. IMU biquads & Attitude / Velocity Kalman filters
    P_FLT(acc_lpf_hz,        5.0f,    200.0f, PF_NEEDS_LPF),
    P_FLT(gyr_lpf_hz,        10.0f,   250.0f, PF_NEEDS_LPF),
    P_FLT(att_q_angle,       1.0e-7f, 1.0e-2f, PF_NONE),
    P_FLT(att_q_bias,        1.0e-9f, 1.0e-4f, PF_NONE),
    P_FLT(att_q_leak,        0.0f,    1.0e-3f, PF_NONE),
    P_FLT(att_r_base,        1.0e-3f, 5.0f,    PF_NONE),
    P_FLT(att_r_dyn,         0.0f,    200.0f,  PF_NONE),
    P_FLT(gyro_leak_init,   -0.25f,   0.25f,   PF_LEAK_INIT),
    P_FLT(max_gyro_leak,     0.0f,    0.35f,   PF_NONE),
    P_FLT(att_leak_tilt_max, 0.05f,   0.60f,   PF_NONE),
    P_FLT(att_leak_yaw_min,  0.02f,   1.0f,    PF_NONE),
    P_FLT(a_axle_max,        1.0f,    30.0f,   PF_NONE),
    P_FLT(vel_q_pos,         1.0e-8f, 1.0e-2f, PF_NONE),
    P_FLT(vel_q_vel,         1.0e-4f, 5.0f,    PF_NONE),
    P_FLT(vel_r_pos,         1.0e-7f, 1.0e-2f, PF_NONE),

    // 7. Battery & safety cutoffs
    P_FLT(v_batt_fallback,       9.0f,  13.0f, PF_NONE),
    P_FLT(v_batt_cutoff,         8.5f,  12.0f, PF_NONE),
    P_FLT(v_batt_safe_floor,     6.5f,  11.0f, PF_NONE),
    P_INT(low_batt_ticks,        5.0f,  200.0f, PF_NONE),
    P_INT(imu_drdy_timeout_ms,   10.0f, 500.0f, PF_NONE),
    P_INT(imu_max_fails,         2.0f,  100.0f, PF_NONE),
};

constexpr size_t kParamCount = sizeof(kParamTable) / sizeof(kParamTable[0]);

static inline float readField(const RobotParams &p, const ParamDesc &d) {
    const uint8_t *base = reinterpret_cast<const uint8_t *>(&p);
    if (d.flags & PF_INT) {
        int32_t v = 0;
        memcpy(&v, base + d.offset, sizeof(v));
        return (float)v;
    }
    float v = 0.0f;
    memcpy(&v, base + d.offset, sizeof(v));
    return v;
}

static inline void writeField(RobotParams &p, const ParamDesc &d, float val) {
    uint8_t *base = reinterpret_cast<uint8_t *>(&p);
    float c = clampfLocal(val, d.minVal, d.maxVal);
    if (d.flags & PF_INT) {
        int32_t iv = (int32_t)lroundf(c);
        memcpy(base + d.offset, &iv, sizeof(iv));
    } else {
        memcpy(base + d.offset, &c, sizeof(c));
    }
}

static const ParamDesc *findParam(const char *key, size_t len) {
    for (size_t i = 0; i < kParamCount; ++i) {
        if (strlen(kParamTable[i].key) == len && strncmp(kParamTable[i].key, key, len) == 0) {
            return &kParamTable[i];
        }
    }
    return nullptr;
}

} // namespace

void robotParamsSetDefaults(RobotParams &p) {
    p = RobotParams{};
}

void robotParamsSanitize(RobotParams &p) {
    for (size_t i = 0; i < kParamCount; ++i) {
        writeField(p, kParamTable[i], readField(p, kParamTable[i]));
    }
    // Cross-field invariants
    if (p.tilt_prio_full_deg < p.tilt_prio_start_deg + 1.0f) {
        p.tilt_prio_full_deg = p.tilt_prio_start_deg + 1.0f;
    }
    if (p.reengage_tilt_deg >= p.tilt_cutoff_deg - 2.0f) {
        p.reengage_tilt_deg = p.tilt_cutoff_deg - 2.0f;
    }
    if (p.v_batt_safe_floor > p.v_batt_cutoff) {
        p.v_batt_safe_floor = p.v_batt_cutoff;
    }
}

void robotParamsApplyPresetStandstill(RobotParams &p) {
    p.q_pos       = 200.0f;
    p.q_vel       = 10.0f;
    p.q_theta     = 600.0f;
    p.q_theta_dot = 1.0f;
    p.q_int_pos   = 65.0f;
    p.r_weight    = 8.0f;
}

void robotParamsApplyPresetBalanced(RobotParams &p) {
    p.q_pos       = 80.0f;
    p.q_vel       = 8.0f;
    p.q_theta     = 500.0f;
    p.q_theta_dot = 1.0f;
    p.q_int_pos   = 28.0f;
    p.r_weight    = 7.0f;
}

ParamPatchResult robotParamsApplyJson(RobotParams &p, const char *json) {
    ParamPatchResult res;
    if (!json) return res;

    const char *s = json;
    while (*s) {
        // Find next quoted key
        const char *q1 = strchr(s, '"');
        if (!q1) break;
        const char *q2 = strchr(q1 + 1, '"');
        if (!q2) break;

        const char *colon = q2 + 1;
        while (*colon && isspace((unsigned char)*colon)) ++colon;
        if (*colon != ':') {
            s = q2 + 1;
            continue;
        }
        ++colon;
        while (*colon && isspace((unsigned char)*colon)) ++colon;

        char *endPtr = nullptr;
        float val = strtof(colon, &endPtr);
        if (endPtr && endPtr != colon && isfinite(val)) {
            const ParamDesc *d = findParam(q1 + 1, (size_t)(q2 - (q1 + 1)));
            if (d) {
                float oldV = readField(p, *d);
                writeField(p, *d, val);
                float newV = readField(p, *d);
                if (fabsf(newV - oldV) > 0.0f) {
                    ++res.updatedCount;
                    if (d->flags & PF_NEEDS_LQI) res.needsLqi = true;
                    if (d->flags & PF_NEEDS_LPF) res.needsLpf = true;
                    if (d->flags & PF_LEAK_INIT) res.leakReset = true;
                }
            }
            s = endPtr;
        } else {
            s = colon;
        }
    }

    robotParamsSanitize(p);
    return res;
}

int robotParamsFormatJson(const RobotParams &p, const float K[5],
                          float liveLeak, float liveYawBias, float livePitchBias,
                          bool savedInNvs, char *out, size_t outSize) {
    if (!out || outSize < 64) return -1;
    size_t pos = 0;

    auto append = [&](const char *s) {
        size_t n = strlen(s);
        if (pos + n >= outSize) return false;
        memcpy(out + pos, s, n);
        pos += n;
        out[pos] = '\0';
        return true;
    };

    if (!append("{\"params\":{")) return -1;
    char tmp[64];
    for (size_t i = 0; i < kParamCount; ++i) {
        const ParamDesc &d = kParamTable[i];
        float v = readField(p, d);
        int n = 0;
        if (d.flags & PF_INT) {
            n = snprintf(tmp, sizeof(tmp), "%s\"%s\":%ld", (i ? "," : ""), d.key, (long)lroundf(v));
        } else {
            n = snprintf(tmp, sizeof(tmp), "%s\"%s\":%.6g", (i ? "," : ""), d.key, (double)v);
        }
        if (n <= 0 || (size_t)n >= sizeof(tmp) || !append(tmp)) return -1;
    }

    int nTail = snprintf(
        tmp, sizeof(tmp), "},\"k\":[%.3f,%.3f,%.3f,%.3f,%.3f]",
        (double)K[0], (double)K[1], (double)K[2], (double)K[3], (double)K[4]);
    if (nTail <= 0 || (size_t)nTail >= sizeof(tmp) || !append(tmp)) return -1;

    char liveBuf[128];
    int nLive = snprintf(
        liveBuf, sizeof(liveBuf),
        ",\"live\":{\"leak\":%.4f,\"yb\":%.5f,\"pb\":%.5f},\"saved\":%d}",
        (double)liveLeak, (double)liveYawBias, (double)livePitchBias, savedInNvs ? 1 : 0);
    if (nLive <= 0 || (size_t)nLive >= sizeof(liveBuf) || !append(liveBuf)) return -1;

    return (int)pos;
}

bool robotParamsLoadNvs(RobotParams &p) {
    Preferences prefs;
    if (!prefs.begin(NVS_NS, true)) return false;
    NvsBlob blob = {};
    size_t got = prefs.getBytes(NVS_KEY, &blob, sizeof(blob));
    prefs.end();

    if (got != sizeof(blob) || blob.magic != NVS_MAGIC ||
        blob.version != NVS_VERSION || blob.size != sizeof(RobotParams)) {
        return false;
    }
    p = blob.params;
    robotParamsSanitize(p);
    return true;
}

bool robotParamsSaveNvs(const RobotParams &p) {
    Preferences prefs;
    if (!prefs.begin(NVS_NS, false)) return false;
    NvsBlob blob = {};
    blob.magic   = NVS_MAGIC;
    blob.version = NVS_VERSION;
    blob.size    = sizeof(RobotParams);
    blob.params  = p;
    size_t written = prefs.putBytes(NVS_KEY, &blob, sizeof(blob));
    prefs.end();
    return (written == sizeof(blob));
}

bool robotParamsClearNvs() {
    Preferences prefs;
    if (!prefs.begin(NVS_NS, false)) return false;
    bool ok = prefs.clear();
    prefs.end();
    return ok;
}
