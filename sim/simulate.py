"""MuJoCo 3D simulator for the ESP32-S3 self-balancing robot.

Ports the exact 800 Hz IMU / 400 Hz 5-state LQI + Yaw PI + tilt-priority
controller from main/sketch.cpp and runs it on a CAD-faithful MuJoCo model
(149.1 x 97.2 x 132.8 mm chassis, 65 x 26 mm wheels, top-mounted 3S 18650 pack).

Examples:
    # Interactive 3D viewer (Arrows/Numpad drive, Space stop, 7/F8 shove, 8/F9 payload, 9/Home reset)
    sim\\.venv\\Scripts\\python.exe sim/simulate.py

    # Headless standstill jitter comparison (standstill vs balanced preset)
    sim\\.venv\\Scripts\\python.exe sim/simulate.py --headless --preset standstill --plot sim/standstill.png

    # Test off-center +150 g payload (+20 mm forward) & external shove
    sim\\.venv\\Scripts\\python.exe sim/simulate.py --headless --payload-mass 0.15 --payload-offset-x 0.02 --shove 0.35
"""

from __future__ import annotations

import argparse
import math
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, Tuple

import mujoco
import numpy as np


# ==================== FIRMWARE CONSTANTS (mirrors main/sketch.cpp) ====================
FS_IMU = 800.0
DT_IMU = 1.0 / FS_IMU
TS_CTRL = 0.0025  # 400 Hz (2:1 decimation)

M_BODY_FW = 0.55
M_WHEEL_FW = 0.035
R_WHEEL = 0.0325  # 65 mm diameter, 26 mm width
HALF_TRACK_M = 0.090  # Half wheel-to-wheel track (180 mm track)
L_COM_FW = 0.064  # Top-mounted 3S 18650 battery pack
I_BODY_FW = 0.0020
I_ROTOR_REFL = 5.0e-5  # Reflected 1:46.8 motor rotor inertia per wheel (matches XML armature)
R_MOTOR = 16.0   # Effective resistance incl. 1:46.8 gearbox losses (calibrated from floor tests)
R_MOTOR_ARM = 6.7  # Electrical armature resistance (12 V / 1.8 A stall) for battery current draw
KT_MOTOR = 0.88  # 12V 130 RPM (13.6 rad/s no-load) -> Ke = 0.88 V/(rad/s)
EMF_COMP_FRAC = 0.65  # Partial back-EMF decoupling before DARE (cuts HF resonance gain 3.3x, zero phase lag)
GRAVITY = 9.81

CPR_WHEEL = 2059.2  # 11 PPR * 4x quadrature * 46.8:1
METERS_PER_TICK = (2.0 * math.pi * R_WHEEL) / CPR_WHEEL

ACC_LPF_HZ = 45.0
GYR_LPF_HZ = 80.0
BUTTERWORTH_Q = 0.70710678

TILT_CUTOFF_RAD = 0.65
REENGAGE_TILT_RAD = 0.15
TILT_PRIO_START_RAD = 0.14
TILT_PRIO_FULL_RAD = 0.38

MAX_SPEED_MPS = 0.25
MAX_ACCEL_MPS2 = 0.50
MAX_POS_LAG_M = 0.15
MAX_VEL_FB_MPS = 0.20
MAX_POS_INT_MS = 3.5

ATT_KF_R_BASE = 0.08
ATT_KF_R_DYN = 18.0       # Inflate accel variance during linear accel / shove impacts
MAX_GYRO_LEAK = 0.15      # Physical clamp on real-time learned gyro Z->Y leak (~+-8.5 deg)
ATT_KF_Q_LEAK = 1.0e-6    # Slow online leak drift tracking while actively turning
ATT_KF_P_LEAK_INIT = 1.6e-3  # Initial 1-sigma +-2.3 deg uncertainty (learns exact leak in 1-2 turns)
ATT_KF_P_LEAK_MAX = 2.5e-3   # Covariance cap (prevents windup)
ATT_KF_LEAK_TILT_MAX = 0.25  # Only adapt leak while upright (< ~14 deg) and balancing
ATT_KF_LEAK_YAW_MIN = 0.15   # Add Q_leak only while turning (> ~8.6 deg/s)
A_AXLE_MAX_MPS2 = 12.0    # Clamp encoder-derived axle acceleration before gravity compensation
POS_INT_VEL_GATE_MPS = 0.035  # Integrate CoM/slope trim only near rest (not during driving/shoves)
POS_INT_DRIVE_DECAY = 0.996   # Bleed stale heading-dependent slope trim during drive/turns (~0.6 s tau at 400 Hz)
STOP_SETTLE_VEL_MPS = 0.025
STOP_SHOVE_DV_MPS = 0.03
STOP_SETTLE_MAX_TICKS = 120   # Max 0.30 s braking settle window before anchoring p_ref

MAX_YAW_RADS = 1.50
KP_YAW_RATE = 1.40
KI_YAW_RATE = 3.50
KP_YAW_HOLD = 4.00        # Calm heading-lock P gain when cmd_yaw == 0 (V/rad, backlash-safe)
KI_YAW_HOLD = 3.50        # Heading-lock I gain to cancel motor mismatch while driving straight (V/(rad*s))
KD_YAW_HOLD = 0.45        # Heading-lock D damping on yaw rate (V/(rad/s))
MAX_YAW_VOLTS = 3.50
MAX_YAW_INT_RAD = 1.50
MAX_YAW_HOLD_INT = 0.80   # Heading-lock integral anti-windup clamp (rad*s -> up to 2.8 V trim)
YAW_RAD_PER_TICK_DIFF = METERS_PER_TICK / (2.0 * HALF_TRACK_M)
YAW_KF_Q_ANGLE = 1.0e-5   # Yaw angle process noise (rad^2/s)
YAW_KF_Q_BIAS = 1.0e-5    # Live Z-gyro bias drift tracking (rad^2/s^3)
YAW_KF_R_BASE = 0.02      # Standstill encoder heading variance (rad^2, backlash-smooth)
YAW_KF_R_DYN = 2.0        # Dynamic variance inflation during standstill rocking
YAW_ENC_VEL_MAX = 0.12    # Max |vel| (m/s) for standstill encoder yaw fusion
YAW_ENC_ACC_MAX = 2.5     # Max |a_axle| (m/s^2) for standstill encoder yaw fusion
YAW_ENC_UNLOCK_VEL = 0.22 # Unlock encoder anchor on hard shove (wheel-skid guard)
YAW_ENC_UNLOCK_ACC = 4.0  # Unlock encoder anchor on hard acceleration impact
YAW_ENC_LOCK_RATE = 0.10  # Lock encoder anchor once turn brake settles (< ~5.7 deg/s)
YAW_ENC_LOCK_FALLBACK_TICKS = 160  # 0.40 s failsafe lock if large gyro bias prevents settling

V_BATT = 11.4
R_BATT_INT = 0.20  # 3S 18650 pack internal resistance (Ohm) for realistic voltage sag
DEADBAND_DUTY = 0.015
U_DEADBAND_MIN = 0.50

# Tuning presets: (Q_diag[5], R_weight) for 130 RPM + 65 mm wheels + top 3S battery
PRESETS: Dict[str, Tuple[Tuple[float, float, float, float, float], float]] = {
    # Tight, calm station-keeping (HF resonance-safe, crisp shove catch & fast CoM trim)
    "standstill": ((200.0, 10.0, 600.0, 1.0, 65.0), 8.0),
    # Snappier general-purpose driving
    "balanced": ((80.0, 8.0, 500.0, 1.0, 28.0), 7.0),
}


def clamp(x: float, lo: float, hi: float) -> float:
    if x < lo:
        return lo
    if x > hi:
        return hi
    return x


def wrap_pi(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def tilt_pos_weight(abs_theta: float) -> float:
    return clamp(
        (TILT_PRIO_FULL_RAD - abs_theta) / (TILT_PRIO_FULL_RAD - TILT_PRIO_START_RAD),
        0.0,
        1.0,
    )


class BiquadLPF:
    """Direct-Form II biquad matching esp-dsp dsps_biquad_gen_lpf_f32."""

    def __init__(self, cutoff_hz: float, fs_hz: float, q: float = BUTTERWORTH_Q) -> None:
        w0 = 2.0 * math.pi * (cutoff_hz / fs_hz)
        c = math.cos(w0)
        s = math.sin(w0)
        alpha = s / (2.0 * q)
        a0 = 1.0 + alpha
        self.b0 = ((1.0 - c) * 0.5) / a0
        self.b1 = (1.0 - c) / a0
        self.b2 = self.b0
        self.a1 = (-2.0 * c) / a0
        self.a2 = (1.0 - alpha) / a0
        self.w0 = 0.0
        self.w1 = 0.0

    def step(self, x: float) -> float:
        d0 = x - self.a1 * self.w0 - self.a2 * self.w1
        y = self.b0 * d0 + self.b1 * self.w0 + self.b2 * self.w1
        self.w1 = self.w0
        self.w0 = d0
        return y

    def reset(self, steady_val: float = 0.0) -> None:
        denom = 1.0 + self.a1 + self.a2
        w = steady_val / denom if abs(denom) > 1e-9 else 0.0
        self.w0 = w
        self.w1 = w


class AttitudeKalman:
    """Exact 3-state pitch + gyro-bias + real-time gyro Z->Y leak Kalman filter from main/sketch.cpp."""

    def __init__(self) -> None:
        self.Q_angle = 5e-5
        self.Q_bias = 1e-7
        self.Q_leak = ATT_KF_Q_LEAK
        self.R_measure = ATT_KF_R_BASE
        self.reset()

    def reset(self, angle: float = 0.0, bias: float = 0.0, leak: float = 0.0) -> None:
        self.angle = angle
        self.bias = bias
        self.leak = leak
        self.P00 = 1e-4
        self.P01 = 0.0
        self.P02 = 0.0
        self.P11 = 1e-6
        self.P12 = 0.0
        self.P22 = ATT_KF_P_LEAK_INIT

    def update(
        self,
        accel_angle: float,
        gyro_pitch: float,
        yaw_rate: float,
        dt: float,
        r_meas: float | None = None,
        adapt_leak: bool = False,
    ) -> float:
        r_use = self.R_measure if r_meas is None else r_meas
        self.angle += dt * (gyro_pitch - self.bias - self.leak * yaw_rate)

        if adapt_leak:
            f02 = -dt * yaw_rate
        else:
            f02 = 0.0
            self.P02 = 0.0
            self.P12 = 0.0

        fp00 = self.P00 - dt * self.P01 + f02 * self.P02
        fp01 = self.P01 - dt * self.P11 + f02 * self.P12
        fp02 = self.P02 - dt * self.P12 + f02 * self.P22

        p00 = fp00 - dt * fp01 + f02 * fp02 + self.Q_angle * dt
        p01 = fp01
        p02 = fp02
        p11 = self.P11 + self.Q_bias * dt
        p12 = self.P12
        p22 = self.P22
        if adapt_leak and abs(yaw_rate) > ATT_KF_LEAK_YAW_MIN:
            p22 = min(ATT_KF_P_LEAK_MAX, p22 + self.Q_leak * dt)

        s = p00 + r_use
        inv_s = 1.0 / s
        k0 = p00 * inv_s
        k1 = p01 * inv_s
        k2 = (p02 * inv_s) if adapt_leak else 0.0
        y = accel_angle - self.angle
        # Wrap innovation to [-pi, +pi] so tumbles past +-180 deg never corrupt bias
        while y > math.pi:
            y -= 2.0 * math.pi
        while y < -math.pi:
            y += 2.0 * math.pi

        self.angle += k0 * y
        while self.angle > math.pi:
            self.angle -= 2.0 * math.pi
        while self.angle < -math.pi:
            self.angle += 2.0 * math.pi
        self.bias += k1 * y
        if adapt_leak:
            self.leak = clamp(self.leak + k2 * y, -MAX_GYRO_LEAK, MAX_GYRO_LEAK)

        omk0 = 1.0 - k0
        self.P00 = max(1e-12, omk0 * omk0 * p00 + k0 * k0 * r_use)
        self.P01 = omk0 * p01
        self.P02 = omk0 * p02
        self.P11 = max(1e-12, p11 - k1 * p01)
        self.P12 = p12 - k1 * p02
        self.P22 = clamp(p22 - k2 * p02, 1e-8, ATT_KF_P_LEAK_MAX)
        return self.angle


class YawKalman:
    """Exact 2-state [yawAngle, yawGyroBias] Kalman filter from main/sketch.cpp."""

    def __init__(self) -> None:
        self.Q_angle = YAW_KF_Q_ANGLE
        self.Q_bias = YAW_KF_Q_BIAS
        self.P11 = 2e-4
        self.reset()

    def reset(self, angle: float = 0.0, bias: float = 0.0, keep_p11: bool = False) -> None:
        self.angle = angle
        self.bias = bias
        self.P00 = 1e-4
        self.P01 = 0.0
        self.P11 = max(self.P11, 1e-4) if keep_p11 else 2e-4

    def predict(self, gyro_yaw: float, dt: float) -> float:
        self.angle = wrap_pi(self.angle + dt * (gyro_yaw - self.bias))
        return self.angle

    def update(self, enc_yaw: float, dt: float, r_meas: float = YAW_KF_R_BASE) -> float:
        fp00 = self.P00 - dt * self.P01
        fp01 = self.P01 - dt * self.P11
        p00 = fp00 - dt * fp01 + self.Q_angle * dt
        p01 = fp01
        p11 = self.P11 + self.Q_bias * dt

        inv_s = 1.0 / (p00 + r_meas)
        k0 = p00 * inv_s
        k1 = p01 * inv_s
        y = wrap_pi(enc_yaw - self.angle)

        self.angle = wrap_pi(self.angle + k0 * y)
        self.bias = clamp(self.bias + k1 * y, -0.5, 0.5)

        omk0 = 1.0 - k0
        self.P00 = max(1e-12, omk0 * omk0 * p00 + k0 * k0 * r_meas)
        self.P01 = omk0 * p01
        self.P11 = clamp(p11 - k1 * p01, 1e-12, 1e-3)
        return self.angle


class VelocityKalman:
    """Exact 2x2 encoder position + velocity Kalman filter from main/sketch.cpp."""

    def __init__(self) -> None:
        self.Q_pos = 1e-6
        self.Q_vel = 5e-2
        self.R_pos = 1e-5
        self.reset()

    def reset(self, init_pos: float = 0.0) -> None:
        self.pos = init_pos
        self.vel = 0.0
        self.P00 = 1e-4
        self.P01 = 0.0
        self.P10 = 0.0
        self.P11 = 1e-2

    def update(self, meas_pos: float, dt: float) -> float:
        self.pos += dt * self.vel
        p00 = self.P00 + dt * (self.P10 + self.P01) + dt * dt * self.P11 + self.Q_pos
        p01 = self.P01 + dt * self.P11
        p10 = self.P10 + dt * self.P11
        p11 = self.P11 + self.Q_vel

        s = p00 + self.R_pos
        k0 = p00 / s
        k1 = p10 / s
        y = meas_pos - self.pos

        self.pos += k0 * y
        self.vel += k1 * y

        self.P00 = (1.0 - k0) * p00
        self.P01 = (1.0 - k0) * p01
        self.P10 = p10 - k1 * p00
        self.P11 = p11 - k1 * p01
        return self.vel


def compute_lqi_dare(
    m_body: float,
    m_wheel: float,
    r_wheel: float,
    l_com: float,
    i_body: float,
    q_diag: Tuple[float, float, float, float, float],
    r_weight: float,
) -> np.ndarray:
    """Exact port of computeLQI_ESPDSP() from main/sketch.cpp."""
    i_wheel = 0.5 * m_wheel * r_wheel * r_wheel + I_ROTOR_REFL
    m_eff = m_body + 2.0 * m_wheel + (2.0 * i_wheel) / (r_wheel * r_wheel)
    j_eff = i_body + m_body * l_com * l_com
    det = m_eff * j_eff - (m_body * l_com) ** 2

    alpha = (2.0 * KT_MOTOR) / R_MOTOR
    beta = (2.0 * KT_MOTOR * KT_MOTOR) / R_MOTOR
    beta_eff = (1.0 - EMF_COMP_FRAC) * beta
    c_p = (j_eff / r_wheel + m_body * l_com) / det
    c_th = (m_eff + m_body * l_com / r_wheel) / det

    ac = np.array(
        [
            [0.0, 1.0, 0.0, 0.0, 0.0],
            [0.0, -c_p * beta_eff / r_wheel, -((m_body * l_com) ** 2) * GRAVITY / det, c_p * beta_eff, 0.0],
            [0.0, 0.0, 0.0, 1.0, 0.0],
            [0.0, c_th * beta_eff / r_wheel, m_eff * m_body * GRAVITY * l_com / det, -c_th * beta_eff, 0.0],
            [1.0, 0.0, 0.0, 0.0, 0.0],
        ],
        dtype=np.float64,
    )
    bc = np.array([0.0, c_p * alpha, 0.0, -c_th * alpha, 0.0], dtype=np.float64)

    ad = np.eye(5, dtype=np.float64)
    term = np.eye(5, dtype=np.float64)
    b_acc = np.eye(5, dtype=np.float64) * TS_CTRL
    for n in range(1, 5):
        term = (term @ ac) * (TS_CTRL / n)
        ad += term
        if n < 4:
            b_acc += term * (TS_CTRL / (n + 1))
    bd = (b_acc @ bc).reshape(5, 1)

    q = np.diag(np.array(q_diag, dtype=np.float64))
    p = q.copy()
    k = np.zeros((1, 5), dtype=np.float64)

    for _ in range(6000):
        pb = p @ bd
        inv_s = 1.0 / (r_weight + float((bd.T @ pb).item()))
        pa = p @ ad
        k = (bd.T @ pa) * inv_s
        p_next = q + ad.T @ pa - (ad.T @ pb) @ k
        p_next = 0.5 * (p_next + p_next.T)
        if np.max(np.abs(p_next - p)) < 1e-6 * max(1.0, float(np.max(np.abs(p_next)))):
            p = p_next
            break
        p = p_next

    k_vec = k.ravel()
    k_vec[1] -= EMF_COMP_FRAC * (KT_MOTOR / r_wheel)
    k_vec[3] += EMF_COMP_FRAC * KT_MOTOR
    return k_vec


def extract_mujoco_body_params(model: mujoco.MjModel) -> Tuple[float, float, float]:
    """Return exact (M_BODY, L_COM, I_BODY_yy) of the chassis body (excl. wheels)."""
    bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "chassis")
    m_body = float(model.body_mass[bid])
    l_com = float(model.body_ipos[bid][2])

    # Rotate diagonal principal inertia into body frame to get exact I_yy
    quat = model.body_iquat[bid]
    rot = np.zeros(9, dtype=np.float64)
    mujoco.mju_quat2Mat(rot, quat)
    r = rot.reshape(3, 3)
    inertia_body = r @ np.diag(model.body_inertia[bid]) @ r.T
    i_yy = float(inertia_body[1, 1])
    return m_body, l_com, i_yy


def quat_to_pitch_yaw(quat: np.ndarray) -> Tuple[float, float]:
    """Extract (pitch around +Y, yaw around +Z) from MuJoCo wxyz quaternion."""
    w, x, y, z = float(quat[0]), float(quat[1]), float(quat[2]), float(quat[3])
    sinp = clamp(2.0 * (w * y - z * x), -1.0, 1.0)
    pitch = math.asin(sinp)
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return pitch, yaw


@dataclass
class MotorModelConfig:
    stiction_nm: float = 0.020
    backlash_rad: float = math.radians(1.5)
    right_gain_scale: float = 1.0  # e.g. 0.92 for 8% weaker right motor
    hard_deadband: bool = False


class GearboxChannel:
    """Simulates PWM deadband + DC motor back-EMF + Coulomb stiction + gearbox lash."""

    def __init__(self, gain_scale: float, cfg: MotorModelConfig) -> None:
        self.gain_scale = gain_scale
        self.cfg = cfg
        self.lash_pos = 0.0
        self.last_current_a = 0.0

    def reset(self) -> None:
        self.lash_pos = 0.0
        self.last_current_a = 0.0

    def command_to_duty(self, voltage: float, v_batt_meas: float = V_BATT) -> float:
        abs_v = abs(voltage)
        if self.cfg.hard_deadband:
            duty = (abs_v / v_batt_meas + DEADBAND_DUTY) if abs_v > U_DEADBAND_MIN else 0.0
        else:
            bias = DEADBAND_DUTY * clamp(abs_v / U_DEADBAND_MIN, 0.0, 1.0)
            duty = abs_v / v_batt_meas + bias
        duty = clamp(duty, 0.0, 1.0)
        return -duty if voltage < 0.0 else duty

    def compute_torque(
        self,
        voltage: float,
        wheel_angle: float,
        wheel_vel: float,
        dt: float,
        v_batt_rail: float = V_BATT,
        v_batt_meas: float = V_BATT,
    ) -> float:
        duty = self.command_to_duty(voltage, v_batt_meas)
        v_term = duty * v_batt_rail * self.gain_scale
        tau_elec = KT_MOTOR * (v_term - KT_MOTOR * wheel_vel) / R_MOTOR
        # Supply-side average current draw for 3S battery voltage sag modeling
        i_arm = abs(v_term - KT_MOTOR * wheel_vel) / R_MOTOR_ARM
        self.last_current_a = abs(duty) * i_arm

        # Coulomb stiction around zero speed
        st = self.cfg.stiction_nm
        if st > 0.0:
            if abs(wheel_vel) < 0.05:
                if abs(tau_elec) <= st:
                    tau_net = 0.0
                else:
                    tau_net = tau_elec - math.copysign(st, tau_elec)
            else:
                tau_net = tau_elec - math.copysign(0.75 * st, wheel_vel)
        else:
            tau_net = tau_elec

        # Spur-gear backlash deadzone between motor shaft and wheel hub
        half_lash = 0.5 * self.cfg.backlash_rad
        if half_lash <= 1e-6:
            return tau_net

        # Inside the unloaded gap, motor speed is V_term/Kt -> relative slip rate = (R / Kt^2) * tau_net
        delta_vel = (R_MOTOR / (KT_MOTOR * KT_MOTOR)) * tau_net
        self.lash_pos = clamp(self.lash_pos + delta_vel * dt, -half_lash, half_lash)
        if self.lash_pos >= half_lash - 1e-7 and tau_net > 0.0:
            return tau_net
        if self.lash_pos <= -half_lash + 1e-7 and tau_net < 0.0:
            return tau_net
        return 0.0


class FirmwareController:
    """1:1 Python port of the ESP32-S3 controlTask in main/sketch.cpp."""

    def __init__(
        self,
        k_lqi: np.ndarray,
        add_noise: bool = True,
        seed: int = 42,
        gyro_z_to_y_leak: float = 0.0,
    ) -> None:
        self.k_lqi = k_lqi.astype(np.float64)
        self.add_noise = add_noise
        self.rng = np.random.default_rng(seed)
        self.gyro_z_to_y_leak = gyro_z_to_y_leak

        self.lpf_gyr_p = BiquadLPF(GYR_LPF_HZ, FS_IMU)
        self.lpf_gyr_y = BiquadLPF(GYR_LPF_HZ, FS_IMU)
        self.lpf_acc_x = BiquadLPF(ACC_LPF_HZ, FS_IMU)
        self.lpf_acc_z = BiquadLPF(ACC_LPF_HZ, FS_IMU)
        self.att_kf = AttitudeKalman()
        self.yaw_kf = YawKalman()
        self.vel_kf = VelocityKalman()

        # Simulated BMI160 true zero-rate offsets (removed by startup calibration)
        self.true_gyr_p_bias = 0.015 if add_noise else 0.0
        self.true_gyr_y_bias = -0.020 if add_noise else 0.0
        self.yaw_gyro_bias = self.true_gyr_y_bias
        self.reset()

    def reset(self, init_pitch: float = 0.0) -> None:
        self.lpf_gyr_p.reset(self.true_gyr_p_bias)
        self.lpf_gyr_y.reset(self.true_gyr_y_bias)
        self.lpf_acc_x.reset(-GRAVITY * math.sin(init_pitch))
        self.lpf_acc_z.reset(GRAVITY * math.cos(init_pitch))
        self.att_kf.reset(angle=init_pitch, bias=self.true_gyr_p_bias, leak=self.gyro_z_to_y_leak)
        self.yaw_kf.reset(angle=0.0, bias=self.yaw_gyro_bias)
        self.vel_kf.reset(init_pos=R_WHEEL * init_pitch)

        self.decim = 0
        self.low_z_ticks = 0
        self.is_balancing = False
        self.v_ref = 0.0
        self.p_ref = 0.0
        self.pos_int = 0.0
        self.yaw_int = 0.0
        self.yaw_hold_int = 0.0
        self.yaw_angle = 0.0
        self.yaw_ref = 0.0
        self.yaw_rate_enc = 0.0
        self.yaw_enc_locked = False
        self.yaw_enc_ref_ticks_diff = 0
        self.yaw_enc_lock_angle = 0.0
        self.yaw_unlock_ticks = 0
        self.prev_cmd_yaw = 0.0
        self.was_driving = False
        self.settle_ticks = 0
        self.settle_peak_v = 0.0
        self.prev_vel = 0.0
        self.a_axle = 0.0
        self.prev_ticks_l = 0
        self.prev_ticks_r = 0
        self.total_ticks_l = 0
        self.total_ticks_r = 0
        self.u_l = 0.0
        self.u_r = 0.0
        self.last_u_bal = 0.0
        self.last_u_yaw = 0.0
        self.last_theta = init_pitch

    def step_800hz(
        self,
        acc_xyz: np.ndarray,
        gyr_xyz: np.ndarray,
        enc_l_rad: float,
        enc_r_rad: float,
        cmd_vel: float,
        cmd_yaw: float,
    ) -> Tuple[float, float]:
        in_gyr_p = float(gyr_xyz[1]) + self.true_gyr_p_bias
        in_gyr_y = float(gyr_xyz[2]) + self.true_gyr_y_bias
        in_acc_x = float(acc_xyz[0])
        in_acc_z = float(acc_xyz[2])

        if self.add_noise:
            # BMI160 typical RMS noise at 800 Hz ODR
            in_gyr_p += float(self.rng.normal(0.0, 0.0035))
            in_gyr_y += float(self.rng.normal(0.0, 0.0035))
            in_acc_x += float(self.rng.normal(0.0, 0.04))
            in_acc_z += float(self.rng.normal(0.0, 0.04))

        gyr_p = self.lpf_gyr_p.step(in_gyr_p)
        gyr_y = self.lpf_gyr_y.step(in_gyr_y)
        acc_x = self.lpf_acc_x.step(in_acc_x)
        acc_z = self.lpf_acc_z.step(in_acc_z)

        # 800 Hz 2-state Yaw KF predict from Z-gyro
        yaw_rate = gyr_y - self.yaw_kf.bias
        if self.is_balancing:
            self.yaw_angle = self.yaw_kf.predict(gyr_y, DT_IMU)

        # Subtract encoder-derived axle acceleration from proper gravity and inflate R during accel/impacts
        if self.is_balancing:
            a_use = clamp(self.a_axle, -A_AXLE_MAX_MPS2, A_AXLE_MAX_MPS2)
            ax_grav = acc_x - a_use * math.cos(self.last_theta)
            az_grav = acc_z - a_use * math.sin(self.last_theta)
            acc_mag_err = abs(math.hypot(acc_x, acc_z) - GRAVITY)
            r_meas = ATT_KF_R_BASE + ATT_KF_R_DYN * (a_use * a_use + acc_mag_err * acc_mag_err)
        else:
            ax_grav = acc_x
            az_grav = acc_z
            r_meas = ATT_KF_R_BASE

        # Right-handed +Y pitch tilts body +X downward, so proper gravity projects onto -X
        acc_angle = math.atan2(-ax_grav, az_grav)
        adapt_leak = self.is_balancing and abs(self.att_kf.angle) < ATT_KF_LEAK_TILT_MAX and acc_z > 0.80 * GRAVITY
        theta = self.att_kf.update(acc_angle, gyr_p, yaw_rate, DT_IMU, r_meas, adapt_leak)
        theta_dot = gyr_p - self.att_kf.bias - self.att_kf.leak * yaw_rate
        self.last_theta = theta

        # 2:1 decimation -> 400 Hz LQI + Yaw PI
        self.decim ^= 1
        if self.decim:
            return self.u_l, self.u_r

        # Quantize wheel angles to exact 4x quadrature CPR (2059.2 ticks/rev)
        ticks_l = int(round(enc_l_rad * CPR_WHEEL / (2.0 * math.pi)))
        ticks_r = int(round(enc_r_rad * CPR_WHEEL / (2.0 * math.pi)))
        d_l = ticks_l - self.prev_ticks_l
        d_r = ticks_r - self.prev_ticks_r
        self.prev_ticks_l = ticks_l
        self.prev_ticks_r = ticks_r
        self.total_ticks_l += d_l
        self.total_ticks_r += d_r

        # Convert relative wheel-encoder travel into world axle position (removes chassis-pitch coupling)
        enc_pos = 0.5 * (self.total_ticks_l + self.total_ticks_r) * METERS_PER_TICK
        pos = enc_pos + R_WHEEL * theta
        vel = self.vel_kf.update(pos, TS_CTRL)
        self.a_axle = 0.95 * self.a_axle + 0.05 * ((vel - self.prev_vel) / TS_CTRL)
        self.prev_vel = vel
        yaw_rate_enc_raw = ((d_r - d_l) * METERS_PER_TICK) / (2.0 * HALF_TRACK_M * TS_CTRL)
        self.yaw_rate_enc = 0.95 * self.yaw_rate_enc + 0.05 * yaw_rate_enc_raw

        # Disarm on pitch cutoff OR sustained sideways/upside-down fall (50 ms debounce on acc_z)
        if acc_z < 0.35 * GRAVITY:
            self.low_z_ticks += 1
        else:
            self.low_z_ticks = 0

        if abs(theta) > TILT_CUTOFF_RAD or self.low_z_ticks >= 20:
            self.is_balancing = False
            self.total_ticks_l = 0
            self.total_ticks_r = 0
            self.v_ref = self.p_ref = self.pos_int = self.yaw_int = self.yaw_hold_int = 0.0
            self.yaw_kf.reset(0.0, self.yaw_kf.bias, keep_p11=True)
            self.yaw_angle = self.yaw_ref = self.yaw_rate_enc = 0.0
            self.yaw_enc_locked = False
            self.yaw_enc_ref_ticks_diff = 0
            self.yaw_enc_lock_angle = 0.0
            self.yaw_unlock_ticks = 0
            self.prev_cmd_yaw = 0.0
            self.was_driving = False
            self.settle_ticks = 0
            self.settle_peak_v = 0.0
            self.a_axle = 0.0
            self.prev_vel = 0.0
            self.vel_kf.reset(init_pos=R_WHEEL * theta)
            self.u_l = self.u_r = self.last_u_bal = self.last_u_yaw = 0.0
            return 0.0, 0.0

        if not self.is_balancing and abs(theta) < REENGAGE_TILT_RAD and acc_z > 0.80 * GRAVITY:
            self.is_balancing = True
            self.v_ref = 0.0
            self.p_ref = pos
            self.pos_int = 0.0
            self.yaw_int = 0.0
            self.yaw_hold_int = 0.0
            self.yaw_kf.reset(0.0, self.yaw_kf.bias, keep_p11=True)
            self.yaw_angle = 0.0
            self.yaw_ref = 0.0
            self.yaw_rate_enc = 0.0
            self.yaw_enc_locked = False
            self.yaw_enc_ref_ticks_diff = 0
            self.yaw_enc_lock_angle = 0.0
            self.yaw_unlock_ticks = 0
            self.was_driving = False
            self.settle_ticks = 0
            self.settle_peak_v = 0.0
            self.a_axle = 0.0
            self.prev_vel = vel

        if self.is_balancing:
            max_dv = MAX_ACCEL_MPS2 * TS_CTRL
            self.v_ref += clamp(cmd_vel - self.v_ref, -max_dv, max_dv)

            if abs(self.v_ref) > 0.005:
                # Pure velocity-tracking while driving (zero position-lag fight, zero pos_int windup)
                self.was_driving = True
                self.settle_ticks = 0
                self.settle_peak_v = abs(vel)
                self.p_ref = pos
            elif self.was_driving:
                # Track pos while decelerating to halt; anchor immediately if settled or shoved mid-stop
                self.settle_ticks += 1
                abs_v = abs(vel)
                if (
                    abs_v < STOP_SETTLE_VEL_MPS
                    or abs_v > self.settle_peak_v + STOP_SHOVE_DV_MPS
                    or self.settle_ticks >= STOP_SETTLE_MAX_TICKS
                ):
                    self.was_driving = False
                else:
                    self.p_ref = pos
                    if abs_v < self.settle_peak_v:
                        self.settle_peak_v = abs_v

            holding_spot = not self.was_driving
            pos_weight = tilt_pos_weight(abs(theta))
            pos_err = clamp(pos - self.p_ref, -MAX_POS_LAG_M, MAX_POS_LAG_M)
            vel_err_raw = vel - self.v_ref
            # Clamp excess velocity-braking feedback while keeping full back-EMF compensation
            vel_err_fb = clamp(vel_err_raw, -MAX_VEL_FB_MPS, MAX_VEL_FB_MPS)
            err = np.array(
                [pos_weight * pos_err, vel_err_fb, theta, theta_dot, pos_weight * self.pos_int],
                dtype=np.float64,
            )
            u_emf = (KT_MOTOR / R_WHEEL) * (self.v_ref + (vel_err_raw - vel_err_fb))
            u_bal = u_emf - float(np.dot(self.k_lqi, err))

            # Integrate CoM/slope trim at rest; bleed stale heading-dependent slope trim while driving or turning
            bal_sat = abs(u_bal) >= V_BATT
            turning_in_place = abs(cmd_yaw) >= 1e-4
            if (
                holding_spot
                and not turning_in_place
                and abs(vel) < POS_INT_VEL_GATE_MPS
                and (not bal_sat or (u_bal * pos_err < 0.0))
            ):
                self.pos_int = clamp(self.pos_int + pos_weight * pos_err * TS_CTRL, -MAX_POS_INT_MS, MAX_POS_INT_MS)
            elif abs(self.v_ref) > 0.01 or turning_in_place:
                self.pos_int *= POS_INT_DRIVE_DECAY

            # 400 Hz YawKalman standstill encoder-heading anchor (zero heading drift + live Z-gyro bias learning)
            hard_disturbance = (
                abs(vel) > YAW_ENC_UNLOCK_VEL
                or abs(theta) > ATT_KF_LEAK_TILT_MAX
                or abs(self.a_axle) > YAW_ENC_UNLOCK_ACC
                or acc_z <= 0.80 * GRAVITY
            )
            if not holding_spot or turning_in_place or hard_disturbance:
                self.yaw_enc_locked = False
                self.yaw_unlock_ticks = 0
            else:
                calm_for_enc = abs(vel) < YAW_ENC_VEL_MAX and abs(self.a_axle) < YAW_ENC_ACC_MAX
                if not self.yaw_enc_locked:
                    if calm_for_enc:
                        self.yaw_unlock_ticks += 1
                        if abs(self.yaw_rate_enc) < YAW_ENC_LOCK_RATE or self.yaw_unlock_ticks >= YAW_ENC_LOCK_FALLBACK_TICKS:
                            self.yaw_enc_ref_ticks_diff = self.total_ticks_r - self.total_ticks_l
                            self.yaw_enc_lock_angle = self.yaw_kf.angle
                            self.yaw_enc_locked = True
                            self.yaw_unlock_ticks = 0
                elif calm_for_enc:
                    d_ticks_yaw = (self.total_ticks_r - self.total_ticks_l) - self.yaw_enc_ref_ticks_diff
                    enc_yaw_meas = wrap_pi(self.yaw_enc_lock_angle + d_ticks_yaw * YAW_RAD_PER_TICK_DIFF)
                    r_yaw = YAW_KF_R_BASE + YAW_KF_R_DYN * (vel * vel + 0.05 * self.a_axle * self.a_axle)
                    self.yaw_angle = self.yaw_kf.update(enc_yaw_meas, TS_CTRL, r_yaw)
                    self.yaw_gyro_bias = self.yaw_kf.bias
                    yaw_rate = gyr_y - self.yaw_kf.bias

            yaw_limit = min(MAX_YAW_VOLTS, max(0.0, V_BATT - abs(u_bal)))
            if abs(cmd_yaw) >= 1e-4:
                # Active turn command: Yaw Rate PI + back-EMF feedforward; yaw_ref tracks heading
                self.yaw_ref = self.yaw_angle
                self.yaw_hold_int = 0.0
                yaw_err = cmd_yaw - yaw_rate
                u_yaw_ff = (KT_MOTOR * HALF_TRACK_M / R_WHEEL) * cmd_yaw
                u_yaw_raw = u_yaw_ff + KP_YAW_RATE * yaw_err + KI_YAW_RATE * self.yaw_int
                u_yaw = clamp(u_yaw_raw, -yaw_limit, yaw_limit)

                yaw_sat = abs(u_yaw_raw) > yaw_limit
                if not yaw_sat or (u_yaw_raw * yaw_err < 0.0):
                    self.yaw_int = clamp(self.yaw_int + yaw_err * TS_CTRL, -MAX_YAW_INT_RAD, MAX_YAW_INT_RAD)
            else:
                # Yaw command == 0: lock exact heading where turning stopped (or startup heading)
                if abs(self.prev_cmd_yaw) >= 1e-4:
                    self.yaw_int = 0.0
                    self.yaw_hold_int = 0.0
                    self.yaw_ref = self.yaw_angle
                yaw_ang_err = wrap_pi(self.yaw_ref - self.yaw_angle)
                u_yaw_raw = KP_YAW_HOLD * yaw_ang_err + KI_YAW_HOLD * self.yaw_hold_int - KD_YAW_HOLD * yaw_rate
                u_yaw = clamp(u_yaw_raw, -yaw_limit, yaw_limit)

                yaw_sat = abs(u_yaw_raw) > yaw_limit
                if not yaw_sat or (u_yaw_raw * yaw_ang_err < 0.0):
                    self.yaw_hold_int = clamp(
                        self.yaw_hold_int + yaw_ang_err * TS_CTRL,
                        -MAX_YAW_HOLD_INT,
                        MAX_YAW_HOLD_INT,
                    )
            self.prev_cmd_yaw = cmd_yaw

            self.last_u_bal = u_bal
            self.last_u_yaw = u_yaw
            self.u_l = u_bal - u_yaw
            self.u_r = u_bal + u_yaw

        return self.u_l, self.u_r


def set_payload(model: mujoco.MjModel, mass_kg: float, offset_x: float) -> None:
    """Attach or clear a payload block on the top deck (recomputes composite inertia)."""
    bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "payload")
    gid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "payload_geom")
    model.body_pos[bid][0] = offset_x
    if mass_kg > 1e-4:
        model.body_mass[bid] = mass_kg
        # Box 44 x 44 x 22 mm inertia about its CoM
        hx, hy, hz = 0.022, 0.022, 0.011
        model.body_inertia[bid] = [
            mass_kg * (hy * hy + hz * hz) / 3.0,
            mass_kg * (hx * hx + hz * hz) / 3.0,
            mass_kg * (hx * hx + hy * hy) / 3.0,
        ]
        model.geom_rgba[gid][3] = 0.95
    else:
        model.body_mass[bid] = 1e-6
        model.body_inertia[bid] = [1e-9, 1e-9, 1e-9]
        model.geom_rgba[gid][3] = 0.0


def set_initial_tilt(data: mujoco.MjData, pitch_rad: float) -> None:
    data.qpos[2] = R_WHEEL
    data.qpos[3] = math.cos(0.5 * pitch_rad)
    data.qpos[4] = 0.0
    data.qpos[5] = math.sin(0.5 * pitch_rad)
    data.qpos[6] = 0.0


def build_sim(args: argparse.Namespace) -> Tuple[mujoco.MjModel, mujoco.MjData, FirmwareController, GearboxChannel, GearboxChannel]:
    xml_path = Path(__file__).resolve().parent / "self_balancing_robot.xml"
    model = mujoco.MjModel.from_xml_path(str(xml_path))
    m_cad, l_cad, i_cad = extract_mujoco_body_params(model)
    print(f"MuJoCo CAD chassis (excl. wheels): M_BODY={m_cad:.3f} kg, L_COM={l_cad:.4f} m, I_BODY={i_cad:.5f} kg*m^2")

    q_diag, r_weight = PRESETS[args.preset]
    if args.match_model:
        k_lqi = compute_lqi_dare(m_cad, M_WHEEL_FW, R_WHEEL, l_cad, i_cad, q_diag, r_weight)
        model_label = "MuJoCo CAD params"
    else:
        k_lqi = compute_lqi_dare(M_BODY_FW, M_WHEEL_FW, R_WHEEL, L_COM_FW, I_BODY_FW, q_diag, r_weight)
        model_label = "firmware defaults"
    print(
        f"Preset='{args.preset}' ({model_label}) | Q={list(q_diag)}, R={r_weight} | "
        f"K_lqi=[{', '.join(f'{v:.3f}' for v in k_lqi)}]"
    )

    set_payload(model, args.payload_mass, args.payload_offset_x)
    data = mujoco.MjData(model)
    mujoco.mj_resetData(model, data)
    set_initial_tilt(data, math.radians(args.init_tilt_deg))
    mujoco.mj_forward(model, data)

    ctrl = FirmwareController(k_lqi, add_noise=not args.no_noise)
    ctrl.reset(init_pitch=math.radians(args.init_tilt_deg))

    mcfg = MotorModelConfig(
        stiction_nm=args.stiction,
        backlash_rad=math.radians(args.backlash_deg),
        right_gain_scale=1.0 - args.motor_mismatch,
        hard_deadband=args.hard_deadband,
    )
    mot_l = GearboxChannel(1.0, mcfg)
    mot_r = GearboxChannel(mcfg.right_gain_scale, mcfg)
    return model, data, ctrl, mot_l, mot_r


def sensor_slice(model: mujoco.MjModel, data: mujoco.MjData, name: str) -> np.ndarray:
    sid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SENSOR, name)
    adr = model.sensor_adr[sid]
    dim = model.sensor_dim[sid]
    return data.sensordata[adr : adr + dim]


def run_headless(args: argparse.Namespace) -> None:
    model, data, ctrl, mot_l, mot_r = build_sim(args)
    chassis_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "chassis")

    n_steps = int(round(args.duration * FS_IMU))
    shove_step = int(round(args.shove_time * FS_IMU))
    shove_dur = int(round(0.05 * FS_IMU))  # 50 ms push

    ts = np.zeros(n_steps)
    xs = np.zeros(n_steps)
    pitches = np.zeros(n_steps)
    yaws = np.zeros(n_steps)
    u_bals = np.zeros(n_steps)
    pos_ints = np.zeros(n_steps)

    fell = False
    v_batt_rail = V_BATT
    v_batt_meas = V_BATT
    for i in range(n_steps):
        data.xfrc_applied[chassis_id, :] = 0.0
        if args.shove != 0.0 and shove_step <= i < shove_step + shove_dur:
            # Apply body-frame horizontal shove impulse near upper chassis (+X force + pitch torque)
            force_n = args.shove / 0.05
            rot = data.xmat[chassis_id].reshape(3, 3)
            data.xfrc_applied[chassis_id, 0:3] = rot @ np.array([force_n, 0.0, 0.0])
            data.xfrc_applied[chassis_id, 3:6] = rot @ np.array([0.0, force_n * 0.07, 0.0])

        acc = sensor_slice(model, data, "imu_acc")
        gyr = sensor_slice(model, data, "imu_gyr")
        enc_l = float(sensor_slice(model, data, "enc_l_pos")[0])
        enc_r = float(sensor_slice(model, data, "enc_r_pos")[0])
        w_l = float(sensor_slice(model, data, "enc_l_vel")[0])
        w_r = float(sensor_slice(model, data, "enc_r_vel")[0])

        u_l, u_r = ctrl.step_800hz(acc, gyr, enc_l, enc_r, args.cmd_vel, args.cmd_yaw)
        if ctrl.is_balancing:
            data.ctrl[0] = mot_l.compute_torque(u_l, enc_l, w_l, DT_IMU, v_batt_rail, v_batt_meas)
            data.ctrl[1] = mot_r.compute_torque(u_r, enc_r, w_r, DT_IMU, v_batt_rail, v_batt_meas)
            i_tot = mot_l.last_current_a + mot_r.last_current_a
        else:
            # TB6612FNG STBY=LOW puts H-bridges in High-Z (free coasting, zero motor torque)
            data.ctrl[0] = 0.0
            data.ctrl[1] = 0.0
            i_tot = 0.0
        v_batt_rail = clamp(V_BATT - i_tot * R_BATT_INT, 9.0, V_BATT)
        if i % 40 == 0:  # 20 Hz INA226 voltage LPF matching main/sketch.cpp
            v_batt_meas = 0.8 * v_batt_meas + 0.2 * v_batt_rail
        mujoco.mj_step(model, data)

        pitch, yaw = quat_to_pitch_yaw(data.qpos[3:7])
        ts[i] = data.time
        xs[i] = float(data.qpos[0])
        pitches[i] = math.degrees(pitch)
        yaws[i] = math.degrees(yaw)
        u_bals[i] = ctrl.last_u_bal
        pos_ints[i] = ctrl.pos_int

        if abs(pitch) > TILT_CUTOFF_RAD:
            fell = True
            ts, xs, pitches, yaws, u_bals, pos_ints = (
                ts[: i + 1],
                xs[: i + 1],
                pitches[: i + 1],
                yaws[: i + 1],
                u_bals[: i + 1],
                pos_ints[: i + 1],
            )
            break

    # Steady-state window = final 50% of run
    mid = len(xs) // 2
    x_ss_mm = (xs[mid:] - np.mean(xs[mid:])) * 1000.0
    p2p_mm = float(np.ptp(x_ss_mm)) if len(x_ss_mm) else 0.0
    rms_mm = float(np.sqrt(np.mean(x_ss_mm**2))) if len(x_ss_mm) else 0.0
    pitch_rms = float(np.sqrt(np.mean((pitches[mid:] - np.mean(pitches[mid:])) ** 2))) if len(pitches[mid:]) else 0.0

    print(
        f"Result: {'FELL' if fell else 'BALANCED'} ({ts[-1]:.2f}s) | "
        f"Steady pos jitter: p2p={p2p_mm:.2f} mm, rms={rms_mm:.2f} mm | "
        f"Peak |x|={np.max(np.abs(xs))*1000:.1f} mm | "
        f"Pitch steady={np.mean(pitches[mid:]):+.2f} deg (rms={pitch_rms:.2f} deg), max={np.max(np.abs(pitches)):.2f} deg | "
        f"Yaw end={yaws[-1]:+.2f} deg | z_end={pos_ints[-1]:+.3f}"
    )

    if args.plot:
        import matplotlib.pyplot as plt

        fig, axes = plt.subplots(4, 1, figsize=(10, 8), sharex=True)
        axes[0].plot(ts, xs * 1000.0, label="x position (mm)")
        axes[0].set_ylabel("Pos (mm)")
        axes[0].grid(True, alpha=0.3)
        axes[0].legend(loc="upper right")

        axes[1].plot(ts, pitches, color="tab:orange", label="pitch (deg)")
        axes[1].set_ylabel("Pitch (deg)")
        axes[1].grid(True, alpha=0.3)
        axes[1].legend(loc="upper right")

        axes[2].plot(ts, yaws, color="tab:green", label="yaw (deg)")
        axes[2].set_ylabel("Yaw (deg)")
        axes[2].grid(True, alpha=0.3)
        axes[2].legend(loc="upper right")

        axes[3].plot(ts, u_bals, color="tab:red", label="u_bal (V)")
        axes[3].plot(ts, pos_ints, color="tab:purple", linestyle="--", label="LQI z (m*s)")
        axes[3].set_ylabel("V / m*s")
        axes[3].set_xlabel("Time (s)")
        axes[3].grid(True, alpha=0.3)
        axes[3].legend(loc="upper right")

        fig.suptitle(f"Self-Balancing Robot MuJoCo Sim (preset={args.preset}, p2p={p2p_mm:.1f} mm)")
        fig.tight_layout()
        fig.savefig(args.plot, dpi=140)
        print(f"Saved telemetry plot to {args.plot}")


def run_interactive(args: argparse.Namespace) -> None:
    import glfw
    import mujoco.viewer

    model, data, ctrl, mot_l, mot_r = build_sim(args)
    chassis_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "chassis")

    state = {
        "cmd_vel": args.cmd_vel,
        "cmd_yaw": args.cmd_yaw,
        "shove_steps": 0,
        "shove_active": False,
        "payload_on": args.payload_mass > 1e-4,
        "reset_req": False,
    }

    # MuJoCo binds A-Z, 0-5, and F1-F7 to vis/rendering toggles; use arrows, numpad, 7-9, F8-F10, Space/Home
    def key_callback(keycode: int) -> None:
        if keycode in (glfw.KEY_UP, glfw.KEY_KP_8):
            state["cmd_vel"] = clamp(state["cmd_vel"] + 0.05, -MAX_SPEED_MPS, MAX_SPEED_MPS)
            print(f"cmd: vel={state['cmd_vel']:+.2f} m/s, yaw={state['cmd_yaw']:+.2f} rad/s")
        elif keycode in (glfw.KEY_DOWN, glfw.KEY_KP_2):
            state["cmd_vel"] = clamp(state["cmd_vel"] - 0.05, -MAX_SPEED_MPS, MAX_SPEED_MPS)
            print(f"cmd: vel={state['cmd_vel']:+.2f} m/s, yaw={state['cmd_yaw']:+.2f} rad/s")
        elif keycode in (glfw.KEY_LEFT, glfw.KEY_KP_4):
            state["cmd_yaw"] = clamp(state["cmd_yaw"] + 0.5, -MAX_YAW_RADS, MAX_YAW_RADS)
            print(f"cmd: vel={state['cmd_vel']:+.2f} m/s, yaw={state['cmd_yaw']:+.2f} rad/s")
        elif keycode in (glfw.KEY_RIGHT, glfw.KEY_KP_6):
            state["cmd_yaw"] = clamp(state["cmd_yaw"] - 0.5, -MAX_YAW_RADS, MAX_YAW_RADS)
            print(f"cmd: vel={state['cmd_vel']:+.2f} m/s, yaw={state['cmd_yaw']:+.2f} rad/s")
        elif keycode in (glfw.KEY_SPACE, glfw.KEY_ENTER, glfw.KEY_KP_5):
            state["cmd_vel"] = 0.0
            state["cmd_yaw"] = 0.0
            print("cmd: STOP (vel=0.00 m/s, yaw=0.00 rad/s)")
        elif keycode in (glfw.KEY_7, glfw.KEY_F8):
            state["shove_steps"] = int(0.05 * FS_IMU)
            print("Applied forward shove!")
        elif keycode in (glfw.KEY_8, glfw.KEY_F9):
            state["payload_on"] = not state["payload_on"]
            mass = 0.15 if state["payload_on"] else 0.0
            set_payload(model, mass, 0.02)
            print(f"Off-center top payload (150 g, +20 mm fwd): {'ON' if state['payload_on'] else 'OFF'}")
        elif keycode in (glfw.KEY_9, glfw.KEY_HOME, glfw.KEY_F10):
            state["reset_req"] = True
            print("Resetting robot...")

    print(
        "Interactive controls (MuJoCo conflict-free):\n"
        "  [Up/Down] or [Numpad 8/2]     Speed +/- 0.05 m/s (max +/- 0.25 m/s)\n"
        "  [Left/Right] or [Numpad 4/6]  Yaw +/- 0.5 rad/s (max +/- 1.5 rad/s)\n"
        "  [Space/Enter/Numpad 5]        Stop (vel=0, yaw=0)\n"
        "  [7] or [F8]                   Forward shove\n"
        "  [8] or [F9]                   Toggle 150 g off-center payload (+20 mm fwd)\n"
        "  [9] or [Home] or [F10]        Reset robot upright"
    )

    with mujoco.viewer.launch_passive(model, data, key_callback=key_callback) as viewer:
        viewer.cam.distance = 0.55
        viewer.cam.azimuth = 135.0
        viewer.cam.elevation = -18.0
        viewer.cam.lookat[:] = [0.0, 0.0, 0.08]

        last_print = 0.0
        steps_per_sync = 13  # ~60 Hz viewer sync (800 / 13)
        step_count = 0
        v_batt_rail = V_BATT
        v_batt_meas = V_BATT
        while viewer.is_running():
            frame_start = time.perf_counter()

            with viewer.lock():
                if state["reset_req"]:
                    state["reset_req"] = False
                    state["cmd_vel"] = 0.0
                    state["cmd_yaw"] = 0.0
                    state["shove_steps"] = 0
                    state["shove_active"] = False
                    v_batt_rail = V_BATT
                    v_batt_meas = V_BATT
                    mujoco.mj_resetData(model, data)
                    set_initial_tilt(data, math.radians(args.init_tilt_deg))
                    mujoco.mj_forward(model, data)
                    ctrl.reset(init_pitch=math.radians(args.init_tilt_deg))
                    mot_l.reset()
                    mot_r.reset()

                for _ in range(steps_per_sync):
                    if state["shove_steps"] > 0:
                        state["shove_steps"] -= 1
                        state["shove_active"] = True
                        # Apply body-frame forward shove (2.0 N + 0.14 N*m for 50 ms = ~82% of 130 RPM / 65 mm top speed)
                        rot = data.xmat[chassis_id].reshape(3, 3)
                        data.xfrc_applied[chassis_id, 0:3] = rot @ np.array([2.0, 0.0, 0.0])
                        data.xfrc_applied[chassis_id, 3:6] = rot @ np.array([0.0, 0.14, 0.0])
                    elif state["shove_active"]:
                        # Clear only once after scripted shove ends, preserving MuJoCo mouse Ctrl+Right-Drag
                        state["shove_active"] = False
                        data.xfrc_applied[chassis_id, :] = 0.0

                    acc = sensor_slice(model, data, "imu_acc")
                    gyr = sensor_slice(model, data, "imu_gyr")
                    enc_l = float(sensor_slice(model, data, "enc_l_pos")[0])
                    enc_r = float(sensor_slice(model, data, "enc_r_pos")[0])
                    w_l = float(sensor_slice(model, data, "enc_l_vel")[0])
                    w_r = float(sensor_slice(model, data, "enc_r_vel")[0])

                    u_l, u_r = ctrl.step_800hz(acc, gyr, enc_l, enc_r, state["cmd_vel"], state["cmd_yaw"])
                    if ctrl.is_balancing:
                        data.ctrl[0] = mot_l.compute_torque(u_l, enc_l, w_l, DT_IMU, v_batt_rail, v_batt_meas)
                        data.ctrl[1] = mot_r.compute_torque(u_r, enc_r, w_r, DT_IMU, v_batt_rail, v_batt_meas)
                        i_tot = mot_l.last_current_a + mot_r.last_current_a
                    else:
                        # TB6612FNG STBY=LOW puts H-bridges in High-Z (free coasting, zero motor torque)
                        data.ctrl[0] = 0.0
                        data.ctrl[1] = 0.0
                        i_tot = 0.0
                    v_batt_rail = clamp(V_BATT - i_tot * R_BATT_INT, 9.0, V_BATT)
                    step_count += 1
                    if step_count % 40 == 0:
                        v_batt_meas = 0.8 * v_batt_meas + 0.2 * v_batt_rail
                    mujoco.mj_step(model, data)

                # Follow robot smoothly with camera
                viewer.cam.lookat[0] = float(data.qpos[0])
                viewer.cam.lookat[1] = float(data.qpos[1])

            viewer.sync()

            if data.time - last_print >= 0.5:
                last_print = data.time
                pitch, yaw = quat_to_pitch_yaw(data.qpos[3:7])
                print(
                    f"t={data.time:5.1f}s | x={data.qpos[0]*1000:+6.1f}mm | "
                    f"th={math.degrees(pitch):+5.2f}deg | yaw={math.degrees(yaw):+6.1f}deg | "
                    f"z={ctrl.pos_int:+5.2f} | u={ctrl.last_u_bal:+5.2f}V | Vb={v_batt_meas:4.2f}V"
                )

            sleep_s = (steps_per_sync * DT_IMU) - (time.perf_counter() - frame_start)
            if sleep_s > 0:
                time.sleep(sleep_s)


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="MuJoCo simulation of the ESP32-S3 self-balancing robot")
    p.add_argument("--headless", action="store_true", help="Run without GUI and print metrics")
    p.add_argument("--duration", type=float, default=10.0, help="Headless duration in seconds")
    p.add_argument("--preset", choices=list(PRESETS.keys()), default="standstill", help="LQI tuning preset")
    p.add_argument("--match-model", action="store_true", help="Solve LQI using exact MuJoCo CAD CoM/inertia instead of firmware defaults")
    p.add_argument("--init-tilt-deg", type=float, default=3.0, help="Initial pitch angle in degrees")
    p.add_argument("--cmd-vel", type=float, default=0.0, help="Constant forward velocity command (m/s)")
    p.add_argument("--cmd-yaw", type=float, default=0.0, help="Constant yaw rate command (rad/s)")
    p.add_argument("--shove", type=float, default=0.0, help="Forward shove impulse (N*s) applied at --shove-time")
    p.add_argument("--shove-time", type=float, default=3.0, help="Time of shove impulse (s)")
    p.add_argument("--payload-mass", type=float, default=0.0, help="Top payload mass in kg (e.g. 0.15)")
    p.add_argument("--payload-offset-x", type=float, default=0.02, help="Payload forward CoM offset in m")
    p.add_argument("--stiction", type=float, default=0.020, help="Motor Coulomb stiction torque (N*m)")
    p.add_argument("--backlash-deg", type=float, default=1.5, help="Gearbox free-play backlash per wheel (deg)")
    p.add_argument("--motor-mismatch", type=float, default=0.05, help="Right motor strength reduction (e.g. 0.05 = 5%% weaker)")
    p.add_argument("--hard-deadband", action="store_true", help="Use old discontinuous deadband step for A/B comparison")
    p.add_argument("--no-noise", action="store_true", help="Disable simulated BMI160 noise")
    p.add_argument("--plot", type=str, default="", help="Save telemetry PNG chart in headless mode")
    return p.parse_args()


if __name__ == "__main__":
    args = parse_args()
    if args.headless:
        run_headless(args)
    else:
        run_interactive(args)
