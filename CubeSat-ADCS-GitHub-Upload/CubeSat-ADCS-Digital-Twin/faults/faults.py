"""Injection changes the simulated hardware. Detection sees only what a flight computer would see."""
import numpy as np

FAULTS = ["gyro_bias", "gyro_off", "accel_noise", "mag_disturbance", "mag_off", "wheel_x_fail",
          "wheel_saturation", "external_torque", "estimator_divergence", "sensor_comm_loss"]

def apply(sim, active):
    g, a, m = sim.gyro, sim.accel, sim.mag
    g.extra = np.array([0.03, -0.02, 0.025]) if "gyro_bias" in active else np.zeros(3)
    g.failed = bool({"gyro_off", "sensor_comm_loss"} & active)
    a.failed = "sensor_comm_loss" in active
    a.noise_scale = 20.0 if "accel_noise" in active else sim.noise_scale
    m.failed = bool({"mag_off", "sensor_comm_loss"} & active)
    m.extra = np.array([8e-6, -6e-6, 4e-6]) if "mag_disturbance" in active else np.zeros(3)
    sim.wheels.failed[0] = "wheel_x_fail" in active

def inject_once(sim, name):
    if name == "wheel_saturation":
        sim.state[7] = 0.995*sim.wheels.wmax*sim.wheels.Jw
    if name == "estimator_divergence":
        sim.est.q = sim.est.q[[1, 0, 3, 2]]*np.array([1, -1, 1, -1])

class Detector:
    def __init__(self): self.res = 0; self.wheel = 0; self.last_speed = None
    def check(self, gyro, acc, mag, residual, bias_est, saturated, cmd, speed, dt, Jw):
        w = []
        for name, v in (("GYRO", gyro), ("ACCEL", acc), ("MAG", mag)):
            if v is None: w.append(f"{name}: NO DATA")
        self.res = self.res + 1 if residual > np.radians(8) else 0
        if self.res > 25: w.append("ESTIMATOR: VECTOR RESIDUAL HIGH")
        if np.max(np.abs(bias_est)) > 0.015: w.append("GYRO: LARGE BIAS ESTIMATE")
        if self.last_speed is not None:
            moved = (speed - self.last_speed)*Jw/dt
            dead = (np.abs(cmd) > 2e-4) & (np.abs(moved) < 0.2*np.abs(cmd))
            self.wheel = self.wheel + 1 if dead[0] or dead[1] or dead[2] else 0
            if self.wheel > 25 and not saturated.any(): w.append("WHEEL: NOT RESPONDING")
        self.last_speed = speed.copy()
        for i in np.flatnonzero(saturated): w.append(f"WHEEL {'XYZ'[i]}: SATURATED")
        return w
