"""Complementary (Mahony-type) filter and multiplicative EKF. refs = [(measured_body_unit, inertial_unit)]."""
import numpy as np
from mathematics import quaternion as Q

def skew(v): return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
def unit(v): return v/np.linalg.norm(v)

def triad(refs):
    """Attitude from two vector pairs, used to initialise."""
    (b1, i1), (b2, i2) = refs
    def frame(a, b):
        x = unit(a); y = unit(np.cross(a, b)); return np.column_stack([x, y, np.cross(x, y)])
    return Q.from_matrix(frame(i1, i2) @ frame(b1, b2).T)

class Complementary:
    def __init__(self, q0, kp=0.5, ki=0.03):
        self.q, self.b, self.kp, self.ki = np.array(q0, float), np.zeros(3), kp, ki
    def step(self, gyro, refs, dt, vec_dt):
        e = np.zeros(3)
        for vb, vi in refs:
            e += np.cross(vb, Q.to_matrix(self.q).T @ vi)
        if gyro is not None:
            self.b -= self.ki*e*(vec_dt if refs else 0)
            w = gyro - self.b
        else:
            w = np.zeros(3)
        # correction applied when a new vector sample arrives, scaled by the sample period
        self.q = Q.integrate(Q.integrate(self.q, w, dt), self.kp*e, vec_dt if refs else 0)

class EKF:
    """Error state [dtheta (body), dbias]. F = [[-[w x], -I], [0, 0]], z = unit vector in body,
    h = R(q)^T v_i, H = [[h x], 0]."""
    def __init__(self, q0, gyro_std=0.002, bias_std=2e-5, acc_std=0.01, mag_std=0.015):
        self.q, self.b = np.array(q0, float), np.zeros(3)
        self.P = np.diag([0.05**2]*3 + [0.01**2]*3)
        self.sg, self.sb, self.sv = gyro_std, bias_std, [acc_std, mag_std]
    def step(self, gyro, refs, dt, vec_dt=None, stds=None):
        w = gyro - self.b if gyro is not None else np.zeros(3)
        self.q = Q.integrate(self.q, w, dt)
        F = np.zeros((6, 6)); F[:3, :3] = -skew(w); F[:3, 3:] = -np.eye(3)
        Phi = np.eye(6) + F*dt
        sg = self.sg if gyro is not None else 0.2          # no gyro: rate unknown
        Qd = np.diag([sg**2*dt]*3 + [self.sb**2*dt]*3)
        self.P = Phi @ self.P @ Phi.T + Qd
        for k, (vb, vi) in enumerate(refs):
            h = Q.to_matrix(self.q).T @ vi
            H = np.hstack([skew(h), np.zeros((3, 3))])
            R = np.eye(3)*(stds[k] if stds else self.sv[k])**2
            K = np.linalg.solve(H @ self.P @ H.T + R, H @ self.P).T
            dx = K @ (vb - h)
            self.q = Q.normalize(Q.multiply(self.q, np.r_[1.0, dx[:3]/2]))
            self.b += dx[3:]
            A = np.eye(6) - K @ H
            self.P = A @ self.P @ A.T + K @ R @ K.T        # Joseph form
            self.P = (self.P + self.P.T)/2
