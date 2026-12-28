"""Quaternion PD (optional integral) with a slew-rate limit:
   w_des = -(wn/zeta) q_e,vec  (clipped),   tau_body = 2 zeta wn J (w_des - w)
   motor torque = -tau_body - w x (J w + h)"""
import numpy as np
from mathematics import quaternion as Q

class AttitudeController:
    def __init__(self, J, wn, zeta, max_slew, ki=0.0, dt=0.02):
        self.ki, self.dt, self.integral = ki, dt, np.zeros(3)
        self.J, self.wn, self.zeta, self.max_slew, self.enabled = J, wn, zeta, max_slew, True

    def motor_torque(self, q_target, q, w, h):
        if not self.enabled: return np.zeros(3)
        qv = Q.error(q_target, q)[1:]
        w_des = -(self.wn/self.zeta)*qv
        n = np.linalg.norm(w_des)
        if n > self.max_slew: w_des *= self.max_slew/n
        # anti-windup: integrate only near the target, and clamp
        if self.ki and np.linalg.norm(qv) < 0.05:
            self.integral = np.clip(self.integral + qv*self.dt, -0.5, 0.5)
        tau = 2*self.zeta*self.wn*self.J @ (w_des - w) - self.ki*self.J @ self.integral
        return -tau - np.cross(w, self.J @ w + h)
