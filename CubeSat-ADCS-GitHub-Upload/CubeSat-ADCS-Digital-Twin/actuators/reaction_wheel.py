"""Three ideal orthogonal wheels on the body X, Y, Z axes. h is each wheel's absolute axial momentum."""
import numpy as np

class ReactionWheels:
    def __init__(self, inertia, max_rpm, max_torque):
        self.Jw, self.wmax, self.tmax = inertia, max_rpm*2*np.pi/60, max_torque
        self.h = np.zeros(3); self.failed = np.zeros(3, bool)

    def speed(self, body_rate):                     # relative to the body, rad/s
        return self.h/self.Jw - body_rate

    def limit(self, torque_cmd, body_rate, dt):
        """Motor torque actually applied (positive spins the wheel up)."""
        t = np.clip(torque_cmd, -self.tmax, self.tmax)
        om = self.speed(body_rate)
        # do not drive a wheel further past its speed limit
        nxt = om + t/self.Jw*dt
        t = np.where((np.abs(nxt) > self.wmax) & (np.sign(t) == np.sign(om)),
                     np.sign(om)*np.maximum(self.wmax-np.abs(om), 0)*self.Jw/dt, t)
        return np.where(self.failed, 0.0, t)

    def saturated(self, body_rate): return np.abs(self.speed(body_rate)) >= 0.98*self.wmax
