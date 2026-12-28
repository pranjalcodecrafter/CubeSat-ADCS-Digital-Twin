# Control
    q_e = q_target^-1 * q   (sign chosen so q_e0 >= 0: shortest rotation)
    w_des = -(wn/zeta) q_e,vec, magnitude limited to 0.1 rad/s
    tau_body = 2 zeta wn J (w_des - w) - ki J integral(q_e,vec)
    tau_motor = -tau_body - w x (J w + h)

wn = 0.3 rad/s, zeta = 0.9, ki = 0 by default. Integral action only when |q_e,vec| < 0.05, and clamped.
Motor torque is limited to 2 mNm; torque that would push a wheel past 6000 rpm is blocked.
With no gyro data the wheels get zero torque and a warning is raised.
There is no momentum dumping (no magnetorquers), so a constant disturbance eventually saturates the wheels.
