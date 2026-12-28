# Mathematical model
**Quaternions:** scalar-first, Hamilton, body to inertial. `q_dot = 0.5 q * (0, w)`, w in body axes.

**Dynamics.** J = total inertia, J' = J - diag(Jw). Wheel axial momentum h = Jw (w_i + Omega_i).
Total momentum in body axes is H = J' w + h. Euler: H_dot + w x H = tau_ext, and h_dot = tau_m, so

    J' w_dot = tau_ext - tau_m - w x (J' w + h)

Positive motor torque spins the wheel up and pushes the body the opposite way. With tau_ext = 0, R(q) H is
constant for any motor torque. With tau_m = 0 as well, 0.5 w' J' w is constant. Both are tested.
Integration: RK4, 20 ms, torque held over the step, quaternion renormalised.

**Inertia:** uniform 0.10 x 0.10 x 0.34 m box (3.8 kg) plus two 0.1 kg point masses, about the combined
centre of mass, giving small off-diagonal terms. Point masses and wheel values are assumptions.

**Metrics.** Settling time: first time after which attitude error stays below 1 deg. Overshoot is reported
as the largest error after first entering that band. Steady-state error: mean of the last 10 s.
