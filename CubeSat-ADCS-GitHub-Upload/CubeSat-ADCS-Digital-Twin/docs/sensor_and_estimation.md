# Sensors and estimation
- Gyro (50 Hz): truth + bias + random walk + white noise, saturation at 4 rad/s.
- Magnetometer (10 Hz): a **constant** inertial field rotated into body axes. No orbit, no IGRF.
- Accelerometer (10 Hz): in free flight specific force is about zero and says nothing about attitude.
  `lab_reference_mode` (on by default) substitutes a fixed gravity vector, like a bench test. A real
  CubeSat would typically use a sun sensor for the second vector. With the mode off, one constant vector
  cannot fix all three axes, so expect drift about the field direction.
- A failed sensor returns no data.

**Complementary (Mahony type):** error e = sum(v_meas x v_pred); attitude corrected by kp e, bias by -ki e.

**Multiplicative EKF:** error state (dtheta, dbias); F = [[-[w x], -I], [0, 0]]; Phi = I + F dt.
For each unit vector, h = R(q)' v_i and H = [[h x], 0]. Joseph-form covariance update. Noise values are
tuned assumptions. It is initialised with TRIAD from the first pair of vectors.
