# Test and validation report
Run `python -m pytest`. Last run here: 21 passed (Linux, Python 3.12). Not yet run on Windows.

Covered: quaternion operations against SciPy, inertia tensor, momentum and energy conservation, a
single-axis analytic case, wheel limits, stabilisation with both filters, large-angle convergence, bias
estimation, fault reporting, CSV export, repeatability, and dashboard start/pause/reset.

Bug found during development: the wheel model was not receiving the integrated momentum, so speeds read
near zero and saturation never triggered. Fixed, with a regression test.

Each result below is one run with one random seed; it is not a statistical comparison.

# Results (software simulation, 90 s per run, seed 0, settling band 1 deg)

## Scenarios
| case | final_error_deg | rms_error_deg | settling_time_s | max_wheel_rpm | estimation_rms_deg |
|---|---|---|---|---|---|
| 1_nominal | 0.66 | 4.20 | 14.44 | 831.62 | 0.60 |
| 2_large_error | 0.69 | 57.06 | 35.94 | 1521.38 | 0.51 |
| 3_gyro_bias | 0.67 | 4.24 | 25.34 | 886.88 | 0.72 |
| 4_sensor_noise | 1.97 | 4.44 | not settled | 871.31 | 1.42 |
| 5_disturbance | 2.35 | 4.52 | not settled | 904.27 | 0.60 |
| 6_wheel_saturation | 49.91 | 55.19 | not settled | 6000.01 | 0.79 |
| 7_sensor_failure | 1.72 | 4.34 | not settled | 831.62 | 1.25 |
| 8_controller_off | 146.41 | 129.92 | not settled | 0.52 | 0.64 |

## Comparisons
| case | final_error_deg | rms_error_deg | settling_time_s | max_wheel_rpm | estimation_rms_deg |
|---|---|---|---|---|---|
| EKF | 0.66 | 4.20 | 14.44 | 831.62 | 0.60 |
| Complementary | 0.49 | 4.16 | 43.46 | 884.05 | 0.77 |
| EKF noisy | 1.97 | 4.44 | not settled | 871.31 | 1.42 |
| Complementary noisy | 1.89 | 4.25 | not settled | 880.27 | 1.39 |
| Disturbed PD | 2.35 | 4.52 | not settled | 904.27 | 0.60 |
| Disturbed PID (ki=0.012) | 1.74 | 4.62 | not settled | 907.13 | 0.60 |
| Controller off | 20.00 | 20.00 | not settled | 0.00 | 0.74 |
