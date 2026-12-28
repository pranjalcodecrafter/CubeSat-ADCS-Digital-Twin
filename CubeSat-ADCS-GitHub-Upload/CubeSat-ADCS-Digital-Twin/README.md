# CubeSat ADCS Digital Twin (ADCS-DT-001)
Software simulation of attitude determination and control for a 3U CubeSat. **No hardware involved.**

![Dashboard](docs/dashboard.png)

## Run on Windows (PowerShell, Python 3.11+)
    py -m venv .venv
    .\.venv\Scripts\python -m pip install -r requirements.txt
    .\.venv\Scripts\python main.py             # dashboard
    .\.venv\Scripts\python run_scenarios.py    # 8 scenarios, plots and tables in reports/
    .\.venv\Scripts\python -m pytest

## Using the dashboard
Pick a scenario or set initial attitude, press Start. Target, gains, disturbances and faults change live.
Setup changes apply after Reset. Export writes CSV and JSON to `data/recordings/`; Replay loads a CSV.

## Sample result: 20° stabilization (simulated)
Attitude error falls from 20° to under 1° in about 14 s; the X wheel peaks near 830 rpm.

![Nominal stabilization](docs/nominal_results.png)

## Run online
**Google Colab (scenarios and graphs, no dashboard):** upload a zip of this repository, unzip it,
change into the folder and run `!python run_scenarios.py`.

**GitHub Codespaces (dashboard):** create a codespace, open port 6080 (password `vscode`), then run
`DISPLAY=:1 python main.py` in the terminal. This setup has not been tested yet.

## What is inside
Rigid-body dynamics with three reaction wheels, quaternion maths, gyro/accelerometer/magnetometer models,
complementary filter and EKF, quaternion PD/PID, disturbances, fault injection and detection.

## Documentation
[Architecture](docs/system_architecture.md), [maths](docs/mathematical_model.md),
[sensors and estimation](docs/sensor_and_estimation.md), [control](docs/control_system.md),
[tests and results](docs/test_report.md), [limitations](docs/limitations.md)

## Future work
Orbit and magnetic field model, sun sensor, magnetorquer momentum dumping, Monte Carlo analysis.
