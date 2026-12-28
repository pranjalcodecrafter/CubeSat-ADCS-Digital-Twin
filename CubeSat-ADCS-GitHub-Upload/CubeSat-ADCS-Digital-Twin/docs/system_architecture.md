# System architecture
```mermaid
flowchart TD
  T[Truth: rigid body + wheels] --> S[Virtual sensors]
  S --> E[EKF or complementary filter]
  E --> C[Quaternion PD/PID]
  C --> W[Wheel limits and faults]
  W --> T
  D[Disturbances] --> T
  F[Fault injection] --> S
  F --> W
  S --> M[Fault detection]
  T --> R[Telemetry: GUI, CSV, plots]
```
The engine (`simulation/`) has no GUI imports. The GUI runs it in a `QThread` and exchanges only signals.
The controller and fault detector use estimates and measurements, never the true state (wheel speed is
taken from an ideal tachometer).

Changes from the requested structure: sensors, filters and controller are each one file; the 3D view and
plots live in `gui/dashboard.py`; `simulation/runner.py` holds scenarios, metrics, recording and replay.
