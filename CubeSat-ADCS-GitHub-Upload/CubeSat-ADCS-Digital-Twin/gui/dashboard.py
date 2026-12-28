"""PySide6 dashboard. The simulation lives in a worker thread; the GUI only exchanges signals with it."""
import datetime
from pathlib import Path
import numpy as np, pyqtgraph as pg
from PySide6.QtCore import QObject, QThread, QTimer, Signal, Slot, Qt
from PySide6.QtWidgets import *
from matplotlib.figure import Figure
from matplotlib.backends.backend_qtagg import FigureCanvasQTAgg
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import pandas as pd
from mathematics import quaternion as Q
from simulation.simulation_engine import Simulation
from simulation.runner import SCENARIOS, save, replay, metrics
from faults import faults

ROOT = Path(__file__).resolve().parents[1]
DISTURB = ["constant", "sine", "random"]

class Worker(QObject):
    frame = Signal(dict)
    message = Signal(str)

    @Slot()
    def start_timer(self):
        self.timer = QTimer(self); self.timer.timeout.connect(self.tick)
        self.sim, self.rows, self.events, self.seen = None, [], [], set()
        self.playback, self.speed = None, 1

    @Slot(dict)
    def command(self, c):
        k = c["cmd"]
        if k == "reset":
            self.timer.stop(); self.sim, self.rows, self.events, self.seen, self.playback = None, [], [], set(), None
        elif k == "start":
            if self.sim is None and self.playback is None:
                self.sim = Simulation(**c["kw"])
                if c["once"]: faults.inject_once(self.sim, c["once"])
                self.fault_at = c["fault_at"]
            self.apply(c); self.timer.start(50)
        elif k == "pause": self.timer.stop()
        elif k == "update": self.apply(c)
        elif k == "once" and self.sim is not None and self.sim.est is not None: faults.inject_once(self.sim, c["name"])
        elif k == "export": self.export()
        elif k == "replay":
            self.timer.stop(); self.sim = None; self.playback = iter(replay(c["path"])); self.timer.start(50)

    def apply(self, c):
        self.speed = c["speed"]
        if self.sim is None: return
        s = self.sim
        s.active, s.disturb = set(c["active"]), set(c["disturb"])
        s.controller.enabled, s.controller.wn, s.controller.zeta = c["enabled"], c["wn"], c["zeta"]
        s.target = Q.from_euler(*np.radians(c["target"]))

    def tick(self):
        row = None
        for _ in range(max(1, int(round(self.speed*0.05/0.02)))):
            if self.playback is not None:
                row = next(self.playback, None)
                if row is None: self.timer.stop(); return
                self.rows_replayed = True
            elif self.sim is not None:
                if self.fault_at and self.sim.t >= self.fault_at[0]: self.sim.active.add(self.fault_at[1])
                row = self.sim.step(); self.rows.append(row)
                for m in self.sim.warnings:
                    if m not in self.seen: self.seen.add(m); self.events.append({"t": row["t"], "warning": m})
            if row is not None: self.frame.emit(row) if _ % 10 == 0 else None
        if row is not None: self.frame.emit(row)

    def export(self):
        if not self.rows: self.message.emit("Nothing to export yet."); return
        folder = ROOT/"data"/"recordings"/datetime.datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        try:
            save(folder, self.sim, pd.DataFrame(self.rows), self.events); self.message.emit(f"Saved {folder.name}")
        except OSError as e: self.message.emit(f"Export failed: {e}")

class SatelliteView(FigureCanvasQTAgg):
    def __init__(self):
        fig = Figure(facecolor="#15181c"); super().__init__(fig)
        self.ax = fig.add_axes([0, 0, 1, 1], projection="3d", facecolor="#15181c")
        x, y, z = 0.5, 0.5, 1.7                       # 1 x 1 x 3.4, the 3U proportion
        v = np.array([[i, j, k] for i in (-x, x) for j in (-y, y) for k in (-z, z)])
        self.faces = [v[[0,1,3,2]], v[[4,5,7,6]], v[[0,1,5,4]], v[[2,3,7,6]], v[[0,2,6,4]], v[[1,3,7,5]]]
        self.draw_attitude([1, 0, 0, 0], [1, 0, 0, 0])

    def draw_attitude(self, q, target):
        a = self.ax; a.cla(); a.set_axis_off()
        a.set_xlim(-2, 2); a.set_ylim(-2, 2); a.set_zlim(-2, 2); a.set_box_aspect((1, 1, 1), zoom=1.25)
        R, T = Q.to_matrix(q), Q.to_matrix(target)
        a.add_collection3d(Poly3DCollection([f @ R.T for f in self.faces],
                           facecolors=["#54606e", "#54606e", "#2b4c77", "#2b4c77", "#7d8794", "#a3acb8"], edgecolors="#d5d9de"))
        for i, (c, n) in enumerate(zip(["#ff5c5c", "#52d273", "#4aa8ff"], "XYZ")):
            L = 2.3 if n == "Z" else 1.5
            b = R[:, i]*L; t = T[:, i]*L; r = np.eye(3)[:, i]*1.9
            a.plot(*zip((0, 0, 0), b), color=c, lw=2.5); a.text(*b*1.08, f"{n}b", color=c)
            a.plot(*zip((0, 0, 0), t), color=c, lw=1, ls="--")
            a.plot(*zip((0, 0, 0), r), color="#666f7a", lw=.8); a.text(*r*1.05, f"{n}ref", color="#8b939c", fontsize=7)
        self.draw_idle()

class Dashboard(QMainWindow):
    send = Signal(dict)

    def __init__(self):
        super().__init__()
        self.setWindowTitle("CubeSat ADCS Digital Twin - SOFTWARE SIMULATION"); self.resize(1500, 900)
        self.setStyleSheet("QWidget{background:#15181c;color:#d5d9de} QPushButton,QComboBox,QDoubleSpinBox{background:#23272c;"
                           "border:1px solid #3a4149;padding:3px} QGroupBox{border:1px solid #343a41;margin-top:14px}"
                           "QGroupBox::title{subcontrol-origin:margin;left:6px}")
        self.history = []
        self.view = SatelliteView()
        self.telemetry = QLabel("Press Start."); self.telemetry.setStyleSheet("font-family:Consolas,monospace")
        self.warn = QLabel(""); self.warn.setStyleSheet("color:#ffcc44;font-weight:600"); self.warn.setWordWrap(True)
        tabs = QTabWidget(); self.curves = []
        groups = {"Attitude": [("Error (deg)", ["att_error_deg", "est_error_deg"]),
                               ("Roll: true / estimated", ["rpy_true_deg_x", "rpy_est_deg_x"]),
                               ("Pitch: true / estimated", ["rpy_true_deg_y", "rpy_est_deg_y"]),
                               ("Yaw: true / estimated", ["rpy_true_deg_z", "rpy_est_deg_z"])],
                  "Actuators": [("Body rate (rad/s)", ["rate_x", "rate_y", "rate_z"]),
                                ("Wheel speed (rpm)", ["wheel_rpm_x", "wheel_rpm_y", "wheel_rpm_z"]),
                                ("Motor torque (N m)", ["torque_x", "torque_y", "torque_z"]),
                                ("Disturbance (N m)", ["disturbance_x", "disturbance_y", "disturbance_z"])],
                  "Sensors": [("Gyro (rad/s)", ["gyro_x", "gyro_y", "gyro_z"]),
                              ("Accelerometer, lab reference (m/s2)", ["accel_x", "accel_y", "accel_z"]),
                              ("Magnetometer (T)", ["mag_x", "mag_y", "mag_z"]),
                              ("Gyro noise+bias (rad/s)", ["gyro_error"])]}
        for tab, plots in groups.items():
            w = pg.GraphicsLayoutWidget(); w.setBackground("#15181c")
            for i, (title, cols) in enumerate(plots):
                p = w.addPlot(row=i, col=0, title=title); p.addLegend(offset=(-5, 2)); p.showGrid(x=True, y=True, alpha=.2)
                for c, col in zip(cols, ["#ff5c5c", "#52d273", "#4aa8ff"]):
                    self.curves.append((c, p.plot(pen=col, name=c, connect="finite")))
            tabs.addTab(w, tab)

        def spin(v, lo, hi, step=1.0):
            s = QDoubleSpinBox(); s.setRange(lo, hi); s.setSingleStep(step); s.setValue(v); return s
        self.scenario = QComboBox(); self.scenario.addItems(["custom"] + list(SCENARIOS))
        self.filter = QComboBox(); self.filter.addItems(["ekf", "cf"])
        self.initial = [spin(v, -180, 180) for v in (20, 0, 0)]; self.target = [spin(0, -180, 180) for _ in range(3)]
        self.wn = spin(0.3, 0.05, 1.0, 0.05); self.zeta = spin(0.9, 0.2, 2.0, 0.1); self.speed = spin(2, 0.5, 10, 0.5)
        self.enabled = QCheckBox("Controller enabled"); self.enabled.setChecked(True)
        self.dist = {n: QCheckBox(n) for n in DISTURB}
        self.faults = {n: QCheckBox(n) for n in faults.FAULTS if n not in ("wheel_saturation", "estimator_divergence")}
        side = QWidget(); f = QVBoxLayout(side)
        def group(title, widgets):
            g = QGroupBox(title); l = QVBoxLayout(g); [l.addWidget(x) for x in widgets]; f.addWidget(g)
        def row(label, widgets):
            w = QWidget(); l = QHBoxLayout(w); l.setContentsMargins(0, 0, 0, 0); l.addWidget(QLabel(label))
            [l.addWidget(x) for x in widgets]; return w
        def button(text, fn):
            b = QPushButton(text); b.clicked.connect(fn); return b
        group("Simulation", [row("", [button("Start / Resume", self.start), button("Pause", lambda: self.send.emit({"cmd": "pause"}))]),
                             row("", [button("Stop / Reset", self.reset), button("Export", lambda: self.send.emit({"cmd": "export"}))]),
                             button("Replay a recording...", self.open_replay), row("Speed x", [self.speed])])
        group("Setup (applies after Reset)", [row("Scenario", [self.scenario]), row("Filter", [self.filter]), row("Initial RPY", self.initial)])
        group("Control", [row("Target RPY", self.target), row("wn", [self.wn]), row("zeta", [self.zeta]), self.enabled])
        group("Disturbances", self.dist.values())
        group("Faults", list(self.faults.values()) + [button("Force wheel saturation", lambda: self.send.emit({"cmd": "once", "name": "wheel_saturation"})),
                                                      button("Kick estimator", lambda: self.send.emit({"cmd": "once", "name": "estimator_divergence"}))])
        f.addStretch()
        for w in list(self.dist.values()) + list(self.faults.values()) + [self.enabled]: w.toggled.connect(self.update_live)
        for s_ in self.initial + self.target: s_.setMaximumWidth(85)
        for w in self.target + [self.wn, self.zeta, self.speed]: w.valueChanged.connect(self.update_live)
        self.scenario.currentTextChanged.connect(self.load_scenario)
        scroll = QScrollArea(); scroll.setWidget(side); scroll.setWidgetResizable(True); scroll.setFixedWidth(410); scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        mid = QWidget(); m = QVBoxLayout(mid); m.addWidget(self.view, 3); m.addWidget(self.telemetry); m.addWidget(self.warn)
        central = QWidget(); l = QHBoxLayout(central); l.addWidget(scroll); l.addWidget(mid, 4); l.addWidget(tabs, 5)
        self.setCentralWidget(central)

        self.thread = QThread(self); self.worker = Worker(); self.worker.moveToThread(self.thread)
        self.thread.started.connect(self.worker.start_timer); self.send.connect(self.worker.command)
        self.worker.frame.connect(self.on_frame); self.worker.message.connect(self.warn.setText); self.thread.start()
        self.redraw = QTimer(self); self.redraw.timeout.connect(self.refresh); self.redraw.start(150); self.dirty = False

    def settings(self):
        return {"speed": self.speed.value(), "enabled": self.enabled.isChecked(), "wn": self.wn.value(), "zeta": self.zeta.value(),
                "target": [s.value() for s in self.target], "active": [n for n, c in self.faults.items() if c.isChecked()],
                "disturb": [n for n, c in self.dist.items() if c.isChecked()]}

    def load_scenario(self, name):
        sc = SCENARIOS.get(name, {})
        for s, v in zip(self.initial, sc.get("initial_rpy_deg", (20, 0, 0))): s.setValue(v)
        self.enabled.setChecked(sc.get("controller", True))
        for n, c in self.dist.items(): c.setChecked(n in sc.get("disturb", ()))
        for c in self.faults.values(): c.setChecked(False)
        self.reset()

    def start(self):
        sc = SCENARIOS.get(self.scenario.currentText(), {})
        kw = {k: v for k, v in sc.items() if k not in ("disturb", "once", "fault_at")}
        kw.update(initial_rpy_deg=[s.value() for s in self.initial], target_rpy_deg=[s.value() for s in self.target],
                  estimator=self.filter.currentText(), controller=self.enabled.isChecked())
        c = self.settings(); c.update(cmd="start", kw=kw, once=sc.get("once"), fault_at=sc.get("fault_at"))
        self.send.emit(c)

    def reset(self):
        self.send.emit({"cmd": "reset"}); self.history = []; self.dirty = True; self.warn.setText("")

    def update_live(self, *_):
        c = self.settings(); c["cmd"] = "update"; self.send.emit(c)

    def open_replay(self):
        path, _ = QFileDialog.getOpenFileName(self, "Open telemetry.csv", str(ROOT), "CSV (*.csv)")
        if path: self.reset(); self.send.emit({"cmd": "replay", "path": path})

    def on_frame(self, row):
        self.history.append(row); del self.history[:-1500]; self.dirty = True

    def refresh(self):
        if not self.dirty: return
        self.dirty = False
        t = np.array([r["t"] for r in self.history])
        for col, curve in self.curves: curve.setData(t, np.array([r[col] for r in self.history], float))
        if not self.history: self.telemetry.setText("Press Start."); return
        r = self.history[-1]
        g = lambda p, n="xyz": "  ".join(f"{r[f'{p}_{i}']:8.3f}" for i in n)
        self.view.draw_attitude([r[f"q_true_{i}"] for i in range(4)], [r[f"q_target_{i}"] for i in range(4)])
        warnings = r.get("warnings"); warnings = warnings if isinstance(warnings, str) else ""
        self.telemetry.setText(
            f"SIMULATED DATA   t = {r['t']:7.2f} s\n"
            f"RPY true (deg)   {g('rpy_true_deg')}\nRPY est  (deg)   {g('rpy_est_deg')}\n"
            f"q true           {g('q_true', '0123')}\nq est            {g('q_est', '0123')}\n"
            f"rate (rad/s)     {g('rate')}\ngyro bias est    {g('bias_est')}\n"
            f"wheel rpm        {g('wheel_rpm')}\nwheel h (mNms)   " + "  ".join(f"{r[f'wheel_h_{i}']*1000:8.3f}" for i in "xyz") +
            f"\ntorque (mNm)     " + "  ".join(f"{r[f'torque_{i}']*1000:8.3f}" for i in "xyz") +
            f"\nattitude error {r['att_error_deg']:7.2f} deg   estimation error {r['est_error_deg']:5.2f} deg"
            f"\nsaturation: {'YES' if r['saturated'] else 'no'}")
        self.warn.setText(warnings.replace(";", "\n"))

    def closeEvent(self, e):
        self.send.emit({"cmd": "reset"}); self.thread.quit(); self.thread.wait(2000); super().closeEvent(e)
