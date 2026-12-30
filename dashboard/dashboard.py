"""
dashboard.py  –  Systematic Calibration Dashboard
Light-themed professional UI for encoder/motor calibration.

Serial protocol (13 CSV columns, 100 Hz):
  PKT, TIME_MS, MODE, AUTO, ENC1_DEG, ENC2_DEG, AS5600_DEG,
  TARGET_DEG, DESIRED_DEG, PWM, ERR_DEG, OMEGA_DEG_S, SPEED_CMD
  (12-column packets from older firmware also accepted; SPEED_CMD defaults to 0)
"""

import sys, csv, os, time, datetime
from collections import deque
from typing import Optional, List

import numpy as np
import serial
import serial.tools.list_ports
# pyqtgraph imported lazily inside _build_center() — must come after QApplication

from PyQt5.QtCore import Qt, QThread, QTimer, pyqtSignal, QRectF
from PyQt5.QtGui  import QColor, QFont, QPainter, QPen, QPalette
from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
    QLabel, QPushButton, QComboBox, QFrame, QScrollArea,
    QProgressBar, QMessageBox, QDialog,
)

# ── Constants ─────────────────────────────────────────────────────────────────

RANDOM_DURATION_S   = 60
SPEED_TEST_DURATION_S = 60
INCREMENTAL_MAX_DEG = 350.0
INCREMENTAL_STEP    = 10.0
INCREMENTAL_STEPS   = int(INCREMENTAL_MAX_DEG / INCREMENTAL_STEP) + 1

RING_MAXLEN   = 12000
UI_TIMER_MS   = 100
HZ_TIMER_MS   = 1000
HB_TIMER_MS   = 2000

AUTO_NONE      = 0
AUTO_RANDOM    = 1
AUTO_INCREMENT = 2
AUTO_SPEED     = 3

CSV_HEADER = [
    "PKT","TIME_MS","MODE","AUTO",
    "ENC1_DEG","ENC2_DEG","AS5600_DEG",
    "TARGET_DEG","DESIRED_DEG","PWM",
    "ERR_DEG","OMEGA_DEG_S","SPEED_CMD","ENC2_ERR","AS5600_ERR",
]

# ── Color palette (light theme) ───────────────────────────────────────────────

BG       = "#F4F6FB"
CARD     = "#FFFFFF"
BORDER   = "#DDE1EC"
TEXT     = "#1A1D2E"
MUTED    = "#6C7590"
BLUE     = "#1565C0"
BLUE_MID = "#1976D2"
BLUE_L   = "#E3F0FF"
GREEN    = "#2E7D32"
GREEN_L  = "#E6F4EA"
ORANGE   = "#BF360C"
ORANGE_L = "#FFF0E6"
RED      = "#B71C1C"
RED_L    = "#FFEBEE"
DIV      = "#E8EBF4"

# ── Calibration phases ────────────────────────────────────────────────────────

class Phase:
    IDLE        = "idle"
    SPEED       = "speed"
    RANDOM      = "random"
    BETWEEN     = "between"
    INCREMENTAL = "incremental"
    COMPLETE    = "complete"


WORKFLOW_STEPS = [
    "Device Connected",
    "Encoders Initialized",
    "Random Calibration Started",
    "Random Position Moving",
    "Data Logging",
    "Random Calibration Completed",
    "Saving CSV",
    "Return to Home (0°)",
    "Incremental Calibration Started",
    "Incremental Sweep Running",
    "Maximum Angle Reached",
    "Saving CSV",
    "Calibration Completed",
]


# ── Serial worker ─────────────────────────────────────────────────────────────

class SerialWorker(QThread):
    data_received     = pyqtSignal(dict)
    status_msg        = pyqtSignal(str)
    connection_failed = pyqtSignal(str)

    def __init__(self, port: str, baud: int = 115200):
        super().__init__()
        self._port    = port
        self._baud    = baud
        self._running = True
        self._ser     = None

    def run(self):
        try:
            self._ser = serial.Serial(self._port, self._baud, timeout=1.0)
            self.status_msg.emit(f"Connected to {self._port}")
        except PermissionError:
            self.connection_failed.emit(
                f"Cannot open {self._port} — port is in use.\n\n"
                "Close Arduino IDE Serial Monitor and try again."
            )
            return
        except serial.SerialException as e:
            self.connection_failed.emit(f"Serial error:\n{e}")
            return

        while self._running:
            try:
                raw  = self._ser.readline()
                if not raw:
                    continue
                line = raw.decode("utf-8", errors="replace").strip()
                if not line or not line[0].isdigit():
                    continue
                fields = line.split(",")
                if len(fields) in (12, 13):
                    try:
                        self.data_received.emit({
                            "pkt":       int(fields[0]),
                            "time_ms":   int(fields[1]),
                            "mode":      int(fields[2]),
                            "auto":      int(fields[3]),
                            "enc1":      float(fields[4]),
                            "enc2":      float(fields[5]),
                            "as5600":    float(fields[6]),
                            "target":    float(fields[7]),
                            "desired":   float(fields[8]),
                            "pwm":       float(fields[9]),
                            "err":       float(fields[10]),
                            "omega":     float(fields[11]),
                            "speed_cmd": int(fields[12]) if len(fields) >= 13 else 0,
                        })
                    except (ValueError, IndexError):
                        pass
            except serial.SerialException:
                self.status_msg.emit("Serial disconnected")
                break
            except Exception:
                pass

        if self._ser and self._ser.is_open:
            self._ser.close()

    def send_cmd(self, cmd: str):
        if self._ser and self._ser.is_open:
            try:
                self._ser.write(cmd.encode("utf-8"))
            except serial.SerialException:
                pass

    def stop(self):
        self._running = False
        self.wait(3000)


# ── Circular countdown widget ─────────────────────────────────────────────────

class CircularTimer(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self._progress = 0.0
        self._label    = "—"
        self._sub      = ""
        self.setMinimumSize(150, 150)

    def set_progress(self, progress: float, label: str, sub: str = ""):
        self._progress = max(0.0, min(1.0, progress))
        self._label    = label
        self._sub      = sub
        self.update()

    def paintEvent(self, _):
        p    = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        w, h = self.width(), self.height()
        side = min(w, h) - 12
        x    = (w - side) // 2
        y    = (h - side) // 2
        rect = QRectF(x, y, side, side)

        pen_bg = QPen(QColor(DIV), 10, Qt.SolidLine, Qt.RoundCap)
        p.setPen(pen_bg)
        p.drawArc(rect, 0, 360 * 16)

        if self._progress > 0.0:
            pen_fg = QPen(QColor(BLUE_MID), 10, Qt.SolidLine, Qt.RoundCap)
            p.setPen(pen_fg)
            p.drawArc(rect, 90 * 16, int(self._progress * 360 * 16))

        p.setPen(QColor(TEXT))
        f_big = QFont("Segoe UI", max(10, int(side * 0.16)), QFont.Bold)
        p.setFont(f_big)
        p.drawText(QRectF(x, y + side * 0.28, side, side * 0.26),
                   Qt.AlignCenter, self._label)

        if self._sub:
            p.setPen(QColor(MUTED))
            f_sm = QFont("Segoe UI", max(7, int(side * 0.09)))
            p.setFont(f_sm)
            p.drawText(QRectF(x, y + side * 0.54, side, side * 0.20),
                       Qt.AlignCenter, self._sub)
        p.end()


# ── Reusable widgets ──────────────────────────────────────────────────────────

def make_card(title: str = ""):
    """Return (QFrame, inner QVBoxLayout)."""
    f = QFrame()
    f.setObjectName("Card")
    f.setStyleSheet(f"QFrame#Card {{background:{CARD};border:1.5px solid {BORDER};"
                    f"border-radius:10px;}}")
    vl = QVBoxLayout(f)
    vl.setContentsMargins(14, 12, 14, 12)
    vl.setSpacing(7)
    if title:
        lbl = QLabel(title.upper())
        lbl.setStyleSheet(f"color:{MUTED};font-size:10px;font-weight:700;"
                          f"letter-spacing:0.8px;border:none;background:transparent;")
        vl.addWidget(lbl)
    return f, vl


class EncoderCard(QFrame):
    def __init__(self, title: str, color: str = BLUE_MID, parent=None):
        super().__init__(parent)
        self.setObjectName("EC")
        self.setStyleSheet(f"QFrame#EC{{background:{BLUE_L};border-radius:8px;border:none;}}")
        vl = QVBoxLayout(self)
        vl.setContentsMargins(10, 7, 10, 7)
        vl.setSpacing(1)
        t = QLabel(title)
        t.setStyleSheet(f"color:{MUTED};font-size:10px;font-weight:600;"
                        f"border:none;background:transparent;")
        self._v = QLabel("—")
        self._v.setStyleSheet(f"color:{color};font-size:20px;font-weight:700;"
                              f"border:none;background:transparent;")
        vl.addWidget(t)
        vl.addWidget(self._v)

    def update_value(self, v: float):
        self._v.setText(f"{v:+.3f}°")


class InfoRow(QWidget):
    def __init__(self, label: str, parent=None):
        super().__init__(parent)
        self.setStyleSheet("background:transparent;")
        hl = QHBoxLayout(self)
        hl.setContentsMargins(0, 0, 0, 0)
        lbl = QLabel(label)
        lbl.setStyleSheet(f"color:{MUTED};font-size:12px;")
        self._v = QLabel("—")
        self._v.setStyleSheet(f"color:{TEXT};font-size:12px;font-weight:600;")
        hl.addWidget(lbl)
        hl.addStretch()
        hl.addWidget(self._v)

    def set_value(self, t: str):
        self._v.setText(t)


class MetricCard(QFrame):
    def __init__(self, label: str, unit: str = "", color: str = BLUE_MID, parent=None):
        super().__init__(parent)
        self._unit = unit
        self.setObjectName("MC")
        self.setStyleSheet(f"QFrame#MC{{background:{CARD};border:1.5px solid {BORDER};"
                           f"border-radius:8px;}}")
        vl = QVBoxLayout(self)
        vl.setContentsMargins(10, 7, 10, 7)
        vl.setSpacing(1)
        lbl = QLabel(label)
        lbl.setStyleSheet(f"color:{MUTED};font-size:9px;font-weight:700;"
                          f"border:none;background:transparent;")
        self._v = QLabel("—")
        self._v.setStyleSheet(f"color:{color};font-size:17px;font-weight:700;"
                              f"border:none;background:transparent;")
        vl.addWidget(lbl)
        vl.addWidget(self._v)

    def set_value(self, v: float):
        self._v.setText(f"{v:.3f}{self._unit}")

    def set_text(self, t: str):
        self._v.setText(t)


class QualityBar(QFrame):
    def __init__(self, label: str, color: str = BLUE_MID, parent=None):
        super().__init__(parent)
        self.setObjectName("QB")
        self.setStyleSheet(f"QFrame#QB{{background:{CARD};border:1.5px solid {BORDER};"
                           f"border-radius:8px;}}")
        vl = QVBoxLayout(self)
        vl.setContentsMargins(10, 6, 10, 6)
        vl.setSpacing(3)
        hl = QHBoxLayout()
        lbl = QLabel(label)
        lbl.setStyleSheet(f"color:{TEXT};font-size:11px;font-weight:600;"
                          f"border:none;background:transparent;")
        self._pct = QLabel("—")
        self._pct.setStyleSheet(f"color:{color};font-size:11px;font-weight:700;"
                                f"border:none;background:transparent;")
        hl.addWidget(lbl); hl.addStretch(); hl.addWidget(self._pct)
        vl.addLayout(hl)
        self._bar = QProgressBar()
        self._bar.setRange(0, 100); self._bar.setValue(0)
        self._bar.setTextVisible(False); self._bar.setFixedHeight(6)
        self._bar.setStyleSheet(
            f"QProgressBar{{background:{DIV};border-radius:3px;border:none;}}"
            f"QProgressBar::chunk{{background:{color};border-radius:3px;}}"
        )
        vl.addWidget(self._bar)

    def set_value(self, pct: float):
        pct = max(0.0, min(100.0, pct))
        self._bar.setValue(int(pct))
        self._pct.setText(f"{pct:.1f}%")


class ProgressCard(QFrame):
    def __init__(self, title: str, color: str = BLUE_MID, parent=None):
        super().__init__(parent)
        self.setObjectName("PC")
        self.setStyleSheet(f"QFrame#PC{{background:{CARD};border:1.5px solid {BORDER};"
                           f"border-radius:10px;}}")
        vl = QVBoxLayout(self)
        vl.setContentsMargins(14, 10, 14, 10)
        vl.setSpacing(5)
        hl = QHBoxLayout()
        lbl = QLabel(title)
        lbl.setStyleSheet(f"color:{TEXT};font-size:13px;font-weight:600;"
                          f"border:none;background:transparent;")
        self._pct = QLabel("0%")
        self._pct.setStyleSheet(f"color:{color};font-size:13px;font-weight:700;"
                                f"border:none;background:transparent;")
        hl.addWidget(lbl); hl.addStretch(); hl.addWidget(self._pct)
        vl.addLayout(hl)
        self._bar = QProgressBar()
        self._bar.setRange(0, 100); self._bar.setValue(0)
        self._bar.setTextVisible(False); self._bar.setFixedHeight(8)
        self._bar.setStyleSheet(
            f"QProgressBar{{background:{DIV};border-radius:4px;border:none;}}"
            f"QProgressBar::chunk{{background:{color};border-radius:4px;}}"
        )
        vl.addWidget(self._bar)

    def set_progress(self, pct: int):
        pct = max(0, min(100, pct))
        self._bar.setValue(pct)
        self._pct.setText(f"{pct}%")


class WorkflowStep(QWidget):
    DONE    = "done"
    ACTIVE  = "active"
    PENDING = "pending"

    def __init__(self, text: str, parent=None):
        super().__init__(parent)
        self.setStyleSheet("background:transparent;")
        hl = QHBoxLayout(self)
        hl.setContentsMargins(2, 1, 2, 1)
        hl.setSpacing(7)
        self._icon = QLabel("○")
        self._icon.setFixedWidth(14)
        self._lbl  = QLabel(text)
        self._state = ""
        hl.addWidget(self._icon)
        hl.addWidget(self._lbl, stretch=1)
        self.set_state(self.PENDING)

    def set_state(self, state: str):
        if state == self._state:
            return
        self._state = state
        if state == self.DONE:
            self._icon.setText("✓")
            self._icon.setStyleSheet(f"color:{GREEN};font-weight:bold;font-size:12px;")
            self._lbl.setStyleSheet(f"color:{GREEN};font-size:11px;")
        elif state == self.ACTIVE:
            self._icon.setText("►")
            self._icon.setStyleSheet(f"color:{BLUE_MID};font-weight:bold;font-size:11px;")
            self._lbl.setStyleSheet(f"color:{BLUE_MID};font-size:11px;font-weight:600;")
        else:
            self._icon.setText("○")
            self._icon.setStyleSheet(f"color:{MUTED};font-size:11px;")
            self._lbl.setStyleSheet(f"color:{MUTED};font-size:11px;")


# ── Report dialog ─────────────────────────────────────────────────────────────

class ReportDialog(QDialog):
    """Three-card report: Random calibration, Incremental calibration, Speed test."""

    def __init__(self, rand_data: list, inc_data: list, speed_data: list, parent=None):
        super().__init__(parent)
        self._rand_data  = rand_data
        self._inc_data   = inc_data
        self._speed_data = speed_data

        self.setWindowTitle("Calibration Report")
        self.resize(1600, 700)
        self.setStyleSheet(f"background:{BG};")

        import pyqtgraph as pg
        pg.setConfigOption("background", CARD)
        pg.setConfigOption("foreground", TEXT)

        root = QVBoxLayout(self)
        root.setContentsMargins(16, 14, 16, 14)
        root.setSpacing(12)

        title = QLabel("Calibration Report")
        title.setStyleSheet(f"color:{TEXT};font-size:17px;font-weight:700;"
                            f"border:none;background:transparent;")
        root.addWidget(title)

        # ── Shared helpers ────────────────────────────────────────────────────

        def _axis_style(pw):
            pw.showGrid(x=True, y=True, alpha=0.22)
            pw.getAxis("left").setPen(pg.mkPen(BORDER))
            pw.getAxis("bottom").setPen(pg.mkPen(BORDER))
            pw.addLegend(offset=(8, 8), labelTextColor=TEXT,
                         brush=pg.mkBrush(CARD + "ee"), pen=pg.mkPen(BORDER))

        def _make_stat_lbl(lbl_text, color, txt):
            w = QWidget(); w.setStyleSheet("background:transparent;")
            hl = QHBoxLayout(w); hl.setContentsMargins(0, 0, 0, 0)
            lb = QLabel(lbl_text)
            lb.setStyleSheet(f"color:{MUTED};font-size:11px;border:none;background:transparent;")
            vl = QLabel(txt)
            vl.setStyleSheet(f"color:{color};font-size:12px;font-weight:700;"
                             f"border:none;background:transparent;")
            hl.addWidget(lb); hl.addStretch(); hl.addWidget(vl)
            return w

        def pos_stat_row(lbl_text, color, err_fn, ds):
            gm, sd, n = ReportDialog.settled_stats(ds, err_fn)
            txt = (f"mean err = {gm:+.4f}°    σ = {sd:.4f}°    (n={n} positions)"
                   if gm is not None else "insufficient settled data")
            return _make_stat_lbl(lbl_text, color, txt)

        def spd_stat_row(lbl_text, color, err_fn, ds):
            m, sd = ReportDialog.speed_stats(ds, err_fn)
            txt = (f"mean err = {m:+.4f}°    σ = {sd:.4f}°    (n={len(ds):,} pts)"
                   if m is not None else "no data")
            return _make_stat_lbl(lbl_text, color, txt)

        # ── cards_row (all three side-by-side) ───────────────────────────────
        cards_row = QHBoxLayout()
        cards_row.setSpacing(14)

        # ── Position calibration cards (Random + Incremental) ─────────────────
        for label, dataset in [("Random Calibration  (60 s)", rand_data),
                                ("Incremental Calibration  (0° → 350°)", inc_data)]:
            cf, cl = make_card(label)
            cl.setSpacing(10)

            if not dataset:
                cl.addWidget(QLabel("No data recorded."))
            else:
                t_arr  = np.array([d["time_ms"] / 1000.0 for d in dataset])
                t_arr -= t_arr[0]
                e1 = np.array([d["enc1"]   for d in dataset])
                e2 = np.array([d["enc2"]   for d in dataset])
                e3 = np.array([d["as5600"] for d in dataset])

                pw = pg.PlotWidget()
                pw.setMinimumHeight(280)
                pw.setLabel("left",   "Angle (°)", color=MUTED, size="9pt")
                pw.setLabel("bottom", "Time (s)",  color=MUTED, size="9pt")
                _axis_style(pw)
                pw.plot(t_arr, e1, pen=pg.mkPen("#1976D2", width=2),   name="Maxon Enc (ref)")
                pw.plot(t_arr, e2, pen=pg.mkPen("#BF360C", width=1.5), name="Optical Enc")
                pw.plot(t_arr, e3, pen=pg.mkPen("#2E7D32", width=1.5), name="Magnetic Enc")
                cl.addWidget(pw)

                cl.addWidget(pos_stat_row("Optical Enc − Maxon Enc",  "#BF360C",
                                          lambda p: p["enc2"] - p["enc1"], dataset))
                cl.addWidget(pos_stat_row("Magnetic Enc − Maxon Enc", "#2E7D32",
                                          lambda p: p["as5600"] - p["enc1"], dataset))

            cards_row.addWidget(cf, stretch=1)

        # ── Speed test card ───────────────────────────────────────────────────
        sf, sl = make_card("Speed Test  (encoder error vs speed)")
        sl.setSpacing(10)

        if not speed_data:
            sl.addWidget(QLabel("No speed test data recorded."))
        else:
            spd_arr  = np.array([abs(d.get("speed_cmd", 0)) for d in speed_data])
            err2_arr = np.array([d["enc2"]   - d["enc1"] for d in speed_data])
            err3_arr = np.array([d["as5600"] - d["enc1"] for d in speed_data])

            spw = pg.PlotWidget()
            spw.setMinimumHeight(280)
            spw.setLabel("left",   "Enc Error (°)",    color=MUTED, size="9pt")
            spw.setLabel("bottom", "|Speed CMD| (PWM)", color=MUTED, size="9pt")
            _axis_style(spw)
            spw.plot(spd_arr, err2_arr,
                     pen=None, symbol='o', symbolSize=2,
                     symbolBrush=pg.mkBrush("#BF360C"), symbolPen=None,
                     name="Optical Enc − Maxon Enc")
            spw.plot(spd_arr, err3_arr,
                     pen=None, symbol='o', symbolSize=2,
                     symbolBrush=pg.mkBrush("#2E7D32"), symbolPen=None,
                     name="Magnetic Enc − Maxon Enc")
            sl.addWidget(spw)

            sl.addWidget(spd_stat_row("Optical Enc − Maxon Enc",  "#BF360C",
                                      lambda p: p["enc2"] - p["enc1"], speed_data))
            sl.addWidget(spd_stat_row("Magnetic Enc − Maxon Enc", "#2E7D32",
                                      lambda p: p["as5600"] - p["enc1"], speed_data))

        cards_row.addWidget(sf, stretch=1)
        root.addLayout(cards_row, stretch=1)

        # ── Button row ────────────────────────────────────────────────────────
        btn_row = QHBoxLayout()
        btn_row.setSpacing(10)
        btn_row.addStretch()

        self._save_lbl = QLabel("")
        self._save_lbl.setStyleSheet(f"color:{GREEN};font-size:11px;border:none;background:transparent;")
        btn_row.addWidget(self._save_lbl)

        btn_save = QPushButton("💾  Save Report")
        btn_save.setFixedHeight(34)
        btn_save.setStyleSheet(
            f"QPushButton{{background:{GREEN_L};color:{GREEN};border:1.5px solid {GREEN};"
            f"border-radius:7px;font-size:13px;font-weight:600;padding:0 20px;}}"
            f"QPushButton:hover{{background:{GREEN};color:white;}}"
        )
        btn_save.clicked.connect(self._save_report)
        btn_row.addWidget(btn_save)

        btn_close = QPushButton("Close")
        btn_close.setFixedHeight(34)
        btn_close.setStyleSheet(
            f"QPushButton{{background:{BLUE_L};color:{BLUE};border:1.5px solid {BLUE};"
            f"border-radius:7px;font-size:13px;font-weight:600;padding:0 20px;}}"
            f"QPushButton:hover{{background:{BLUE};color:white;}}"
        )
        btn_close.clicked.connect(self.accept)
        btn_row.addWidget(btn_close)
        root.addLayout(btn_row)

    # ── Static stat functions (reused by _save_report) ────────────────────────

    @staticmethod
    def settled_stats(ds, err_fn):
        """Settled-window stats for position calibration.
        Returns (grand_mean, pooled_noise_SD, n_positions)."""
        from collections import defaultdict
        groups = defaultdict(list)
        for pt in ds:
            groups[round(pt["target"], 1)].append(pt)
        per_target_means, per_target_vars = [], []
        for pts in groups.values():
            if len(pts) < 10:
                continue
            pts = sorted(pts, key=lambda x: x["time_ms"])
            t_max = pts[-1]["time_ms"]
            window = [p for p in pts if t_max - p["time_ms"] <= 3000]
            if len(window) < 30:
                continue
            errs = np.array([err_fn(p) for p in window])
            per_target_means.append(float(np.mean(errs)))
            per_target_vars.append(float(np.var(errs)))
        if len(per_target_means) < 2:
            return None, None, 0
        M  = float(np.mean(per_target_means))
        sd = float(np.sqrt(np.mean(per_target_vars)))
        return M, sd, len(per_target_means)

    @staticmethod
    def speed_stats(ds, err_fn):
        """Simple mean ± SD over all speed-test packets."""
        if len(ds) < 10:
            return None, None
        errs = np.array([err_fn(p) for p in ds])
        return float(np.mean(errs)), float(np.std(errs))

    # ── Save report (JSON summary + PNG screenshot) ───────────────────────────

    def _save_report(self):
        import json
        os.makedirs("calibration_data", exist_ok=True)
        ts = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")

        # ── Compute summary stats ─────────────────────────────────────────────
        def _pos_entry(ds):
            if not ds:
                return {"n_points": 0}
            m2, s2, n2 = self.settled_stats(ds, lambda p: p["enc2"]   - p["enc1"])
            m3, s3, n3 = self.settled_stats(ds, lambda p: p["as5600"] - p["enc1"])
            return {
                "n_points": len(ds),
                "optical_enc": {
                    "mean_error_deg": round(m2, 6) if m2 is not None else None,
                    "noise_sd_deg":   round(s2, 6) if s2 is not None else None,
                    "n_positions":    n2,
                },
                "magnetic_enc": {
                    "mean_error_deg": round(m3, 6) if m3 is not None else None,
                    "noise_sd_deg":   round(s3, 6) if s3 is not None else None,
                    "n_positions":    n3,
                },
            }

        def _spd_entry(ds):
            if not ds:
                return {"n_points": 0}
            m2, s2 = self.speed_stats(ds, lambda p: p["enc2"]   - p["enc1"])
            m3, s3 = self.speed_stats(ds, lambda p: p["as5600"] - p["enc1"])
            return {
                "n_points": len(ds),
                "optical_enc": {
                    "mean_error_deg": round(m2, 6) if m2 is not None else None,
                    "sd_deg":         round(s2, 6) if s2 is not None else None,
                },
                "magnetic_enc": {
                    "mean_error_deg": round(m3, 6) if m3 is not None else None,
                    "sd_deg":         round(s3, 6) if s3 is not None else None,
                },
            }

        summary = {
            "timestamp":              ts,
            "random_calibration":     _pos_entry(self._rand_data),
            "incremental_calibration": _pos_entry(self._inc_data),
            "speed_test":             _spd_entry(self._speed_data),
        }

        json_path = os.path.join("calibration_data", f"summary_{ts}.json")
        with open(json_path, "w", encoding="utf-8") as f:
            json.dump(summary, f, indent=2)

        # ── Screenshot of this dialog ─────────────────────────────────────────
        QApplication.processEvents()          # let plots finish rendering
        pixmap = self.grab()
        png_path = os.path.join("calibration_data", f"report_{ts}.png")
        pixmap.save(png_path, "PNG")

        self._save_lbl.setText(f"Saved → summary_{ts}.json  +  report_{ts}.png")


# ── Main window ───────────────────────────────────────────────────────────────

class MainWindow(QMainWindow):

    def __init__(self):
        super().__init__()
        self.setWindowTitle("Systematic Calibration  |  Motor · Encoder · Sensor Validation")
        self.resize(1600, 950)
        self.setMinimumSize(1280, 760)

        # state
        self._worker: Optional[SerialWorker] = None
        self._connected   = False
        self._phase       = Phase.IDLE
        self._last_data: Optional[dict] = None
        self._prev_auto   = AUTO_NONE
        self._rand_start  = 0.0
        self._speed_start = 0.0
        self._rand_data:  List[dict] = []
        self._inc_data:   List[dict] = []
        self._speed_data: List[dict] = []
        self._errors      = deque(maxlen=RING_MAXLEN)
        self._enc2_errs   = deque(maxlen=RING_MAXLEN)
        self._enc3_errs   = deque(maxlen=RING_MAXLEN)
        self._omegas      = deque(maxlen=RING_MAXLEN)
        self._recv_times  = deque(maxlen=500)
        self._samples     = 0

        # plot ring buffers
        PLOT_LEN = 3000   # 30 s at 100 Hz
        self._pt    = deque(maxlen=PLOT_LEN)
        self._penc1 = deque(maxlen=PLOT_LEN)
        self._penc2 = deque(maxlen=PLOT_LEN)
        self._penc3 = deque(maxlen=PLOT_LEN)
        self._perr2 = deque(maxlen=PLOT_LEN)
        self._perr3 = deque(maxlen=PLOT_LEN)

        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(0)

        root.addWidget(self._build_header())

        body = QWidget()
        body.setStyleSheet(f"background:{BG};")
        body_vl = QVBoxLayout(body)
        body_vl.setContentsMargins(14, 12, 14, 10)
        body_vl.setSpacing(10)
        root.addWidget(body, stretch=1)

        cols = QHBoxLayout()
        cols.setSpacing(12)
        cols.addWidget(self._build_left(),   stretch=25)
        cols.addWidget(self._build_center(), stretch=45)
        cols.addWidget(self._build_right(),  stretch=30)
        body_vl.addLayout(cols, stretch=1)

        body_vl.addWidget(self._build_bottom())
        body_vl.addWidget(self._build_log())

        # timers
        self._ui_timer = QTimer(self)
        self._ui_timer.timeout.connect(self._ui_tick)
        self._ui_timer.start(UI_TIMER_MS)

        self._hz_timer = QTimer(self)
        self._hz_timer.timeout.connect(self._tick_hz)
        self._hz_timer.start(HZ_TIMER_MS)

        self._hb_timer = QTimer(self)
        self._hb_timer.timeout.connect(lambda: self._send("b"))

        self._refresh_ports()

    # ── Header ────────────────────────────────────────────────────────────────

    def _build_header(self) -> QWidget:
        hdr = QWidget()
        hdr.setFixedHeight(66)
        hdr.setStyleSheet(f"background:{BLUE};")
        hl = QHBoxLayout(hdr)
        hl.setContentsMargins(20, 0, 20, 0)
        hl.setSpacing(8)

        tl = QVBoxLayout(); tl.setSpacing(1)
        t1 = QLabel("Systematic Calibration")
        t1.setStyleSheet("color:white;font-size:19px;font-weight:700;border:none;")
        t2 = QLabel("Motor  ·  Encoder  ·  Sensor Validation")
        t2.setStyleSheet("color:rgba(255,255,255,0.72);font-size:11px;border:none;")
        tl.addWidget(t1); tl.addWidget(t2)
        hl.addLayout(tl)
        hl.addStretch()

        # port + connect
        self._port_combo = QComboBox()
        self._port_combo.setFixedHeight(28)
        self._port_combo.setMinimumWidth(160)
        self._port_combo.setStyleSheet(
            "QComboBox{"
            "  background:#FFFFFF; color:#1A1D2E;"
            "  border:1px solid rgba(255,255,255,0.5); border-radius:5px;"
            "  padding:2px 8px; font-size:12px;"
            "}"
            "QComboBox::drop-down{border:none; width:18px;}"
            "QComboBox::down-arrow{width:10px; height:10px;}"
            "QComboBox QAbstractItemView{"
            "  background:#FFFFFF; color:#1A1D2E;"
            "  selection-background-color:#1565C0;"
            "  selection-color:white;"
            "  border:1px solid #DDE1EC;"
            "}"
        )
        hl.addWidget(self._port_combo)

        btn_rf = QPushButton("↺")
        btn_rf.setFixedSize(28, 28)
        btn_rf.setStyleSheet(
            "QPushButton{background:rgba(255,255,255,0.15);color:white;"
            "border:1px solid rgba(255,255,255,0.35);border-radius:5px;font-size:16px;}"
            "QPushButton:hover{background:rgba(255,255,255,0.28);}"
        )
        btn_rf.clicked.connect(self._refresh_ports)
        hl.addWidget(btn_rf)

        self._btn_connect = QPushButton("Connect")
        self._btn_connect.setFixedHeight(28)
        self._btn_connect.setMinimumWidth(80)
        self._btn_connect.setCheckable(True)
        self._btn_connect.setStyleSheet(
            "QPushButton{background:white;color:#1565C0;border:none;border-radius:5px;"
            "font-size:12px;font-weight:700;padding:0 12px;}"
            "QPushButton:checked{background:#FF7043;color:white;}"
            "QPushButton:hover{background:#E3F2FD;}"
        )
        self._btn_connect.clicked.connect(self._toggle_connection)
        hl.addWidget(self._btn_connect)

        hl.addSpacing(16)

        def chip(txt):
            lbl = QLabel(txt)
            lbl.setStyleSheet(
                "color:rgba(255,255,255,0.55);background:rgba(255,255,255,0.10);"
                "border:1px solid rgba(255,255,255,0.25);border-radius:10px;"
                "padding:2px 10px;font-size:11px;font-weight:600;"
            )
            return lbl

        self._chip_dev = chip("● Device")
        self._chip_mot = chip("● Motor")
        self._chip_enc = chip("● Encoders")
        self._chip_hz  = chip("● 0 Hz")
        for c in (self._chip_dev, self._chip_mot, self._chip_enc, self._chip_hz):
            hl.addWidget(c)

        return hdr

    # ── Left panel ────────────────────────────────────────────────────────────

    def _build_left(self) -> QWidget:
        p = QWidget(); p.setStyleSheet("background:transparent;")
        vl = QVBoxLayout(p); vl.setContentsMargins(0,0,0,0); vl.setSpacing(10)

        ef, el = make_card("Live Encoder Values")
        self._ec1 = EncoderCard("Encoder 1  (Maxon Enc – Reference)",  BLUE_MID)
        self._ec2 = EncoderCard("Encoder 2  (Optical Enc)",            "#BF360C")
        self._ec3 = EncoderCard("Encoder 3  (Magnetic Enc)",           GREEN)
        for ec in (self._ec1, self._ec2, self._ec3):
            el.addWidget(ec)
        vl.addWidget(ef)

        mf, ml = make_card("Motor Status")
        self._r_mode    = InfoRow("Control Type")
        self._r_auto    = InfoRow("Auto Mode")
        self._r_pos     = InfoRow("Motor Position")
        self._r_target  = InfoRow("Target Position")
        self._r_rpm     = InfoRow("Motor Speed (RPM)")
        self._r_pwm     = InfoRow("PWM Output")
        self._r_err     = InfoRow("Tracking Error  (desired−motor)")
        self._r_err_tgt = InfoRow("Error to Target  (target−motor)")
        for r in (self._r_mode, self._r_auto, self._r_pos, self._r_target,
                  self._r_rpm, self._r_pwm, self._r_err, self._r_err_tgt):
            ml.addWidget(r)
        vl.addWidget(mf)

        # workflow tracker lives here, below Motor Status
        wf, wl_layout = make_card("Calibration Workflow")
        wl_layout.setSpacing(1)
        self._wf: List[WorkflowStep] = []
        for txt in WORKFLOW_STEPS:
            s = WorkflowStep(txt)
            wl_layout.addWidget(s); self._wf.append(s)
        vl.addWidget(wf)

        vl.addStretch()
        return p

    # ── Center panel ──────────────────────────────────────────────────────────

    def _build_center(self) -> QWidget:
        p = QWidget(); p.setStyleSheet("background:transparent;")
        vl = QVBoxLayout(p); vl.setContentsMargins(0,0,0,0); vl.setSpacing(10)

        cf, cl = make_card("Calibration Control")
        cl.setSpacing(10)

        # idle view ───────────────────────────────────────────────────────────
        self._w_idle = QWidget(); self._w_idle.setStyleSheet("background:transparent;")
        iv = QVBoxLayout(self._w_idle); iv.setAlignment(Qt.AlignCenter); iv.setSpacing(14)
        desc = QLabel(
            "START POSITION CALIBRATION  →  Random 60 s  +  Incremental 0°→350°\n"
            "START SPEED TEST  →  Random speed sweep 60 s  (encoder error vs speed)"
        )
        desc.setAlignment(Qt.AlignCenter)
        desc.setStyleSheet(f"color:{MUTED};font-size:13px;border:none;background:transparent;")
        iv.addWidget(desc)

        btn_row = QHBoxLayout(); btn_row.setSpacing(12); btn_row.setAlignment(Qt.AlignCenter)

        self._btn_start = QPushButton("▶   START POSITION CALIBRATION")
        self._btn_start.setFixedHeight(48)
        self._btn_start.setMinimumWidth(280)
        self._btn_start.setStyleSheet(
            f"QPushButton{{background:{BLUE};color:white;font-size:13px;font-weight:700;"
            f"border-radius:10px;border:none;padding:0 16px;}}"
            f"QPushButton:hover{{background:{BLUE_MID};}}"
            f"QPushButton:disabled{{background:#B0BEC5;color:#78909C;}}"
        )
        self._btn_start.clicked.connect(self._start_analysis)
        btn_row.addWidget(self._btn_start)

        self._btn_speed = QPushButton("▶   START SPEED TEST")
        self._btn_speed.setFixedHeight(48)
        self._btn_speed.setMinimumWidth(200)
        self._btn_speed.setStyleSheet(
            f"QPushButton{{background:{GREEN};color:white;font-size:13px;font-weight:700;"
            f"border-radius:10px;border:none;padding:0 16px;}}"
            f"QPushButton:hover{{background:#388E3C;}}"
            f"QPushButton:disabled{{background:#B0BEC5;color:#78909C;}}"
        )
        self._btn_speed.clicked.connect(self._start_speed_test)
        btn_row.addWidget(self._btn_speed)

        iv.addLayout(btn_row)
        cl.addWidget(self._w_idle)

        # active view ─────────────────────────────────────────────────────────
        self._w_active = QWidget()
        self._w_active.setStyleSheet("background:transparent;")
        self._w_active.setVisible(False)
        av = QVBoxLayout(self._w_active); av.setSpacing(10)

        top_row = QHBoxLayout()
        title_col = QVBoxLayout(); title_col.setSpacing(2)
        self._lbl_proc   = QLabel("Random Position Calibration")
        self._lbl_proc.setStyleSheet(f"color:{TEXT};font-size:14px;font-weight:700;"
                                     f"border:none;background:transparent;")
        self._lbl_status = QLabel("Starting…")
        self._lbl_status.setStyleSheet(f"color:{GREEN};font-size:12px;font-weight:600;"
                                       f"border:none;background:transparent;")
        title_col.addWidget(self._lbl_proc); title_col.addWidget(self._lbl_status)
        top_row.addLayout(title_col); top_row.addStretch()

        self._btn_abort = QPushButton("■  Abort")
        self._btn_abort.setFixedHeight(28)
        self._btn_abort.setStyleSheet(
            f"QPushButton{{background:{RED_L};color:{RED};border:1px solid {RED};"
            f"border-radius:5px;font-size:12px;font-weight:600;padding:0 12px;}}"
            f"QPushButton:hover{{background:{RED};color:white;}}"
        )
        self._btn_abort.clicked.connect(self._abort_analysis)
        top_row.addWidget(self._btn_abort)
        av.addLayout(top_row)

        mid_row = QHBoxLayout(); mid_row.setSpacing(16)
        self._circ = CircularTimer()
        self._circ.setFixedSize(180, 180)
        mid_row.addWidget(self._circ, alignment=Qt.AlignVCenter)

        # encoder error bars beside the timer
        err_col = QVBoxLayout(); err_col.setSpacing(10)
        err_title = QLabel("Live Encoder Error  vs ENC1")
        err_title.setStyleSheet(f"color:{MUTED};font-size:10px;font-weight:700;"
                                f"border:none;background:transparent;")
        err_col.addWidget(err_title)

        def _err_row(label: str, color: str):
            rw = QWidget(); rw.setStyleSheet("background:transparent;")
            rv = QVBoxLayout(rw); rv.setContentsMargins(0,0,0,0); rv.setSpacing(3)
            hdr = QHBoxLayout()
            lb = QLabel(label)
            lb.setStyleSheet(f"color:{TEXT};font-size:12px;font-weight:600;"
                             f"border:none;background:transparent;")
            vl_lbl = QLabel("—")
            vl_lbl.setStyleSheet(f"color:{color};font-size:14px;font-weight:700;"
                                 f"border:none;background:transparent;")
            hdr.addWidget(lb); hdr.addStretch(); hdr.addWidget(vl_lbl)
            rv.addLayout(hdr)
            bar = QProgressBar()
            bar.setRange(0, 1000); bar.setValue(0)
            bar.setTextVisible(False); bar.setFixedHeight(8)
            bar.setStyleSheet(
                f"QProgressBar{{background:{DIV};border-radius:4px;border:none;}}"
                f"QProgressBar::chunk{{background:{color};border-radius:4px;}}"
            )
            rv.addWidget(bar)
            return rw, vl_lbl, bar

        rw2, self._v_err2, self._b_err2 = _err_row("Optical Enc − Maxon Enc",  "#BF360C")
        rw3, self._v_err3, self._b_err3 = _err_row("Magnetic Enc − Maxon Enc", "#2E7D32")
        err_col.addWidget(rw2)
        err_col.addWidget(rw3)
        err_col.addStretch()
        mid_row.addLayout(err_col, stretch=1)
        av.addLayout(mid_row)
        cl.addWidget(self._w_active)

        # complete view ───────────────────────────────────────────────────────
        self._w_complete = QWidget()
        self._w_complete.setStyleSheet("background:transparent;")
        self._w_complete.setVisible(False)
        cv = QVBoxLayout(self._w_complete)
        cv.setAlignment(Qt.AlignCenter); cv.setSpacing(16)

        suc = QFrame(); suc.setObjectName("Suc")
        suc.setStyleSheet(f"QFrame#Suc{{background:{GREEN_L};border:2px solid {GREEN};"
                          f"border-radius:10px;}}")
        sl = QVBoxLayout(suc); sl.setAlignment(Qt.AlignCenter); sl.setContentsMargins(20,16,20,16)
        lc = QLabel("✔"); lc.setAlignment(Qt.AlignCenter)
        lc.setStyleSheet(f"color:{GREEN};font-size:44px;border:none;background:transparent;")
        ls = QLabel("Calibration Completed Successfully")
        ls.setAlignment(Qt.AlignCenter)
        ls.setStyleSheet(f"color:{GREEN};font-size:15px;font-weight:700;"
                         f"border:none;background:transparent;")
        sl.addWidget(lc); sl.addWidget(ls)
        cv.addWidget(suc)

        br = QHBoxLayout(); br.setSpacing(10)
        for label, fn in [("Export CSV", self._export_csv),
                          ("View Report", self._view_report),
                          ("Run Again", self._run_again)]:
            b = QPushButton(label)
            b.setFixedHeight(36)
            b.setStyleSheet(
                f"QPushButton{{background:{BLUE_L};color:{BLUE};border:1.5px solid {BLUE};"
                f"border-radius:8px;font-size:13px;font-weight:600;padding:0 16px;}}"
                f"QPushButton:hover{{background:{BLUE};color:white;}}"
            )
            b.clicked.connect(fn)
            br.addWidget(b)
        cv.addLayout(br)
        cl.addWidget(self._w_complete)

        vl.addWidget(cf)

        # ── Encoder Angles graph ──────────────────────────────────────────────
        import pyqtgraph as pg
        pg.setConfigOption("background", CARD)
        pg.setConfigOption("foreground", TEXT)

        gf1, gl1 = make_card("Encoder Angles  (° vs time)")
        self._pw1 = pg.PlotWidget()
        self._pw1.setMinimumHeight(180)
        self._pw1.showGrid(x=True, y=True, alpha=0.22)
        self._pw1.setLabel("left",   "Angle (°)", color=MUTED, size="9pt")
        self._pw1.setLabel("bottom", "Time (s)",  color=MUTED, size="9pt")
        self._pw1.getAxis("left").setPen(pg.mkPen(BORDER))
        self._pw1.getAxis("bottom").setPen(pg.mkPen(BORDER))
        self._pw1.addLegend(offset=(8, 8), labelTextColor=TEXT,
                            brush=pg.mkBrush(CARD + "ee"), pen=pg.mkPen(BORDER))
        self._c_enc1 = self._pw1.plot([], [], pen=pg.mkPen("#1976D2", width=2),   name="Maxon Enc (ref)")
        self._c_enc2 = self._pw1.plot([], [], pen=pg.mkPen("#BF360C", width=1.5), name="Optical Enc")
        self._c_enc3 = self._pw1.plot([], [], pen=pg.mkPen("#2E7D32", width=1.5), name="Magnetic Enc")
        gl1.addWidget(self._pw1)
        vl.addWidget(gf1)

        vl.addStretch()
        return p

    # ── Right panel ───────────────────────────────────────────────────────────

    def _build_right(self) -> QWidget:
        p = QWidget(); p.setStyleSheet("background:transparent;")
        vl = QVBoxLayout(p); vl.setContentsMargins(0,0,0,0); vl.setSpacing(10)

        sf, sl = make_card("Session Info")
        sl.setSpacing(8)

        self._r_samp   = InfoRow("Samples Collected")
        self._r_rand_s = InfoRow("Random Data Points")
        self._r_inc_s  = InfoRow("Incremental Data Points")
        self._r_spd_s  = InfoRow("Speed Test Data Points")
        for r in (self._r_samp, self._r_rand_s, self._r_inc_s, self._r_spd_s):
            sl.addWidget(r)

        sep = QFrame(); sep.setFrameShape(QFrame.HLine)
        sep.setStyleSheet(f"color:{DIV};max-height:1px;border:none;background:{DIV};")
        sl.addWidget(sep)

        note = QLabel(
            "Maxon Enc is the reference.\n"
            "Optical and Magnetic Enc errors\n"
            "are computed vs Maxon Enc.\n\n"
            "The Report shows per-phase plots\n"
            "and average errors for both encoders."
        )
        note.setStyleSheet(f"color:{MUTED};font-size:11px;line-height:160%;"
                           f"border:none;background:transparent;")
        sl.addWidget(note)
        sl.addStretch()
        vl.addWidget(sf, stretch=1)
        return p

    # ── Bottom section ────────────────────────────────────────────────────────

    def _build_bottom(self) -> QWidget:
        w = QWidget(); w.setStyleSheet("background:transparent;")
        hl = QHBoxLayout(w); hl.setContentsMargins(0,0,0,0); hl.setSpacing(10)
        self._pc_rand  = ProgressCard("Random Calibration",       BLUE_MID)
        self._pc_inc   = ProgressCard("Incremental Calibration",  GREEN)
        self._pc_speed = ProgressCard("Speed Test",               "#7B1FA2")
        self._pc_save  = ProgressCard("Saving Results",           "#BF360C")
        hl.addWidget(self._pc_rand)
        hl.addWidget(self._pc_inc)
        hl.addWidget(self._pc_speed)
        hl.addWidget(self._pc_save)
        return w

    # ── Activity log ──────────────────────────────────────────────────────────

    def _build_log(self) -> QWidget:
        lf, ll = make_card("Live Activity Log")
        self._log_body = QWidget(); self._log_body.setStyleSheet("background:transparent;")
        self._log_vl   = QVBoxLayout(self._log_body)
        self._log_vl.setContentsMargins(0,0,0,0); self._log_vl.setSpacing(1)
        self._log_vl.addStretch()

        sc = QScrollArea()
        sc.setWidget(self._log_body); sc.setWidgetResizable(True)
        sc.setFixedHeight(100); sc.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        sc.setStyleSheet(
            f"QScrollArea{{border:none;background:{CARD};}}"
            f"QScrollBar:vertical{{background:{DIV};width:6px;border:none;}}"
            f"QScrollBar::handle:vertical{{background:{BORDER};border-radius:3px;}}"
        )
        ll.addWidget(sc)
        return lf

    def _log(self, msg: str, color: str = TEXT):
        ts  = datetime.datetime.now().strftime("%H:%M:%S")
        row = QHBoxLayout(); row.setContentsMargins(0,0,0,0)
        lt  = QLabel(ts)
        lt.setStyleSheet(f"color:{MUTED};font-size:10px;min-width:58px;"
                         f"border:none;background:transparent;")
        lm  = QLabel(msg)
        lm.setStyleSheet(f"color:{color};font-size:10px;border:none;background:transparent;")
        row.addWidget(lt); row.addWidget(lm, stretch=1)
        c = QWidget(); c.setStyleSheet("background:transparent;"); c.setLayout(row)
        self._log_vl.insertWidget(0, c)

    # ── Calibration sequence ──────────────────────────────────────────────────

    def _start_analysis(self):
        if not self._connected:
            QMessageBox.warning(self, "Not Connected", "Connect to the device first.")
            return
        self._phase      = Phase.RANDOM
        self._rand_start = time.monotonic()
        self._rand_data.clear(); self._inc_data.clear()
        self._errors.clear(); self._enc2_errs.clear()
        self._enc3_errs.clear(); self._omegas.clear()
        self._samples = 0; self._prev_auto = AUTO_NONE

        self._w_idle.setVisible(False)
        self._w_active.setVisible(True)
        self._w_complete.setVisible(False)

        self._lbl_proc.setText("Random Position Calibration")
        self._lbl_status.setText("Starting…")
        for s in self._wf: s.set_state(WorkflowStep.PENDING)
        self._wf[0].set_state(WorkflowStep.DONE)
        self._wf[1].set_state(WorkflowStep.DONE)
        self._wf[2].set_state(WorkflowStep.ACTIVE)

        self._pc_rand.set_progress(0); self._pc_inc.set_progress(0)
        self._pc_save.set_progress(0)
        self._log("Analysis started — initialising random calibration", BLUE_MID)

        self._send("n")
        QTimer.singleShot(300, lambda: self._send("r"))
        QTimer.singleShot(700, lambda: self._send("1") if self._phase == Phase.RANDOM else None)

    def _abort_analysis(self):
        self._send("n")
        self._phase = Phase.IDLE
        self._w_active.setVisible(False)
        self._w_idle.setVisible(True)
        self._log("Analysis aborted", RED)

    def _start_speed_test(self):
        if not self._connected:
            QMessageBox.warning(self, "Not Connected", "Connect to the device first.")
            return
        self._phase       = Phase.SPEED
        self._speed_start = time.monotonic()
        self._speed_data.clear()
        self._errors.clear(); self._enc2_errs.clear()
        self._enc3_errs.clear(); self._omegas.clear()
        self._samples = 0; self._prev_auto = AUTO_NONE

        self._w_idle.setVisible(False)
        self._w_active.setVisible(True)
        self._w_complete.setVisible(False)

        self._lbl_proc.setText("Speed Test  (random ±PWM, 60 s)")
        self._lbl_status.setText("Starting…")
        self._pc_speed.set_progress(0)
        self._log("Speed test started — sending command '3'", GREEN)

        self._send("n")
        QTimer.singleShot(300, lambda: self._send("r"))
        QTimer.singleShot(700, lambda: self._send("3") if self._phase == Phase.SPEED else None)

    def _on_speed_done(self):
        self._pc_speed.set_progress(100)
        self._log("Speed test complete — saving CSV…", GREEN)
        self._send("n")

        self._pc_save.set_progress(30)
        QApplication.processEvents()
        self._save_csv(self._speed_data, "speed")
        self._pc_save.set_progress(60)
        QApplication.processEvents()
        self._log(f"Speed data saved  ({len(self._speed_data):,} points)", MUTED)

        # Return motor to 0° before completing.
        # Safety flag may have tripped when ctrlType switched from SPEED→NONE
        # with theta1 outside ±360° (old limit). With expanded ±3600° limits
        # this won't happen, but send 'r' defensively. MJT trajectory duration
        # scales at 25 ms/deg, so allow 30 s to cover up to 1200° accumulated.
        self._phase = Phase.BETWEEN
        self._lbl_proc.setText("Speed Test — Returning to Home (0°)")
        self._lbl_status.setText("Moving to 0°…")
        self._log("Returning motor to 0° after speed test…", BLUE_MID)

        QTimer.singleShot(300,   lambda: self._send("r"))              # clear safety
        QTimer.singleShot(700,   lambda: self._send("p"))              # POSITION → 0°
        QTimer.singleShot(30700, lambda: self._send("n"))              # stop
        QTimer.singleShot(31100, self._finish_speed_test)

    def _finish_speed_test(self):
        if self._phase != Phase.BETWEEN:
            return
        self._pc_save.set_progress(100)
        QApplication.processEvents()
        self._log("Motor at home — speed test complete.", GREEN)
        self._phase = Phase.COMPLETE
        self._w_active.setVisible(False)
        self._w_complete.setVisible(True)

    def _on_random_done(self):
        for i in range(3, 6): self._wf[i].set_state(WorkflowStep.DONE)
        self._wf[6].set_state(WorkflowStep.ACTIVE)
        self._pc_rand.set_progress(100)
        self._log("Random calibration complete — saving CSV…", GREEN)
        self._phase = Phase.BETWEEN
        self._send("n")

        self._pc_save.set_progress(20)
        QApplication.processEvents()
        self._save_csv(self._rand_data, "random")
        self._pc_save.set_progress(50)
        QApplication.processEvents()

        self._wf[6].set_state(WorkflowStep.DONE)
        self._wf[7].set_state(WorkflowStep.ACTIVE)
        self._lbl_proc.setText("Returning to Home Position")
        self._lbl_status.setText("Moving to 0°…")
        self._log("Returning motor to 0° before incremental sweep…", BLUE_MID)

        # Clear safety and go to 0° via MJT (slow, controlled).
        # TGT_DURATION_MS=2s in firmware; allow 6s total for travel + settling
        # before starting incremental — prevents ESCON trip on fast 300°→0° move.
        QTimer.singleShot(300,  lambda: self._send("r"))   # clear safety flag
        QTimer.singleShot(700,  lambda: self._send("p"))   # POSITION → 0° (MJT)
        QTimer.singleShot(6700, lambda: self._send("n"))   # stop POSITION mode
        QTimer.singleShot(7100, self._start_incremental)   # now safe to start '2'

    def _start_incremental(self):
        if self._phase != Phase.BETWEEN:
            return
        self._phase = Phase.INCREMENTAL
        self._wf[7].set_state(WorkflowStep.DONE)
        self._wf[8].set_state(WorkflowStep.ACTIVE)
        self._lbl_proc.setText("Incremental Calibration  0° → 350°")
        self._lbl_status.setText("Running…")
        self._log("Incremental calibration started", BLUE_MID)
        self._send("2")

    def _on_incremental_done(self):
        for i in range(9, 12): self._wf[i].set_state(WorkflowStep.DONE)
        self._wf[11].set_state(WorkflowStep.ACTIVE)
        self._pc_inc.set_progress(100)
        self._log("Incremental sweep complete — saving CSV…", GREEN)
        self._send("n")

        self._pc_save.set_progress(70)
        QApplication.processEvents()
        self._save_csv(self._inc_data, "incremental")
        self._pc_save.set_progress(100)
        QApplication.processEvents()
        self._wf[11].set_state(WorkflowStep.DONE)
        self._wf[12].set_state(WorkflowStep.DONE)
        self._log("Calibration completed successfully!", GREEN)
        self._phase = Phase.COMPLETE
        self._w_active.setVisible(False)
        self._w_complete.setVisible(True)

    # ── CSV ───────────────────────────────────────────────────────────────────

    def _save_csv(self, data: List[dict], tag: str):
        os.makedirs("calibration_data", exist_ok=True)
        ts   = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        path = os.path.join("calibration_data", f"{tag}_{ts}.csv")
        try:
            with open(path, "w", newline="", encoding="utf-8") as f:
                w = csv.writer(f)
                w.writerow(CSV_HEADER)
                for d in data:
                    w.writerow([
                        d["pkt"], d["time_ms"], d["mode"], d["auto"],
                        f"{d['enc1']:.3f}", f"{d['enc2']:.3f}", f"{d['as5600']:.3f}",
                        f"{d['target']:.3f}", f"{d['desired']:.3f}",
                        f"{d['pwm']:.1f}", f"{d['err']:.3f}", f"{d['omega']:.3f}",
                        d.get("speed_cmd", 0),
                        f"{d['enc2']-d['enc1']:.3f}", f"{d['as5600']-d['enc1']:.3f}",
                    ])
            self._log(f"Saved → {path}", MUTED)
        except Exception as e:
            self._log(f"CSV error: {e}", RED)

    def _export_csv(self):
        QMessageBox.information(self, "CSV Export",
            "Calibration data was saved automatically to:\n\n  calibration_data/")

    def _view_report(self):
        dlg = ReportDialog(self._rand_data, self._inc_data, self._speed_data, parent=self)
        dlg.exec_()

    def _run_again(self):
        self._phase = Phase.IDLE
        self._w_complete.setVisible(False)
        self._w_idle.setVisible(True)
        for s in self._wf: s.set_state(WorkflowStep.PENDING)
        self._pc_rand.set_progress(0)
        self._pc_inc.set_progress(0)
        self._pc_speed.set_progress(0)
        self._pc_save.set_progress(0)

    # ── Connection ────────────────────────────────────────────────────────────

    def _refresh_ports(self):
        self._port_combo.clear()
        for p in sorted(serial.tools.list_ports.comports(), key=lambda x: x.device):
            self._port_combo.addItem(f"{p.device}  {p.description}", userData=p.device)
        if self._port_combo.count() == 0:
            self._port_combo.addItem("(no ports)", userData="")

    def _toggle_connection(self, checked: bool):
        if checked:
            port = self._port_combo.currentData()
            if not port:
                self._btn_connect.setChecked(False); return
            self._worker = SerialWorker(port)
            self._worker.data_received.connect(self._on_data)
            self._worker.status_msg.connect(lambda m: self.statusBar().showMessage(m, 4000))
            self._worker.connection_failed.connect(self._on_fail)
            self._worker.start()
            self._btn_connect.setText("Disconnect")
            self._hb_timer.start(HB_TIMER_MS)
        else:
            self._disconnect()

    def _on_fail(self, msg: str):
        self._hb_timer.stop(); self._worker = None
        self._connected = False
        self._btn_connect.setText("Connect"); self._btn_connect.setChecked(False)
        QMessageBox.critical(self, "Connection Failed", msg)

    def _disconnect(self):
        self._hb_timer.stop()
        if self._worker: self._worker.stop(); self._worker = None
        self._connected = False
        self._btn_connect.setText("Connect"); self._btn_connect.setChecked(False)
        self._log("Disconnected", MUTED)

    def _send(self, cmd: str):
        if self._worker: self._worker.send_cmd(cmd)

    # ── Data slot ─────────────────────────────────────────────────────────────

    def _on_data(self, d: dict):
        if not self._connected:
            self._connected = True
            self._log("Device connected", GREEN)

        self._last_data = d
        self._recv_times.append(time.monotonic())
        self._samples  += 1
        self._errors.append(d["err"])
        e2 = d["enc2"]   - d["enc1"]
        e3 = d["as5600"] - d["enc1"]
        self._enc2_errs.append(e2)
        self._enc3_errs.append(e3)
        self._omegas.append(d["omega"])

        # plot buffers
        t_s = d["time_ms"] / 1000.0
        self._pt.append(t_s)
        self._penc1.append(d["enc1"])
        self._penc2.append(d["enc2"])
        self._penc3.append(d["as5600"])

        cur = d["auto"]

        if self._phase == Phase.RANDOM and cur == AUTO_RANDOM:
            self._rand_data.append(d)
            self._wf[3].set_state(WorkflowStep.ACTIVE)
            self._wf[4].set_state(WorkflowStep.ACTIVE)

        elif self._phase == Phase.INCREMENTAL and cur == AUTO_INCREMENT:
            self._inc_data.append(d)
            self._wf[9].set_state(WorkflowStep.ACTIVE)

        elif self._phase == Phase.SPEED and cur == AUTO_SPEED:
            self._speed_data.append(d)

        if self._phase == Phase.RANDOM:
            if self._prev_auto == AUTO_RANDOM and cur == AUTO_NONE:
                QTimer.singleShot(0, self._on_random_done)
        elif self._phase == Phase.INCREMENTAL:
            if self._prev_auto == AUTO_INCREMENT and cur == AUTO_NONE:
                QTimer.singleShot(0, self._on_incremental_done)
        elif self._phase == Phase.SPEED:
            if self._prev_auto == AUTO_SPEED and cur == AUTO_NONE:
                QTimer.singleShot(0, self._on_speed_done)

        self._prev_auto = cur

    # ── UI tick ───────────────────────────────────────────────────────────────

    def _ui_tick(self):
        d = self._last_data
        if d is None:
            return

        self._ec1.update_value(d["enc1"])
        self._ec2.update_value(d["enc2"])
        self._ec3.update_value(d["as5600"])

        MODE_NAMES = {0: "NONE", 1: "POSITION", 2: "SPEED"}
        AUTO_NAMES = {0: "—", 1: "RANDOM (auto)", 2: "INCREMENT (auto)", 3: "SPEED TEST (auto)"}
        self._r_mode.set_value(MODE_NAMES.get(d["mode"], str(d["mode"])))
        self._r_auto.set_value(AUTO_NAMES.get(d["auto"], str(d["auto"])))

        rpm = d["omega"] / 6.0
        self._r_pos.set_value(f"{d['enc1']:+.3f}°")
        self._r_target.set_value(f"{d['target']:+.1f}°")
        self._r_rpm.set_value(f"{rpm:+.1f}")
        self._r_pwm.set_value(f"{d['pwm']:.0f}")
        self._r_err.set_value(f"{d['err']:+.3f}°")
        self._r_err_tgt.set_value(f"{d['target'] - d['enc1']:+.3f}°")

        # session info (right panel)
        self._r_samp.set_value(f"{self._samples:,}")
        self._r_rand_s.set_value(f"{len(self._rand_data):,}")
        self._r_inc_s.set_value(f"{len(self._inc_data):,}")
        self._r_spd_s.set_value(f"{len(self._speed_data):,}")

        if self._w_active.isVisible():
            if self._phase == Phase.SPEED:
                elapsed   = time.monotonic() - self._speed_start
                remaining = max(0.0, SPEED_TEST_DURATION_S - elapsed)
                frac      = elapsed / SPEED_TEST_DURATION_S
                self._circ.set_progress(1.0 - frac,
                    f"{int(remaining)} s",
                    f"{int(elapsed)} / {SPEED_TEST_DURATION_S} sec")
                pct = min(100, int(frac * 100))
                self._pc_speed.set_progress(pct)
                self._lbl_status.setText(f"Running…  {pct}%")

            elif self._phase == Phase.RANDOM:
                elapsed   = time.monotonic() - self._rand_start
                remaining = max(0.0, RANDOM_DURATION_S - elapsed)
                frac      = elapsed / RANDOM_DURATION_S
                self._circ.set_progress(1.0 - frac,
                    f"{int(remaining)} s",
                    f"{int(elapsed)} / {RANDOM_DURATION_S} sec")
                pct = min(100, int(frac * 100))
                self._pc_rand.set_progress(pct)
                self._lbl_status.setText(f"Running…  {pct}%")

            elif self._phase == Phase.INCREMENTAL:
                frac = min(1.0, d["target"] / INCREMENTAL_MAX_DEG)
                remaining_steps = INCREMENTAL_STEPS - int(d["target"] / INCREMENTAL_STEP)
                self._circ.set_progress(1.0 - frac,
                    f"{remaining_steps}",
                    "steps left")
                pct = min(100, int(frac * 100))
                self._pc_inc.set_progress(pct)
                self._lbl_status.setText(f"Sweeping…  {pct}%")

        # ── encoder angle graph ───────────────────────────────────────────────
        if self._pt:
            t   = np.array(self._pt)
            t_max = t[-1]; t_min = t_max - 30.0
            self._c_enc1.setData(t, np.array(self._penc1))
            self._c_enc2.setData(t, np.array(self._penc2))
            self._c_enc3.setData(t, np.array(self._penc3))
            self._pw1.setXRange(t_min, t_max, padding=0)

        # ── live encoder error bars ───────────────────────────────────────────
        if self._enc2_errs:
            e2 = self._enc2_errs[-1]
            e3 = self._enc3_errs[-1] if self._enc3_errs else 0.0
            MAX_ERR = 5.0   # scale: bar full at 5°
            self._v_err2.setText(f"{e2:+.3f}°")
            self._v_err3.setText(f"{e3:+.3f}°")
            self._b_err2.setValue(int(min(abs(e2) / MAX_ERR * 1000, 1000)))
            self._b_err3.setValue(int(min(abs(e3) / MAX_ERR * 1000, 1000)))

    def _tick_hz(self):
        now = time.monotonic(); cutoff = now - 1.0
        hz  = sum(1 for t in self._recv_times if t >= cutoff)

        def chip_style(color: str) -> str:
            return (f"color:{color};background:rgba(255,255,255,0.15);"
                    f"border:1px solid rgba(255,255,255,0.35);border-radius:10px;"
                    f"padding:2px 10px;font-size:11px;font-weight:600;")

        off = ("color:rgba(255,255,255,0.45);background:rgba(255,255,255,0.08);"
               "border:1px solid rgba(255,255,255,0.18);border-radius:10px;"
               "padding:2px 10px;font-size:11px;font-weight:600;")

        if self._connected:
            self._chip_dev.setText("● Device Connected")
            self._chip_dev.setStyleSheet(chip_style("#69F0AE"))
            d = self._last_data
            if d:
                mot_col = "#69F0AE" if d["mode"] != 0 else "rgba(255,255,255,0.55)"
                self._chip_mot.setText("● Motor Active" if d["mode"] != 0 else "● Motor Idle")
                self._chip_mot.setStyleSheet(chip_style(mot_col))
                self._chip_enc.setText("● Encoders OK")
                self._chip_enc.setStyleSheet(chip_style("#69F0AE"))
            hz_col = "#69F0AE" if hz >= 80 else "#FFD740" if hz >= 40 else "#FF5252"
            self._chip_hz.setText(f"● {hz} Hz")
            self._chip_hz.setStyleSheet(chip_style(hz_col))
        else:
            for c, t in [(self._chip_dev, "● Device"),
                         (self._chip_mot, "● Motor"),
                         (self._chip_enc, "● Encoders"),
                         (self._chip_hz,  "● 0 Hz")]:
                c.setText(t); c.setStyleSheet(off)

    def closeEvent(self, event):
        self._disconnect(); event.accept()


# ── Entry point ───────────────────────────────────────────────────────────────

def main():
    app = QApplication(sys.argv)
    app.setStyle("Fusion")
    app.setFont(QFont("Segoe UI", 9))

    pal = QPalette()
    pal.setColor(QPalette.Window,          QColor(BG))
    pal.setColor(QPalette.WindowText,      QColor(TEXT))
    pal.setColor(QPalette.Base,            QColor(CARD))
    pal.setColor(QPalette.AlternateBase,   QColor("#EEF0F8"))
    pal.setColor(QPalette.Text,            QColor(TEXT))
    pal.setColor(QPalette.Button,          QColor(CARD))
    pal.setColor(QPalette.ButtonText,      QColor(TEXT))
    pal.setColor(QPalette.Highlight,       QColor(BLUE))
    pal.setColor(QPalette.HighlightedText, QColor("white"))
    app.setPalette(pal)

    app.setStyleSheet(f"""
        QMainWindow, QWidget {{ background:{BG}; }}
        QToolTip {{ color:{TEXT};background:{CARD};border:1px solid {BORDER};padding:4px; }}
        QStatusBar {{ background:{CARD};color:{MUTED};border-top:1px solid {BORDER}; }}
        QScrollBar:vertical {{ background:{DIV};width:7px;border:none; }}
        QScrollBar::handle:vertical {{ background:{BORDER};border-radius:3px; }}
        QComboBox QAbstractItemView {{ background:{CARD};color:{TEXT};border:1px solid {BORDER};selection-background-color:{BLUE};selection-color:white; }}
    """)

    win = MainWindow()
    win.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
