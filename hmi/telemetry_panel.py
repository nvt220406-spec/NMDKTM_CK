"""Right column: robot status card (KPIs) + real-time plots card (PyQtGraph)."""
from __future__ import annotations

from collections import deque

import numpy as np
import pyqtgraph as pg
from PySide6.QtCore import Qt
from PySide6.QtWidgets import (QButtonGroup, QFrame, QGridLayout, QHBoxLayout, QLabel, QPushButton,
                               QSizePolicy, QVBoxLayout, QWidget)

import theme
from floodfill import compress_path
from protocol import (FLAG_FAST_READY, FLAG_SAVED_MAP, HEADING_NAMES, MODE_NAMES, PHASE_NAMES,
                      MapState, Telemetry)
from theme import rgba

WINDOW = 200     # samples in the sliding window (200 x 50 ms = 10 s)

IR_NAMES = ["IR1 L", "IR2 FL", "IR3 F", "IR4 FR", "IR5 R"]
IR_COLORS = [theme.ORANGE, theme.VIOLET_HI, theme.AMBER, theme.CYAN, theme.PINK]
PWM_COLORS = {"L": theme.ORANGE, "R": theme.VIOLET}
MODE_COLORS = {"IDLE": theme.MUTED, "EXPLORE": theme.VIOLET_HI, "DONE": theme.GREEN,
               "FAST RUN": theme.ORANGE, "TEST": theme.CYAN, "GOTO": theme.PINK}
HEADING_ARROWS = {"N": "↑", "E": "→", "S": "↓", "W": "←"}

pg.setConfigOptions(antialias=True, background=None, foreground=theme.MUTED)
LEGEND_BRUSH = pg.mkBrush(22, 23, 34, 200)


class InfoCard(QFrame):
    """Status card in the style of the reference "Hello" card: greeting, mode pill,
    4 big KPIs with an orange tick, then the smaller fields and the path."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setObjectName("card")
        self.setSizePolicy(QSizePolicy.Policy.Preferred, QSizePolicy.Policy.Fixed)   # plots shrink, not the card
        lay = QVBoxLayout(self)
        lay.setContentsMargins(18, 16, 18, 16)
        lay.setSpacing(12)

        head = QHBoxLayout()
        names = QVBoxLayout()
        names.setSpacing(0)
        hello = QLabel("Xin chào,")
        hello.setObjectName("hello")
        name = QLabel("Micromouse")
        name.setObjectName("helloName")
        names.addWidget(hello)
        names.addWidget(name)
        head.addLayout(names)
        head.addStretch(1)
        right = QVBoxLayout()
        right.setSpacing(4)
        self.mode = QLabel("NO DATA")
        self.mode.setObjectName("modePill")
        self.mode.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.mode.setMinimumWidth(96)
        self.link = QLabel("robot: —")
        self.link.setObjectName("muted")
        self.link.setAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
        right.addWidget(self.mode, 0, Qt.AlignmentFlag.AlignRight)
        right.addWidget(self.link)
        head.addLayout(right)
        lay.addLayout(head)
        self.set_mode("—")
        self.mode.setText("NO DATA")

        self._vals: dict[str, QLabel] = {}
        # ---- 4 big numbers
        kpis = QFrame()
        kpis.setObjectName("tile")
        kl = QHBoxLayout(kpis)
        kl.setContentsMargins(14, 10, 14, 10)
        kl.setSpacing(10)
        for n, (key, title) in enumerate((("cell", "Ô (cx, cy)"), ("heading", "Hướng"),
                                          ("d", "Quãng đường d"), ("yaw", "Yaw"))):
            col = QVBoxLayout()
            col.setSpacing(4)
            t = QLabel(title)
            t.setObjectName("key")
            row = QHBoxLayout()
            row.setSpacing(7)
            tick = QFrame()
            tick.setObjectName("kpiBar")
            tick.setFixedHeight(20)
            v = QLabel("—")
            v.setObjectName("kpi")
            v.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
            row.addWidget(tick)
            row.addWidget(v, 1)
            col.addWidget(t)
            col.addLayout(row)
            kl.addLayout(col, 1)
            self._vals[key] = v
        lay.addWidget(kpis)

        # ---- smaller fields
        grid = QGridLayout()
        grid.setHorizontalSpacing(14)
        grid.setVerticalSpacing(6)
        for n, (key, title) in enumerate((("enc", "Encoder tổng L/R"), ("flags", "Map / Path"),
                                          ("phase", "Pha"), ("pwm", "PWM L / R"))):
            r, c = n // 2, (n % 2) * 2
            t = QLabel(title)
            t.setObjectName("key")
            v = QLabel("—")
            v.setObjectName("value")
            v.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
            grid.addWidget(t, r, c)
            grid.addWidget(v, r, c + 1)
            self._vals[key] = v
        t = QLabel("Path")
        t.setObjectName("key")
        self.path = QLabel("—")
        self.path.setObjectName("pathValue")
        self.path.setWordWrap(True)
        self.path.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        grid.addWidget(t, 2, 0, Qt.AlignmentFlag.AlignTop)
        grid.addWidget(self.path, 2, 1, 1, 3)
        grid.setColumnStretch(1, 1)
        grid.setColumnStretch(3, 1)
        lay.addLayout(grid)

    def set(self, key: str, text: str):
        self._vals[key].setText(text)

    def set_mode(self, name: str):
        if name == self.mode.text():
            return                      # called at 20 Hz: restyle only on change
        col = MODE_COLORS.get(name, theme.MUTED)
        self.mode.setText(name)
        self.mode.setStyleSheet(f"background:{rgba(col, 40)}; color:{col}; border:1px solid {rgba(col, 150)};")


class TelemetryPanel(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        lay = QVBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(14)

        self.card = InfoCard()
        lay.addWidget(self.card)

        plots = QFrame()
        plots.setObjectName("card")
        pl = QVBoxLayout(plots)
        pl.setContentsMargins(16, 14, 16, 12)
        pl.setSpacing(8)
        lay.addWidget(plots, 1)

        # ---- header: title + segmented control (IR unit)
        head = QHBoxLayout()
        title = QLabel("Đồ thị thời gian thực")
        title.setObjectName("cardTitle")
        head.addWidget(title)
        head.addStretch(1)
        seg = QFrame()
        seg.setObjectName("segBox")
        sl = QHBoxLayout(seg)
        sl.setContentsMargins(3, 3, 3, 3)
        sl.setSpacing(2)
        self.ir_unit = QButtonGroup(self)
        for k, (text, tip) in enumerate((("IR mm", "mm: bảng getDistance() trong adc.h (-1 = ngoài bảng, không vẽ)"),
                                         ("IR raw ADC", "raw: giá trị analogRead 0..4095 (ngưỡng trong config.h là raw)"))):
            b = QPushButton(text)
            b.setObjectName("seg")
            b.setCheckable(True)
            b.setChecked(k == 0)
            b.setToolTip(tip)
            b.setCursor(Qt.CursorShape.PointingHandCursor)
            b.setFocusPolicy(Qt.FocusPolicy.NoFocus)
            self.ir_unit.addButton(b, k)
            sl.addWidget(b)
        self.ir_unit.idToggled.connect(lambda _id, on: on and self._unit_changed(_id))
        head.addWidget(seg)
        pl.addLayout(head)

        # ---- IR plot
        t1 = QLabel("Cảm biến IR")
        t1.setObjectName("sectionTitle")
        pl.addWidget(t1)
        self.ir_plot = pg.PlotWidget()
        self._style_plot(self.ir_plot, "mm")
        self.ir_plot.addLegend(offset=(6, 4), colCount=5, labelTextSize="8pt", brush=LEGEND_BRUSH)
        self.ir_curves = [self.ir_plot.plot(name=n, pen=pg.mkPen(c, width=1.8), connect="finite")
                          for n, c in zip(IR_NAMES, IR_COLORS)]
        pl.addWidget(self.ir_plot, 3)

        # ---- PWM plot (soft fill down to 0, like the glowing bars of the reference)
        t2 = QLabel("PWM bánh trái / phải")
        t2.setObjectName("sectionTitle")
        pl.addWidget(t2)
        self.pwm_plot = pg.PlotWidget()
        self._style_plot(self.pwm_plot, "PWM")
        self.pwm_plot.setYRange(-255, 255, padding=0.02)
        legend = self.pwm_plot.addLegend(offset=(6, 4), colCount=2, labelTextSize="8pt", brush=LEGEND_BRUSH)
        self.pwm_plot.addItem(pg.InfiniteLine(0, angle=0, pen=pg.mkPen((255, 255, 255, 40), width=1)))
        self.pwm_curves = {}
        for k, c in PWM_COLORS.items():
            fill = pg.mkColor(c)
            fill.setAlpha(38)
            self.pwm_curves[k] = self.pwm_plot.plot(pen=pg.mkPen(c, width=1.8), fillLevel=0, brush=fill)
            legend.addItem(pg.PlotDataItem(pen=pg.mkPen(c, width=1.8)), f"PWM {k}")   # line swatch, no fill
        pl.addWidget(self.pwm_plot, 2)

        self.clear()

    @staticmethod
    def _style_plot(w: pg.PlotWidget, ylabel: str):
        w.setMinimumHeight(100)
        w.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        w.setBackground(None)
        w.setStyleSheet("background: transparent; border: none;")
        w.showGrid(x=True, y=True, alpha=0.08)
        w.setMenuEnabled(False)
        w.setMouseEnabled(x=False, y=True)
        w.setXRange(-(WINDOW - 1), 0, padding=0.01)
        for side in ("left", "bottom"):
            ax = w.getAxis(side)
            ax.setPen(pg.mkPen((255, 255, 255, 30)))
            ax.setTextPen(pg.mkPen(theme.MUTED))
        w.setLabel("left", ylabel)
        w.setLabel("bottom", "mẫu (mới nhất = 0)")

    # ------------------------------------------------------------------ data
    def clear(self):
        self.ir_mm = [deque(maxlen=WINDOW) for _ in range(5)]
        self.ir_raw = [deque(maxlen=WINDOW) for _ in range(5)]
        self.pwm_l = deque(maxlen=WINDOW)
        self.pwm_r = deque(maxlen=WINDOW)
        self._dirty = True

    def add_sample(self, t: Telemetry):
        for i in range(5):
            self.ir_mm[i].append(t.ir_mm[i] if t.ir_mm[i] >= 0 else np.nan)
            self.ir_raw[i].append(t.ir_raw[i])
        self.pwm_l.append(t.pwm_l)
        self.pwm_r.append(t.pwm_r)
        self.card.set("d", f"{t.d_mm / 10:.1f} cm")
        self.card.set("yaw", f"{t.yaw_cdeg / 100:+.1f}°")
        self.card.set("phase", PHASE_NAMES.get(t.phase, str(t.phase)))
        self.card.set("pwm", f"{t.pwm_l:+d} / {t.pwm_r:+d}")
        self.card.set_mode(MODE_NAMES.get(t.mode, f"?{t.mode}"))
        self._dirty = True

    def update_state(self, m: MapState):
        self.card.set_mode(MODE_NAMES.get(m.mode, f"?{m.mode}"))
        self.card.set("cell", f"({m.cx}, {m.cy})")
        hn = HEADING_NAMES[m.heading]
        self.card.set("heading", f"{HEADING_ARROWS[hn]}  {hn}")
        self.card.set("enc", f"{m.enc_l} / {m.enc_r}")
        flags = []
        flags.append("map flash ✓" if m.flags & FLAG_SAVED_MAP else "map flash ✗")
        flags.append("fast ✓" if m.flags & FLAG_FAST_READY else "fast ✗")
        self.card.set("flags", "  ".join(flags))

    def set_path(self, path: str):
        if not path:
            self.card.path.setText("—")
            return
        self.card.path.setText(f"{compress_path(path)}   ({len(path)} lệnh)")

    def set_link_age(self, age_s: float | None):
        if age_s is None:
            self.card.link.setText("robot: —")
        elif age_s < 1.0:
            self.card.link.setText("robot: ● live")
        else:
            self.card.link.setText(f"robot: {age_s:.0f} s trước")

    def _unit_changed(self, _i):
        raw = self.ir_unit.checkedId() == 1
        self.ir_plot.setLabel("left", "raw" if raw else "mm")
        self._dirty = True

    def refresh(self) -> bool:
        """Redraw plots if new data arrived. Returns True when something was drawn."""
        if not self._dirty:
            return False
        self._dirty = False
        raw = self.ir_unit.checkedId() == 1
        src = self.ir_raw if raw else self.ir_mm
        for curve, buf in zip(self.ir_curves, src):
            y = np.fromiter(buf, dtype=float, count=len(buf))
            if not np.isfinite(y).any():       # sensor out of range the whole window
                curve.setData([], [])
                continue
            curve.setData(np.arange(-len(y) + 1, 1), y)
        for key, buf in (("L", self.pwm_l), ("R", self.pwm_r)):
            y = np.fromiter(buf, dtype=float, count=len(buf))
            self.pwm_curves[key].setData(np.arange(-len(y) + 1, 1), y)
        return True
