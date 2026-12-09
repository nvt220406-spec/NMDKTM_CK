"""Micromouse HMI - Mouse MAKER 2026.

    python main.py                 # normal
    python main.py --demo          # demo robot, no ESP32 needed
    python main.py --port ttyUSB0  # connect at start (921600 baud by default)
"""
from __future__ import annotations

import argparse
import html
import json
import random
import sys
import time
from datetime import datetime
from pathlib import Path

from PySide6.QtCore import QSize, Qt, QTimer
from PySide6.QtGui import QKeySequence, QShortcut, QTextCursor
from PySide6.QtWidgets import (QApplication, QCheckBox, QComboBox, QFileDialog, QFrame,
                               QHBoxLayout, QLabel, QMainWindow, QMessageBox, QPlainTextEdit,
                               QPushButton, QSplitter, QTabWidget, QToolButton, QVBoxLayout, QWidget)

import theme
from floodfill import compress_path, goto_plan, path_to_cells
from live_pose import LivePose, SmoothPose
from maze_widget import MazeWidget
from mock_robot import TICK_MS, DemoRobot
from protocol import (ACK_ABORTED, ACK_ALREADY_THERE, ACK_BAD_TARGET, ACK_BUSY, ACK_CANCELLED,
                      ACK_DONE, ACK_FAILED, ACK_FINAL, ACK_NO_MAP, ACK_NO_POSE, ACK_STARTED,
                      ACK_STOPPED, ACK_UNREACHABLE, ACK_WAIT_HAND, CMD_GOTO, CMD_STOP,
                      FLAG_BACK_START, FLAG_POSE_VALID, GOTO_FROM_START, MODE_DONE, MODE_EXPLORE,
                      MODE_FAST_RUN, MODE_GOTO, MODE_NAMES, RUN_MODES, CmdAck, GatewayInfo,
                      LogText, MapState, PathAssembler, PathChunk, Telemetry, build_command)
from serial_manager import SerialManager, list_ports
from telemetry_panel import TelemetryPanel
from theme import AMBER, GREEN, MUTED, ORANGE_HI, PINK, RED, VIOLET_HI, rgba

HMI_DIR = Path(__file__).resolve().parent
ROBOT_LOG = HMI_DIR.parent / "logs" / "robot.log"
MAPS_DIR = HMI_DIR / "maps"
BAUDS = ["115200", "230400", "460800", "921600", "1000000", "2000000"]
FAST_START_HEADING = 1       # EAST (config.h)
CMD_RETRY_S = 0.3            # resend a command with no answer after this ...
CMD_TRIES = 6                # ... up to this many sends in all

# Robot answers to a GOTO / STOP: (event text, colour)
ACK_TEXT = {
    ACK_WAIT_HAND: ("Robot đã nhận lệnh. Đưa tay che IR_2 hoặc IR_4 để xuất phát (nút 1 = huỷ).", "warn"),
    ACK_STARTED: ("Robot bắt đầu chạy tới ô {t}.", "link"),
    ACK_DONE: ("Đã tới ô {t}. Bản đồ mới đã lưu vào flash.", "ok"),
    ACK_CANCELLED: ("Huỷ trước khi chạy (nút 1 / DỪNG / gyro chưa sẵn sàng).", "warn"),
    ACK_ABORTED: ("Đã dừng giữa đường (nút 1 / DỪNG). Vị trí robot không còn chắc chắn.", "warn"),
    ACK_UNREACHABLE: ("Không có đường tới ô {t}: tường chặn hết.", "err"),
    ACK_BUSY: ("Robot đang bận (đang chạy hoặc đang ở chế độ khác). Chờ nó về IDLE/DONE.", "err"),
    ACK_BAD_TARGET: ("Ô đích không hợp lệ.", "err"),
    ACK_NO_POSE: ("Robot không chắc nó đang ở đâu. Đặt robot về ô xuất phát và chọn \"Từ ô xuất phát\".", "err"),
    ACK_NO_MAP: ("Robot chưa có bản đồ: chạy explore trước.", "err"),
    ACK_ALREADY_THERE: ("Robot đang ở đúng ô {t} rồi.", "info"),
    ACK_STOPPED: ("Robot đã nhận lệnh DỪNG.", "warn"),
    ACK_FAILED: ("Một đoạn chạy không hoàn thành (timeout hoặc gặp tường lạ). Robot đã dừng.", "err"),
}

EVENT_COLORS = {"info": MUTED, "ok": GREEN, "warn": AMBER, "err": RED,
                "path": VIOLET_HI, "link": ORANGE_HI}


def card(margins=(16, 14, 16, 14), spacing=10, horizontal=False):
    """Glass card (QFrame#card) and its layout."""
    f = QFrame()
    f.setObjectName("card")
    lay = QHBoxLayout(f) if horizontal else QVBoxLayout(f)
    lay.setContentsMargins(*margins)
    lay.setSpacing(spacing)
    return f, lay


def side_button(name: str, tip: str, checkable: bool = False) -> QToolButton:
    b = QToolButton()
    b.setObjectName("side")
    b.setIcon(theme.icon(name, theme.TEXT))
    b.setIconSize(QSize(20, 20))
    b.setFixedSize(40, 40)
    b.setToolTip(tip)
    b.setCheckable(checkable)
    b.setCursor(Qt.CursorShape.PointingHandCursor)
    b.setFocusPolicy(Qt.FocusPolicy.NoFocus)
    return b


class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Micromouse HMI  ·  Mouse MAKER 2026")
        self.resize(1440, 900)
        self.setMinimumSize(1280, 720)

        self.serial = SerialManager(self)
        self.serial.packetReceived.connect(self.on_packet)
        self.serial.connectionChanged.connect(self.on_connection_changed)
        self.serial.errorText.connect(lambda t: self.log_event(t, "err"))

        self.demo: DemoRobot | None = None
        self.assembler = PathAssembler()
        self.live = LivePose()          # real-time pose from telemetry (d, yaw)
        self.smooth = SmoothPose()
        self.last_mode: int | None = None
        self.last_robot_t: float | None = None
        self.last_gw_t: float | None = None
        self.gw_mac = ""
        self.robot_log_file = None
        self._crc_logged = 0
        self._crc_log_t = 0.0
        self._frames = 0
        self._fps_t0 = time.monotonic()
        self.fps = 0.0
        # goto a picked cell
        self.goto_target: tuple[int, int] | None = None
        self.goto_cells: list = []
        self.goto_known = 0
        self.goto_state: str | None = None       # None, "sent", "wait_hand", "running"
        self.goto_running_target: tuple[int, int] | None = None
        self.last_map: MapState | None = None
        self.cmd_seq = random.randint(1, 0xFFFF)  # never the same as a previous HMI session
        self.pending: dict[int, dict] = {}        # cmd_seq -> resend state
        self._last_path: tuple | None = None

        central = theme.Backdrop()
        root = QHBoxLayout(central)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(0)
        root.addWidget(self._build_sidebar())

        page = QVBoxLayout()
        page.setContentsMargins(18, 10, 18, 16)
        page.setSpacing(10)
        page.addWidget(self._build_toolbar())
        page.addLayout(self._build_title_row())

        # 62 : 38 columns. Left: maze card over the log card. Right: KPI card over the chart card.
        hsplit = QSplitter(Qt.Orientation.Horizontal)
        hsplit.setHandleWidth(14)
        left = QSplitter(Qt.Orientation.Vertical)
        left.setHandleWidth(12)
        left.addWidget(self._build_maze_panel())
        left.addWidget(self._build_logs())
        left.setStretchFactor(0, 5)
        left.setStretchFactor(1, 1)
        left.setSizes([660, 180])
        hsplit.addWidget(left)
        self.panel = TelemetryPanel()
        self.panel.setMinimumWidth(420)
        hsplit.addWidget(self.panel)
        hsplit.setStretchFactor(0, 62)
        hsplit.setStretchFactor(1, 38)
        hsplit.setSizes([840, 515])
        page.addWidget(hsplit, 1)
        root.addLayout(page, 1)
        self.setCentralWidget(central)

        self.ui_timer = QTimer(self)            # ~30 FPS plot refresh
        self.ui_timer.timeout.connect(self._ui_tick)
        self.ui_timer.start(33)
        self.stats_timer = QTimer(self)
        self.stats_timer.timeout.connect(self._stats_tick)
        self.stats_timer.start(500)
        self.demo_timer = QTimer(self)
        self.demo_timer.timeout.connect(self._demo_tick)
        self.demo_timer.setInterval(TICK_MS)
        self.cmd_timer = QTimer(self)
        self.cmd_timer.timeout.connect(self._cmd_tick)
        self.cmd_timer.start(50)
        QShortcut(QKeySequence(Qt.Key.Key_Escape), self, activated=lambda: self.pick_btn.setChecked(False))

        self.refresh_ports()
        self._set_lamp("off")
        self.log_event("HMI sẵn sàng. Chọn cổng gateway rồi bấm Kết nối, hoặc bật Demo.", "info")

    # ================================================================== UI build
    def _build_sidebar(self) -> QWidget:
        bar = QFrame()
        bar.setObjectName("sidebar")
        bar.setFixedWidth(60)
        lay = QVBoxLayout(bar)
        lay.setContentsMargins(10, 14, 10, 14)
        lay.setSpacing(8)
        logo = QLabel()
        logo.setPixmap(theme.icon("logo", size=30).pixmap(30, 30))
        logo.setAlignment(Qt.AlignmentFlag.AlignCenter)
        logo.setFixedHeight(40)
        logo.setToolTip("Micromouse HMI · Mouse MAKER 2026")
        lay.addWidget(logo)
        sep = QFrame()
        sep.setObjectName("sideSep")
        lay.addWidget(sep)

        self.demo_btn = side_button("play", "Demo: robot giả lập tạo khung byte giống gateway thật (có cả nhiễu "
                                            "CRC),\nđi qua đúng bộ parser như khi cắm ESP32", checkable=True)
        self.demo_btn.clicked.connect(self.toggle_demo)
        self.reset_btn = side_button("reset", "Reset Map: xoá bản đồ, vệt đi, path và đồ thị trên HMI\n"
                                              "(không ảnh hưởng robot)")
        self.reset_btn.clicked.connect(self.reset_map)
        self.save_btn = side_button("save", "Lưu map ra file JSON")
        self.save_btn.clicked.connect(self.save_map)
        self.load_btn = side_button("load", "Tải map từ file JSON")
        self.load_btn.clicked.connect(self.load_map)
        for b in (self.demo_btn, self.reset_btn, self.save_btn, self.load_btn):
            lay.addWidget(b, 0, Qt.AlignmentFlag.AlignHCenter)
        lay.addStretch(1)
        return bar

    def _build_toolbar(self) -> QWidget:
        bar = QWidget()
        bar.setObjectName("topbar")
        lay = QHBoxLayout(bar)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(10)

        nav = QLabel("Micromouse HMI")
        nav.setObjectName("navPill")
        lay.addWidget(nav)
        sub = QLabel("Mouse MAKER 2026 · ESP-NOW")
        sub.setObjectName("navText")
        lay.addWidget(sub)
        lay.addStretch(1)

        box = QFrame()
        box.setObjectName("connBox")
        bl = QHBoxLayout(box)
        bl.setContentsMargins(12, 5, 6, 5)
        bl.setSpacing(8)
        plug = QLabel()
        plug.setPixmap(theme.icon("plug", MUTED, 16).pixmap(16, 16))
        self.port_combo = QComboBox()
        # Fixed width: long device names ("ttyUSB0 - CP2102 USB to UART ...") show in the popup only.
        self.port_combo.setSizeAdjustPolicy(QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon)
        self.port_combo.setMinimumContentsLength(14)
        self.port_combo.view().setMinimumWidth(380)
        self.port_combo.setToolTip("Cổng USB của ESP32 Gateway")
        self.refresh_btn = QPushButton()
        self.refresh_btn.setObjectName("iconBtn")
        self.refresh_btn.setIcon(theme.icon("refresh", MUTED, 16))
        self.refresh_btn.setToolTip("Quét lại danh sách cổng")
        self.refresh_btn.clicked.connect(self.refresh_ports)
        self.baud_combo = QComboBox()
        self.baud_combo.setEditable(True)
        self.baud_combo.addItems(BAUDS)
        self.baud_combo.setCurrentText("921600")
        self.baud_combo.setFixedWidth(104)
        self.connect_btn = QPushButton("Kết nối")
        self.connect_btn.setObjectName("primary")
        self.connect_btn.setCheckable(True)
        self.connect_btn.setMinimumWidth(110)
        self.connect_btn.setCursor(Qt.CursorShape.PointingHandCursor)
        self.connect_btn.clicked.connect(self.toggle_connect)
        for w in (plug, QLabel("Cổng"), self.port_combo, self.refresh_btn, QLabel("Baud"),
                  self.baud_combo, self.connect_btn):
            bl.addWidget(w)
        lay.addWidget(box)

        avatar = QLabel("MM")
        avatar.setObjectName("avatar")
        avatar.setFixedSize(36, 36)
        avatar.setAlignment(Qt.AlignmentFlag.AlignCenter)
        avatar.setToolTip("Micromouse")
        lay.addWidget(avatar)
        return bar

    def _build_title_row(self) -> QHBoxLayout:
        row = QHBoxLayout()
        row.setSpacing(10)
        title = QLabel("Bảng điều khiển")
        title.setObjectName("pageTitle")
        row.addWidget(title)
        row.addStretch(1)
        self.stats = QLabel()
        self.stats.setObjectName("stats")
        self.stats.setAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
        self.stats.setToolTip("RX: gói nhận · CRC: khung hỏng · mất: gói robot thiếu (theo seq)\n"
                              "/s: gói mỗi giây · FPS: tốc độ vẽ lại đồ thị")
        row.addWidget(self.stats)
        pill = QFrame()
        pill.setObjectName("lampPill")
        pl = QHBoxLayout(pill)
        pl.setContentsMargins(12, 6, 14, 6)
        pl.setSpacing(8)
        self.lamp = QLabel()
        self.lamp.setFixedSize(10, 10)
        self.lamp_text = QLabel("Chưa kết nối")
        self.lamp_text.setObjectName("lampText")
        pl.addWidget(self.lamp)
        pl.addWidget(self.lamp_text)
        row.addWidget(pill)
        return row

    def _build_maze_panel(self) -> QWidget:
        panel, lay = card((16, 14, 16, 12), 8)
        top = QHBoxLayout()
        top.setSpacing(6)
        title = QLabel("Bản đồ mê cung")
        title.setObjectName("cardTitle")
        size = QLabel("16 × 16")
        size.setObjectName("muted")
        top.addWidget(title)
        top.addWidget(size)
        top.addStretch(1)
        self.maze = MazeWidget()
        for text, key, tip in (("Heatmap", "heat", "Tô màu theo khoảng cách flood fill"),
                               ("Số dist", "dist", "Số bước tới đích (flood fill phía PC)"),
                               ("Vệt đi", "trail", "Các ô robot đã đi qua"),
                               ("Đường chạy", "path", "plannedPath nhận từ robot"),
                               ("Tới đích", "route", "Đường robot sẽ đi từ ô hiện tại tới đích theo bản đồ\n"
                                                     "hiện tại (flood fill, như chooseBestDirection).\n"
                                                     "Hiện khi EXPLORE / FAST RUN.")):
            chip = QPushButton(text)
            chip.setObjectName("chip")
            chip.setCheckable(True)
            chip.setChecked(True)
            chip.setToolTip(tip)
            chip.setCursor(Qt.CursorShape.PointingHandCursor)
            chip.setFocusPolicy(Qt.FocusPolicy.NoFocus)
            chip.setFixedHeight(28)          # same height for every chip, else Qt drops the 13 px radius
            chip.toggled.connect(lambda on, k=key: self.maze.set_layers(**{k: on}))
            top.addWidget(chip)
        lay.addLayout(top)
        lay.addWidget(self.maze, 1)
        lay.addWidget(self._build_goto_bar())

        sw = theme
        legend = QLabel(
            f'<span style="color:#E9ECF5">━━</span> tường &nbsp;&nbsp;'
            f'<span style="color:#6B6F86">╍╍</span> chưa biết &nbsp;&nbsp;'
            f'<span style="color:{sw.GREEN}">■</span> xuất phát &nbsp;&nbsp;'
            f'<span style="color:{sw.AMBER}">■</span> đích &nbsp;&nbsp;'
            f'<span style="color:{sw.ORANGE_HI}">━━</span> vệt đi &nbsp;&nbsp;'
            f'<span style="color:{sw.VIOLET}">━━</span> path &nbsp;&nbsp;'
            f'<span style="color:{sw.CYAN}">╍╍</span> tới đích &nbsp;&nbsp;'
            f'<span style="color:{sw.PINK}">◎</span> ô chọn &nbsp;&nbsp;'
            f'<span style="color:{sw.ORANGE}">▲</span> robot &nbsp;&nbsp;'
            f'<span style="color:{sw.DIM}">hàng = cx (N ↑), cột = cy (E →)</span>')
        legend.setObjectName("legend")
        legend.setTextFormat(Qt.TextFormat.RichText)
        lay.addWidget(legend)
        return panel

    def _build_goto_bar(self) -> QWidget:
        bar = QFrame()
        bar.setObjectName("tile")
        row = QHBoxLayout(bar)
        row.setContentsMargins(10, 7, 8, 7)
        row.setSpacing(8)
        title = QLabel("Tới ô")
        title.setObjectName("sectionTitle")
        self.pick_btn = QPushButton(" Chọn đích")
        self.pick_btn.setObjectName("pick")
        self.pick_btn.setIcon(theme.icon("target", theme.PINK, 16))
        self.pick_btn.setCheckable(True)
        self.pick_btn.setCursor(Qt.CursorShape.PointingHandCursor)
        self.pick_btn.setToolTip("Bấm rồi click một ô trên bản đồ (Esc = thôi chọn)")
        self.pick_btn.toggled.connect(self.maze.set_pick_mode)
        self.maze.cellPicked.connect(self.on_cell_picked)
        self.start_combo = QComboBox()
        self.start_combo.addItem("Từ vị trí hiện tại", 0)
        self.start_combo.addItem("Từ ô xuất phát", GOTO_FROM_START)
        self.start_combo.setToolTip("Hiện tại: robot đứng yên ở ô HMI đang vẽ (sau explore / fast run / goto).\n"
                                    "Ô xuất phát: bạn đã đặt robot lại ô start, sát tường sau, quay về hướng EAST.")
        self.start_combo.currentIndexChanged.connect(lambda _i: self._update_goto_preview())
        self.go_btn = QPushButton(" Đi")
        self.go_btn.setObjectName("go")
        self.go_btn.setIcon(theme.icon("play", "#FFFFFF", 14))
        self.go_btn.setCursor(Qt.CursorShape.PointingHandCursor)
        self.go_btn.setToolTip("Gửi lệnh. Robot chỉ chạy khi bạn đưa tay che IR_2 / IR_4 (nút 1 = huỷ).")
        self.go_btn.clicked.connect(self.send_goto)
        self.stop_btn = QPushButton(" DỪNG")
        self.stop_btn.setObjectName("stop")
        self.stop_btn.setIcon(theme.icon("stop", "#FFD6D6", 14))
        self.stop_btn.setCursor(Qt.CursorShape.PointingHandCursor)
        self.stop_btn.setToolTip("Dừng robot ngay (explore / fast run / goto, hoặc huỷ lúc chờ tay)")
        self.stop_btn.clicked.connect(self.send_stop)
        self.goto_info = QLabel()
        self.goto_info.setObjectName("gotoInfo")
        self.goto_info.setTextFormat(Qt.TextFormat.RichText)
        self.goto_info.setMinimumWidth(120)
        row.addWidget(title)
        row.addWidget(self.pick_btn)
        row.addWidget(self.start_combo)
        row.addWidget(self.goto_info, 1)
        row.addWidget(self.go_btn)
        row.addWidget(self.stop_btn)
        self._update_goto_ui()
        return bar

    def _build_logs(self) -> QWidget:
        panel, lay = card((14, 10, 14, 12), 6)
        tabs = QTabWidget()
        tabs.setMinimumHeight(90)
        title = QLabel("Nhật ký  ")
        title.setObjectName("cardTitle")
        tabs.setCornerWidget(title, Qt.Corner.TopLeftCorner)
        self.event_log = QPlainTextEdit()
        self.event_log.setReadOnly(True)
        self.event_log.setMaximumBlockCount(500)
        tabs.addTab(self.event_log, "Sự kiện")

        robot = QWidget()
        rl = QVBoxLayout(robot)
        rl.setContentsMargins(0, 6, 0, 0)
        rl.setSpacing(6)
        row = QHBoxLayout()
        self.log_to_file = QCheckBox(f"Ghi vào {ROBOT_LOG.parent.name}/{ROBOT_LOG.name} (khi nối gateway thật)")
        self.log_to_file.setChecked(True)
        self.log_to_file.setToolTip(str(ROBOT_LOG))
        self.log_to_file.toggled.connect(self._log_file_toggled)
        clear = QPushButton("Xoá màn hình")
        clear.clicked.connect(lambda: self.robot_log.clear())
        row.addWidget(self.log_to_file)
        row.addStretch(1)
        row.addWidget(clear)
        rl.addLayout(row)
        self.robot_log = QPlainTextEdit()
        self.robot_log.setReadOnly(True)
        self.robot_log.setMaximumBlockCount(5000)
        rl.addWidget(self.robot_log)
        tabs.addTab(robot, "Robot log")
        lay.addWidget(tabs)
        return panel

    # ================================================================== helpers
    def log_event(self, text: str, kind: str = "info"):
        col = EVENT_COLORS.get(kind, EVENT_COLORS["info"])
        ts = datetime.now().strftime("%H:%M:%S")
        self.event_log.appendHtml(f'<span style="color:{theme.DIM}">{ts}</span>&nbsp;&nbsp;'
                                  f'<span style="color:{col}">{html.escape(text)}</span>')

    def _set_lamp(self, state: str):
        col, text = {"off": (theme.DIM, "Chưa kết nối"),
                     "wait": (AMBER, "Chờ gateway…"),
                     "on": (GREEN, "Gateway OK"),
                     "demo": (theme.VIOLET_HI, "Demo (giả lập)")}[state]
        glow = "" if state == "off" else f"border: 2px solid {rgba(col, 90)};"
        self.lamp.setStyleSheet(f"background:{col}; border-radius:5px; {glow}")
        self.lamp_text.setText(text)

    # ================================================================== serial
    def refresh_ports(self):
        current = self.port_combo.currentData()
        self.port_combo.clear()
        for name, label in list_ports():
            self.port_combo.addItem(label, name)
        if self.port_combo.count() == 0:
            self.port_combo.addItem("(không thấy cổng nào)", None)
        idx = self.port_combo.findData(current)
        if idx >= 0:
            self.port_combo.setCurrentIndex(idx)

    def toggle_connect(self, checked: bool):
        if not checked:
            self.serial.close()
            return
        if self.demo:
            self.toggle_demo(False)
        port = self.port_combo.currentData()
        if not port:
            self.log_event("Chưa chọn cổng serial.", "warn")
            self.connect_btn.setChecked(False)
            return
        try:
            baud = int(self.baud_combo.currentText())
        except ValueError:
            self.log_event("Baudrate không hợp lệ.", "err")
            self.connect_btn.setChecked(False)
            return
        if not self.serial.open(port, baud):
            self.connect_btn.setChecked(False)

    def on_connection_changed(self, is_open: bool):
        self.connect_btn.setChecked(is_open)
        self.connect_btn.setText("Ngắt kết nối" if is_open else "Kết nối")
        self.port_combo.setEnabled(not is_open)
        self.baud_combo.setEnabled(not is_open)
        self.last_gw_t = None
        self.last_robot_t = None
        self._update_goto_ui()
        if is_open:
            self._set_lamp("wait")
            self.log_event(f"Đã mở {self.serial.port.portName()} @ {self.serial.port.baudRate()} baud.", "link")
            self._open_robot_log()
        else:
            self._set_lamp("off")
            self.log_event("Đã ngắt kết nối serial.", "link")
            self._close_robot_log()

    # ================================================================== demo
    def toggle_demo(self, checked: bool):
        if checked:
            if self.serial.is_open():
                self.serial.close()
            self.reset_map(quiet=True)
            self.serial.reset_stats()
            self.demo = DemoRobot()
            self.demo_timer.start()
            self._set_lamp("demo")
            self.demo_btn.setIcon(theme.icon("stop", ORANGE_HI))
            self.log_event("Bật chế độ Demo: robot giả lập khám phá mê cung ngẫu nhiên.", "link")
        else:
            self.demo_timer.stop()
            self.demo = None
            self._set_lamp("off")
            self.demo_btn.setIcon(theme.icon("play", theme.TEXT))
            self.log_event("Tắt chế độ Demo.", "link")
        self.demo_btn.setChecked(checked)
        self._update_goto_ui()

    def _demo_tick(self):
        if self.demo:
            self.serial.feed_bytes(self.demo.tick())

    # ================================================================== packets
    def on_packet(self, pkt):
        now = time.monotonic()
        if isinstance(pkt, GatewayInfo):
            self.last_gw_t = now
            if pkt.mac != self.gw_mac:
                self.gw_mac = pkt.mac
                ok = "ESP-NOW OK" if pkt.status & 1 else "ESP-NOW LỖI"
                self.log_event(f"Gateway {pkt.mac}, kênh {pkt.channel}, {ok}. "
                           f"(Dán MAC này vào TELEM_GATEWAY_MAC để gửi unicast.)",
                           "ok" if pkt.status & 1 else "err")
            return
        self.last_robot_t = now
        if isinstance(pkt, MapState):
            self._on_map_state(pkt)
        elif isinstance(pkt, Telemetry):
            self.panel.add_sample(pkt)
            self.live.on_telemetry(pkt.phase, pkt.d_mm, pkt.yaw_cdeg, now)
        elif isinstance(pkt, PathChunk):
            path = self.assembler.add(pkt)
            # The idle robot repeats its path every 5 s: only a new one is news.
            if path is not None and (path, pkt.start_heading) != self._last_path:
                self._last_path = (path, pkt.start_heading)
                cells = path_to_cells(path, self.maze.start, pkt.start_heading)
                self.maze.set_path(cells, path)
                self.panel.set_path(path)
                if path:
                    self.log_event(f"Nhận path {len(path)} lệnh: {compress_path(path)}", "path")
                else:
                    self.log_event("Robot gửi path rỗng (chưa có đường chạy nhanh).", "warn")
        elif isinstance(pkt, LogText):
            self._append_robot_log(pkt.text)
        elif isinstance(pkt, CmdAck):
            self._on_ack(pkt)

    def _on_map_state(self, m: MapState):
        prev = self.last_mode
        if m.mode != prev:
            if m.mode == MODE_EXPLORE:
                self.maze.clear_trail()
                self.maze.set_path([], "")
                self.panel.set_path("")
                self._last_path = None
            elif m.mode == MODE_FAST_RUN:
                self.maze.clear_trail()
        self.last_map = m
        self.maze.set_start_goal(m.start, m.goal)
        self.maze.set_grid(m.grid, m.visited)
        self.maze.set_run_target(m.target if m.mode == MODE_GOTO else None)
        self.maze.set_route_active(m.mode in RUN_MODES)
        self.live.on_map(m.cx, m.cy, m.heading, m.mode, time.monotonic(),
                         None if m.visited is None else bool(m.flags & FLAG_BACK_START))
        self.maze.set_robot(m.cx, m.cy, m.heading)
        self.panel.update_state(m)
        if m.mode == MODE_GOTO and m.mode != prev:
            self.maze.clear_trail()
            self.maze.set_robot(m.cx, m.cy, m.heading)
        self._update_goto_preview()
        if m.mode != prev:
            name = MODE_NAMES.get(m.mode, str(m.mode))
            if m.mode == MODE_DONE and prev == MODE_EXPLORE:
                self.log_event(f"Về đích tại ô ({m.cx}, {m.cy}). Đã khoá tường chưa biết.", "ok")
            elif m.mode == MODE_DONE and prev == MODE_FAST_RUN:
                self.log_event(f"Chạy nhanh xong tại ô ({m.cx}, {m.cy}).", "ok")
            elif m.mode == MODE_DONE and prev == MODE_GOTO:
                self.log_event(f"Goto kết thúc tại ô ({m.cx}, {m.cy}).", "info")
            else:
                self.log_event(f"Chế độ: {name}", "info")
            self.last_mode = m.mode

    # ================================================================== goto a picked cell
    def _link_ok(self) -> bool:
        return self.demo is not None or self.serial.is_open()

    def _send_payload(self, payload: bytes) -> bool:
        if self.demo is not None:
            self.demo.receive(payload)
            return True
        return self.serial.send_payload(payload)

    def _send_command(self, cmd: int, target=(0, 0), options: int = 0) -> int | None:
        if not self._link_ok():
            self.log_event("Chưa kết nối gateway (hoặc bật Demo).", "warn")
            return None
        self.cmd_seq = (self.cmd_seq + 1) & 0xFFFF or 1
        payload = build_command(self.cmd_seq, cmd, target, options)
        if not self._send_payload(payload):
            self.log_event("Không ghi được lệnh ra cổng serial.", "err")
            return None
        self.pending[self.cmd_seq] = {"payload": payload, "tries": 1, "t": time.monotonic(),
                                      "cmd": cmd, "target": tuple(target)}
        return self.cmd_seq

    def _cmd_tick(self):
        """Resend commands with no answer yet (a lost ESP-NOW packet either way)."""
        now = time.monotonic()
        for seq, st in list(self.pending.items()):
            if now - st["t"] < CMD_RETRY_S:
                continue
            if st["tries"] >= CMD_TRIES or not self._link_ok():
                del self.pending[seq]
                what = "DỪNG" if st["cmd"] == CMD_STOP else f"tới ô {st['target']}"
                self.log_event(f"Robot không trả lời lệnh {what}. Kiểm tra: robot bật chưa, robot và "
                               f"gateway đã nạp firmware mới (có nhận lệnh) chưa.", "err")
                if st["cmd"] == CMD_GOTO and self.goto_state == "sent":
                    self.goto_state = None
                    self._update_goto_ui()
                continue
            self._send_payload(st["payload"])
            st["tries"] += 1
            st["t"] = now

    def _on_ack(self, a: CmdAck):
        st = self.pending.pop(a.cmd_seq, None)
        target = st["target"] if st else self.goto_running_target
        text, kind = ACK_TEXT.get(a.result, (f"Robot trả lời mã {a.result}.", "info"))
        if a.cmd == CMD_GOTO:
            if a.cmd_seq != self.goto_seq_sent:
                return                                  # answer to an older goto
            if a.result == ACK_WAIT_HAND:
                if self.goto_state == "wait_hand":
                    return                              # repeated answer to a resend
                self.goto_state = "wait_hand"
            elif a.result == ACK_STARTED:
                if self.goto_state == "running":
                    return
                self.goto_state = "running"
                self.pick_btn.setChecked(False)
            elif a.result in ACK_FINAL:
                if self.goto_state is None:
                    return
                self.goto_state = None
                if a.result in (ACK_DONE, ACK_ALREADY_THERE):
                    self.goto_target = None             # done with this target
            self.log_event(text.format(t=self.goto_running_target or target), kind)
            self._update_goto_preview()
        elif a.cmd == CMD_STOP and st is not None:
            self.log_event(text, kind)

    def on_cell_picked(self, cx: int, cy: int):
        self.goto_target = (cx, cy)
        self.pick_btn.setChecked(False)
        self._update_goto_preview()
        if self._goto_start_pose() is None:
            self.log_event(f"Chọn đích ô ({cx}, {cy}). Chưa tính được đường: {self._no_pose_reason()}.", "warn")
        elif self.goto_cells:
            n, sure = len(self.goto_cells) - 1, max(self.goto_known - 1, 0)
            self.log_event(f"Chọn đích ô ({cx}, {cy}): {n} ô, {sure} ô chạy nhanh qua vùng đã biết, "
                           f"{n - sure} ô phải khám phá.", "info")
        else:
            self.log_event(f"Chọn đích ô ({cx}, {cy}): không có đường tới đó.", "warn")

    def _no_pose_reason(self) -> str:
        m = self.last_map
        if m is None:
            return "chưa nhận được dữ liệu robot"
        if m.mode in RUN_MODES:
            return f"robot đang {MODE_NAMES.get(m.mode)} (chờ xong, hoặc chọn \"Từ ô xuất phát\")"
        return "robot không chắc nó đang ở đâu, chọn \"Từ ô xuất phát\""

    def _goto_start_pose(self):
        """(cell, heading) the goto would start from, or None if unknown."""
        if self.start_combo.currentData() == GOTO_FROM_START:
            return self.maze.start, FAST_START_HEADING
        m = self.last_map
        if m is None or not (m.flags & FLAG_POSE_VALID) or m.mode in RUN_MODES:
            return None
        return (m.cx, m.cy), m.heading

    def _update_goto_preview(self):
        self.goto_cells, self.goto_known = [], 0
        busy = self.goto_state == "running"
        planned = False
        if self.goto_target and not busy:
            pose = self._goto_start_pose()
            if pose is not None:
                planned = True
                (start, heading) = pose
                self.goto_cells, self.goto_known = goto_plan(
                    self.maze.raw_grid, self.maze.visited, start, heading, self.goto_target)
        self.maze.set_goto_preview(None if busy else self.goto_target, self.goto_cells, self.goto_known,
                                   planned)
        self._update_goto_ui()

    def _update_goto_ui(self):
        m = self.last_map
        if not hasattr(self, "go_btn"):
            return
        link = self._link_ok()
        running = m is not None and m.mode in RUN_MODES
        pose = self._goto_start_pose() if self.goto_target else None
        reason = ""
        if self.goto_state == "sent":
            reason = "Đang gửi lệnh…"
        elif self.goto_state == "wait_hand":
            reason = f"<b style='color:{AMBER}'>Chờ tay che IR_2 / IR_4 trên robot…</b>"
        elif self.goto_state == "running" or (m is not None and m.mode == MODE_GOTO):
            t = self.goto_running_target or (m.target if m else None)
            reason = f"<b style='color:{PINK}'>Đang chạy tới ô {t}</b>"
        elif not link:
            reason = "Chưa kết nối"
        elif m is None:
            reason = "Chờ dữ liệu robot…"
        elif m.visited is None:
            reason = "Firmware robot chưa hỗ trợ goto (nạp bản mới)"
        elif not self.goto_target:
            reason = "Bấm 🎯 rồi click một ô trên bản đồ"
        elif pose is None:
            reason = f"Đích {self.goto_target}: chưa tính được đường, {self._no_pose_reason()}"
        elif running:
            reason = f"Robot đang {MODE_NAMES.get(m.mode)}, chờ xong"
        elif not self.goto_cells:
            reason = f"<span style='color:{RED}'>Đích {self.goto_target}: không có đường</span>"
        elif len(self.goto_cells) == 1:
            reason = f"Robot đang ở ô {self.goto_target}"
        else:
            n = len(self.goto_cells) - 1
            sure = max(self.goto_known - 1, 0)
            parts = []
            if sure:
                parts.append(f"<span style='color:{GREEN}'>{sure} chạy nhanh</span>")
            if n > sure:
                parts.append(f"<span style='color:{AMBER}'>{n - sure} khám phá</span>")
            reason = (f"Đích <b style='color:{PINK}'>({self.goto_target[0]}, {self.goto_target[1]})</b> · "
                      f"{n} ô: " + " + ".join(parts))
        self.goto_info.setText(reason)
        can_go = (link and self.goto_state is None and m is not None and m.visited is not None
                  and not running and pose is not None and len(self.goto_cells) > 1)
        self.go_btn.setEnabled(can_go)
        self.stop_btn.setEnabled(link)
        self.pick_btn.setEnabled(self.goto_state != "running")

    goto_seq_sent: int | None = None

    def send_goto(self):
        if not self.goto_target or len(self.goto_cells) < 2:
            return
        opts = self.start_combo.currentData() or 0
        seq = self._send_command(CMD_GOTO, self.goto_target, opts)
        if seq is None:
            return
        self.goto_seq_sent = seq
        self.goto_running_target = self.goto_target
        self.goto_state = "sent"
        src = "ô xuất phát" if opts & GOTO_FROM_START else "vị trí hiện tại"
        self.log_event(f"Gửi lệnh: tới ô {self.goto_target} từ {src}.", "link")
        self._update_goto_ui()

    def send_stop(self):
        if self._send_command(CMD_STOP) is not None:
            self.log_event("Gửi lệnh DỪNG.", "warn")

    # ================================================================== robot log
    def _append_robot_log(self, text: str):
        cur = self.robot_log.textCursor()
        at_end = self.robot_log.verticalScrollBar().value() >= self.robot_log.verticalScrollBar().maximum() - 4
        cur.movePosition(QTextCursor.MoveOperation.End)
        cur.insertText(text)
        if at_end:
            self.robot_log.verticalScrollBar().setValue(self.robot_log.verticalScrollBar().maximum())
        if self.robot_log_file:
            try:
                self.robot_log_file.write(text)
            except OSError as e:
                self.log_event(f"Không ghi được robot.log: {e}", "err")
                self._close_robot_log()

    def _open_robot_log(self):
        if not self.log_to_file.isChecked() or self.robot_log_file:
            return
        try:
            ROBOT_LOG.parent.mkdir(parents=True, exist_ok=True)
            self.robot_log_file = open(ROBOT_LOG, "a", encoding="utf-8", buffering=1)
            self.robot_log_file.write(f"\n===== HMI {datetime.now():%Y-%m-%d %H:%M:%S} "
                                      f"{self.serial.port.portName()} =====\n")
            self.log_event(f"Ghi log robot vào {ROBOT_LOG}", "info")
        except OSError as e:
            self.robot_log_file = None
            self.log_event(f"Không mở được {ROBOT_LOG}: {e}", "err")

    def _close_robot_log(self):
        if self.robot_log_file:
            self.robot_log_file.close()
            self.robot_log_file = None

    def _log_file_toggled(self, on: bool):
        if on and self.serial.is_open():
            self._open_robot_log()
        elif not on:
            self._close_robot_log()

    # ================================================================== map actions
    def reset_map(self, quiet: bool = False):
        self.maze.reset()
        self.panel.clear()
        self.panel.set_path("")
        self.assembler = PathAssembler()
        self._last_path = None
        self.live.reset()
        self.smooth.pose = None
        self.maze.set_live(None)
        self.last_mode = None
        self.last_map = None
        self.goto_target = None
        self.goto_state = None
        self.pending.clear()
        self._update_goto_preview()
        if not quiet:
            self.log_event("Đã reset bản đồ trên HMI.", "info")

    def save_map(self):
        MAPS_DIR.mkdir(exist_ok=True)
        default = MAPS_DIR / f"map_{datetime.now():%Y%m%d_%H%M%S}.json"
        fn, _ = QFileDialog.getSaveFileName(self, "Lưu map", str(default), "JSON (*.json)")
        if not fn:
            return
        data = {"format": "micromouse-hmi-map", "version": 1,
                "saved_at": datetime.now().isoformat(timespec="seconds"), **self.maze.to_json()}
        try:
            Path(fn).write_text(json.dumps(data, separators=(",", ":")), encoding="utf-8")
            self.log_event(f"Đã lưu map: {fn}", "ok")
        except OSError as e:
            QMessageBox.warning(self, "Lưu map", str(e))

    def load_map(self):
        fn, _ = QFileDialog.getOpenFileName(self, "Tải map", str(MAPS_DIR), "JSON (*.json)")
        if not fn:
            return
        try:
            data = json.loads(Path(fn).read_text(encoding="utf-8"))
            self.maze.from_json(data)
        except (OSError, ValueError, KeyError, TypeError) as e:
            QMessageBox.warning(self, "Tải map", f"File không hợp lệ:\n{e}")
            return
        self.panel.set_path(self.maze.path_text)
        self.log_event(f"Đã tải map: {fn}", "ok")

    # ================================================================== timers
    def _ui_tick(self):
        if self.panel.refresh():
            self._frames += 1
        if self.smooth.step(self.live.target):
            self.maze.set_live(self.smooth.pose)
        now = time.monotonic()
        if now - self._fps_t0 >= 1.0:
            self.fps = self._frames / (now - self._fps_t0)
            self._frames = 0
            self._fps_t0 = now

    def _stats_tick(self):
        s = self.serial
        rate = s.update_rate()
        self.stats.setText(f"RX {s.packets} · CRC {s.crc_errors}\n"
                           f"mất {s.lost} · {rate:.0f}/s · {self.fps:.0f} FPS")
        now = time.monotonic()
        self.panel.set_link_age(None if self.last_robot_t is None else now - self.last_robot_t)
        if s.is_open():
            alive = self.last_gw_t is not None and now - self.last_gw_t < 2.5
            self._set_lamp("on" if alive else "wait")
        if s.crc_errors > self._crc_logged and now - self._crc_log_t > 1.0:
            self.log_event(f"Lỗi CRC: +{s.crc_errors - self._crc_logged} khung (tổng {s.crc_errors}). "
                       f"Khung hỏng đã bỏ qua, parser tự đồng bộ lại.", "warn")
            self._crc_logged = s.crc_errors
            self._crc_log_t = now
        elif s.crc_errors < self._crc_logged:      # stats were reset
            self._crc_logged = s.crc_errors

    def closeEvent(self, ev):
        self.demo_timer.stop()
        self.serial.close()
        self._close_robot_log()
        super().closeEvent(ev)


def main():
    ap = argparse.ArgumentParser(description="Micromouse HMI")
    ap.add_argument("--demo", action="store_true", help="start the demo robot")
    ap.add_argument("--port", help="serial port to open at start, e.g. ttyUSB0 or COM5")
    ap.add_argument("--baud", type=int, default=921600)
    args = ap.parse_args()

    app = QApplication(sys.argv)
    app.setStyle("Fusion")
    app.setPalette(theme.dark_palette())
    app.setStyleSheet(theme.QSS)
    w = MainWindow()
    w.show()
    if args.demo:
        w.toggle_demo(True)
    elif args.port:
        w.baud_combo.setCurrentText(str(args.baud))
        idx = w.port_combo.findData(args.port)
        if idx < 0:
            w.port_combo.addItem(args.port, args.port)
            idx = w.port_combo.count() - 1
        w.port_combo.setCurrentIndex(idx)
        w.connect_btn.setChecked(True)
        w.toggle_connect(True)
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
