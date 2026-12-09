"""Look of the HMI: dark "glass" dashboard (colours, Qt style sheet, painted backdrop, line icons).

Glass look without blur: cards are translucent over a painted background with two soft
colour glows (orange left, violet bottom right) plus a 1 px light border. No
QGraphicsDropShadowEffect / blur, so real-time redraws stay cheap.
"""
from __future__ import annotations

import math

from PySide6.QtCore import QPointF, QRectF, Qt
from PySide6.QtGui import (QColor, QIcon, QPainter, QPainterPath, QPalette, QPen, QPixmap,
                           QRadialGradient)
from PySide6.QtWidgets import QWidget

# ---------------------------------------------------------------- palette
BG = "#0D0E14"
CARD = "#161722"
BORDER = "#26283B"
TEXT = "#F3F4F6"
MUTED = "#8E92A4"
DIM = "#5B5F73"
ORANGE = "#FF6B35"
ORANGE_HI = "#FF8A5B"
VIOLET = "#8B5CF6"
VIOLET_HI = "#A78BFA"
GREEN = "#22C55E"
AMBER = "#F5B83D"
RED = "#EF4444"
CYAN = "#22D3EE"
PINK = "#F472B6"

FONT = '"Ubuntu Sans", "Inter", "Segoe UI", "Noto Sans", "DejaVu Sans", sans-serif'
MONO = '"Ubuntu Sans Mono", "JetBrains Mono", "Consolas", "DejaVu Sans Mono", monospace'


def rgba(hex_color: str, alpha: int) -> str:
    """'#39c5cf', 40 -> 'rgba(57, 197, 207, 40)'. (Qt reads 8-digit hex as #AARRGGBB, not CSS order.)"""
    h = hex_color.lstrip("#")
    return f"rgba({int(h[0:2], 16)}, {int(h[2:4], 16)}, {int(h[4:6], 16)}, {alpha})"


GLASS = "rgba(28, 29, 44, 160)"          # card fill over the backdrop
GLASS_LINE = "rgba(255, 255, 255, 22)"   # card border
TILE = "rgba(255, 255, 255, 9)"          # inner tile fill
TILE_LINE = "rgba(255, 255, 255, 16)"

QSS = f"""
* {{ font-family: {FONT}; font-size: 13px; color: {TEXT}; }}
QToolTip {{ background: #1C1D2A; color: {TEXT}; border: 1px solid {rgba(VIOLET, 150)};
            border-radius: 6px; padding: 6px; font-family: {MONO}; }}

/* ---------- frame: sidebar + top bar ---------- */
#sidebar {{ background: rgba(12, 13, 20, 170); border-right: 1px solid {GLASS_LINE}; }}
#topbar {{ background: transparent; }}
QToolButton#side {{ background: transparent; border: none; border-radius: 12px; }}
QToolButton#side:hover {{ background: rgba(255, 255, 255, 14); }}
QToolButton#side:checked {{ background: {rgba(ORANGE, 46)}; border: 1px solid {rgba(ORANGE, 150)}; }}
QFrame#sideSep {{ background: {GLASS_LINE}; min-height: 1px; max-height: 1px; }}
QLabel#navPill {{ background: {ORANGE}; color: white; border-radius: 10px; padding: 7px 14px;
                  font-weight: 600; }}
QLabel#navText {{ color: {MUTED}; padding: 0 6px; }}
#connBox {{ background: rgba(255, 255, 255, 7); border: 1px solid {GLASS_LINE}; border-radius: 12px; }}
#connBox QLabel {{ color: {MUTED}; font-size: 12px; }}
QLabel#avatar {{ background: {rgba(ORANGE, 40)}; border: 2px solid {ORANGE}; border-radius: 18px;
                 color: {ORANGE_HI}; font-weight: 700; font-size: 12px; }}
QLabel#pageTitle {{ font-size: 19px; font-weight: 600; }}
QLabel#stats {{ color: {MUTED}; font-family: {MONO}; font-size: 11px; }}
#lampPill {{ background: rgba(255, 255, 255, 7); border: 1px solid {GLASS_LINE}; border-radius: 15px; }}
QLabel#lampText {{ color: {TEXT}; font-size: 12px; }}

/* ---------- cards ---------- */
QFrame#card {{ background: {GLASS}; border: 1px solid {GLASS_LINE}; border-radius: 14px; }}
QFrame#tile {{ background: {TILE}; border: 1px solid {TILE_LINE}; border-radius: 10px; }}
QLabel#cardTitle {{ font-size: 16px; font-weight: 600; }}
QLabel#sectionTitle {{ color: {MUTED}; font-size: 12px; font-weight: 600; }}
QLabel#muted {{ color: {MUTED}; font-size: 12px; }}
QLabel#hello {{ color: {MUTED}; font-size: 13px; }}
QLabel#helloName {{ font-size: 16px; font-weight: 700; }}
QLabel#key {{ color: {MUTED}; font-size: 11px; }}
QLabel#kpi {{ font-size: 20px; font-weight: 500; font-family: {MONO}; }}
QFrame#kpiBar {{ background: {ORANGE}; border-radius: 1px; min-width: 2px; max-width: 2px; }}
QLabel#value {{ color: {TEXT}; font-family: {MONO}; font-size: 12px; }}
QLabel#pathValue {{ color: {VIOLET_HI}; font-family: {MONO}; font-size: 12px; }}
QLabel#modePill {{ border-radius: 10px; padding: 4px 12px; font-weight: 700; font-size: 12px; }}
QLabel#legend {{ color: {MUTED}; font-size: 11px; }}
QLabel#gotoInfo {{ color: {TEXT}; }}

/* ---------- buttons ---------- */
QPushButton {{ background: rgba(255, 255, 255, 9); border: 1px solid {TILE_LINE}; border-radius: 10px;
               padding: 6px 14px; color: {TEXT}; }}
QPushButton:hover {{ background: rgba(255, 255, 255, 18); border-color: rgba(255, 255, 255, 40); }}
QPushButton:pressed {{ background: rgba(255, 255, 255, 5); }}
QPushButton:disabled {{ color: {DIM}; background: rgba(255, 255, 255, 4); border-color: rgba(255, 255, 255, 10); }}
QPushButton#primary {{ background: {ORANGE}; border: 1px solid {ORANGE}; color: white; font-weight: 600; }}
QPushButton#primary:hover {{ background: {ORANGE_HI}; }}
QPushButton#primary:checked {{ background: {rgba(ORANGE, 30)}; border-color: {rgba(ORANGE, 170)}; color: {ORANGE_HI}; }}
QPushButton#iconBtn {{ padding: 4px; border-radius: 9px; background: transparent; border: none; }}
QPushButton#iconBtn:hover {{ background: rgba(255, 255, 255, 16); }}
QPushButton#chip {{ background: transparent; border: 1px solid {TILE_LINE}; border-radius: 13px;
                    padding: 4px 11px; color: {MUTED}; font-size: 12px; }}
QPushButton#chip:hover {{ color: {TEXT}; border-color: rgba(255, 255, 255, 45); }}
QPushButton#chip:checked {{ background: {rgba(VIOLET, 38)}; border-color: {rgba(VIOLET, 160)}; color: {TEXT}; }}
QPushButton#seg {{ background: transparent; border: none; border-radius: 9px; padding: 5px 14px;
                   color: {MUTED}; font-size: 12px; }}
QPushButton#seg:hover {{ color: {TEXT}; }}
QPushButton#seg:checked {{ background: rgba(255, 255, 255, 20); color: {TEXT}; font-weight: 600; }}
#segBox {{ background: rgba(255, 255, 255, 6); border: 1px solid {TILE_LINE}; border-radius: 11px; }}
QPushButton#pick:checked {{ background: {rgba(PINK, 40)}; border-color: {PINK}; color: {TEXT}; font-weight: 600; }}
QPushButton#go {{ background: {ORANGE}; border-color: {ORANGE}; color: white; font-weight: 700; padding: 6px 18px; }}
QPushButton#go:hover {{ background: {ORANGE_HI}; }}
QPushButton#go:disabled {{ background: rgba(255, 255, 255, 5); border-color: rgba(255, 255, 255, 10); color: {DIM}; }}
QPushButton#stop {{ background: {rgba(RED, 40)}; border-color: {rgba(RED, 190)}; color: #FFD6D6; font-weight: 800; }}
QPushButton#stop:hover {{ background: {rgba(RED, 70)}; }}
QPushButton#stop:disabled {{ background: rgba(255, 255, 255, 5); border-color: rgba(255, 255, 255, 10); color: {DIM}; }}

/* ---------- inputs ---------- */
QComboBox {{ background: rgba(255, 255, 255, 8); border: 1px solid {TILE_LINE}; border-radius: 9px;
             padding: 5px 10px; color: {TEXT}; }}
QComboBox:hover {{ border-color: rgba(255, 255, 255, 45); }}
QComboBox:disabled {{ color: {DIM}; }}
QComboBox::drop-down {{ border: none; width: 18px; }}
QComboBox QAbstractItemView {{ background: #1C1D2A; border: 1px solid {BORDER}; border-radius: 8px;
                               selection-background-color: {rgba(ORANGE, 70)}; outline: none; padding: 4px; }}
QComboBox QLineEdit {{ background: transparent; border: none; color: {TEXT}; }}
QCheckBox {{ spacing: 6px; color: {MUTED}; background: transparent; }}
QCheckBox::indicator {{ width: 14px; height: 14px; border-radius: 4px; border: 1px solid rgba(255, 255, 255, 50);
                        background: rgba(255, 255, 255, 8); }}
QCheckBox::indicator:checked {{ background: {ORANGE}; border-color: {ORANGE}; }}

/* ---------- logs ---------- */
QPlainTextEdit {{ background: rgba(8, 9, 14, 120); border: 1px solid {TILE_LINE}; border-radius: 10px;
                  font-family: {MONO}; font-size: 12px; color: #C9CCD8; padding: 4px;
                  selection-background-color: {rgba(VIOLET, 110)}; }}
QTabWidget::pane {{ border: none; background: transparent; }}
QTabWidget::tab-bar {{ left: 0px; }}
QTabBar {{ background: transparent; }}
QTabBar::tab {{ background: transparent; color: {MUTED}; padding: 5px 14px; margin-right: 4px;
                border-radius: 9px; font-size: 12px; }}
QTabBar::tab:selected {{ background: rgba(255, 255, 255, 18); color: {TEXT}; font-weight: 600; }}
QTabBar::tab:hover {{ color: {TEXT}; }}

/* ---------- misc ---------- */
QSplitter::handle {{ background: transparent; }}
QSplitter::handle:hover {{ background: {rgba(ORANGE, 60)}; border-radius: 2px; }}
QScrollBar:vertical {{ background: transparent; width: 8px; margin: 3px; }}
QScrollBar::handle:vertical {{ background: rgba(255, 255, 255, 38); border-radius: 3px; min-height: 24px; }}
QScrollBar::add-line, QScrollBar::sub-line {{ height: 0; width: 0; }}
QScrollBar::add-page, QScrollBar::sub-page {{ background: transparent; }}
QScrollBar:horizontal {{ height: 0; }}
"""


def dark_palette() -> QPalette:
    """Palette for dialogs and popups (file dialog, message box) so they match the dark window."""
    pal = QPalette()
    roles = {QPalette.ColorRole.Window: "#151621", QPalette.ColorRole.WindowText: TEXT,
             QPalette.ColorRole.Base: "#10111A", QPalette.ColorRole.AlternateBase: "#181926",
             QPalette.ColorRole.Text: TEXT, QPalette.ColorRole.Button: "#1C1D2A",
             QPalette.ColorRole.ButtonText: TEXT, QPalette.ColorRole.Highlight: ORANGE,
             QPalette.ColorRole.HighlightedText: "#FFFFFF", QPalette.ColorRole.ToolTipBase: "#1C1D2A",
             QPalette.ColorRole.ToolTipText: TEXT, QPalette.ColorRole.PlaceholderText: DIM,
             QPalette.ColorRole.Link: ORANGE_HI}
    for role, col in roles.items():
        pal.setColor(role, QColor(col))
    pal.setColor(QPalette.ColorGroup.Disabled, QPalette.ColorRole.Text, QColor(DIM))
    pal.setColor(QPalette.ColorGroup.Disabled, QPalette.ColorRole.ButtonText, QColor(DIM))
    pal.setColor(QPalette.ColorGroup.Disabled, QPalette.ColorRole.WindowText, QColor(DIM))
    return pal


class Backdrop(QWidget):
    """Central widget: near-black base with two soft colour glows behind the glass cards."""

    def paintEvent(self, _ev):
        p = QPainter(self)
        w, h = self.width(), self.height()
        p.fillRect(self.rect(), QColor(BG))
        for (fx, fy), rad, col, alpha in (((0.06, 0.70), 0.55, ORANGE, 120),
                                          ((0.98, 1.02), 0.62, VIOLET, 140),
                                          ((0.55, -0.20), 0.40, VIOLET, 30)):
            c = QPointF(w * fx, h * fy)
            r = max(w, h) * rad
            g = QRadialGradient(c, r)
            base = QColor(col)
            base.setAlpha(alpha)
            g.setColorAt(0.0, base)
            base.setAlpha(alpha // 3)
            g.setColorAt(0.45, base)
            base.setAlpha(0)
            g.setColorAt(1.0, base)
            p.fillRect(self.rect(), g)
        p.end()


# ---------------------------------------------------------------- line icons
def icon(name: str, color: str = TEXT, size: int = 20) -> QIcon:
    """Small stroked icons drawn with QPainter (no icon font / image files needed)."""
    pm = QPixmap(size * 2, size * 2)          # 2x for HiDPI
    pm.fill(Qt.GlobalColor.transparent)
    p = QPainter(pm)
    p.setRenderHint(QPainter.RenderHint.Antialiasing, True)
    p.scale(size * 2 / 24.0, size * 2 / 24.0)  # draw on a 24 x 24 grid
    pen = QPen(QColor(color), 1.9)
    pen.setCapStyle(Qt.PenCapStyle.RoundCap)
    pen.setJoinStyle(Qt.PenJoinStyle.RoundJoin)
    p.setPen(pen)
    p.setBrush(Qt.BrushStyle.NoBrush)
    if name == "play":
        path = QPainterPath(QPointF(8, 5.5))
        path.lineTo(18.5, 12)
        path.lineTo(8, 18.5)
        path.closeSubpath()
        p.drawPath(path)
    elif name == "stop":
        p.drawRoundedRect(QRectF(6.5, 6.5, 11, 11), 2, 2)
    elif name in ("reset", "refresh"):
        p.drawArc(QRectF(5, 5, 14, 14), 60 * 16, 290 * 16)
        a = math.radians(60)
        tip = QPointF(12 + 7 * math.cos(a), 12 - 7 * math.sin(a))
        p.drawLine(tip, tip + QPointF(-4.2, -0.6))
        p.drawLine(tip, tip + QPointF(0.6, 4.0))
        if name == "reset":
            p.setBrush(QColor(color))
            p.drawEllipse(QPointF(12, 12), 1.2, 1.2)
    elif name == "save":
        p.drawLine(QPointF(12, 4.5), QPointF(12, 14.5))
        p.drawLine(QPointF(8, 10.5), QPointF(12, 14.5))
        p.drawLine(QPointF(16, 10.5), QPointF(12, 14.5))
        path = QPainterPath(QPointF(5, 14))
        path.lineTo(5, 19)
        path.lineTo(19, 19)
        path.lineTo(19, 14)
        p.drawPath(path)
    elif name == "load":
        path = QPainterPath(QPointF(4, 7))
        path.lineTo(4, 18.5)
        path.lineTo(20, 18.5)
        path.lineTo(20, 9)
        path.lineTo(11.5, 9)
        path.lineTo(9.5, 6.5)
        path.lineTo(4, 6.5)
        p.drawPath(path)
        p.drawLine(QPointF(12, 16), QPointF(12, 11.5))
        p.drawLine(QPointF(9.8, 13.6), QPointF(12, 11.5))
        p.drawLine(QPointF(14.2, 13.6), QPointF(12, 11.5))
    elif name == "target":
        p.drawEllipse(QPointF(12, 12), 6.5, 6.5)
        p.drawEllipse(QPointF(12, 12), 2.2, 2.2)
        for a, b in (((12, 2.5), (12, 5)), ((12, 19), (12, 21.5)), ((2.5, 12), (5, 12)), ((19, 12), (21.5, 12))):
            p.drawLine(QPointF(*a), QPointF(*b))
    elif name == "maze":
        p.drawRoundedRect(QRectF(4, 4, 16, 16), 3, 3)
        p.drawLine(QPointF(9.5, 4), QPointF(9.5, 14))
        p.drawLine(QPointF(9.5, 14), QPointF(15, 14))
        p.drawLine(QPointF(15, 9.5), QPointF(20, 9.5))
    elif name == "chart":
        for x, top in ((6, 13), (10, 8), (14, 11), (18, 5.5)):
            p.drawLine(QPointF(x, 19), QPointF(x, top))
    elif name == "log":
        p.drawRoundedRect(QRectF(5, 4, 14, 16), 3, 3)
        for y in (9, 12.5, 16):
            p.drawLine(QPointF(8.5, y), QPointF(15.5, y))
    elif name == "plug":
        p.drawLine(QPointF(9, 4), QPointF(9, 8))
        p.drawLine(QPointF(15, 4), QPointF(15, 8))
        path = QPainterPath(QPointF(6.5, 8))
        path.lineTo(17.5, 8)
        path.lineTo(17.5, 11.5)
        path.cubicTo(17.5, 14.5, 15, 16, 12, 16)
        path.cubicTo(9, 16, 6.5, 14.5, 6.5, 11.5)
        path.closeSubpath()
        p.drawPath(path)
        p.drawLine(QPointF(12, 16), QPointF(12, 20))
    elif name == "logo":                       # orange ring with a dot, like the reference logo
        p.setPen(QPen(QColor(ORANGE), 3.2))
        p.drawEllipse(QPointF(12, 12), 7.5, 7.5)
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(QColor(TEXT))
        p.drawEllipse(QPointF(12, 12), 3.0, 3.0)
    p.end()
    pm.setDevicePixelRatio(2.0)
    return QIcon(pm)
