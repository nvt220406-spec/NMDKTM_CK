"""16x16 maze view drawn with QPainter.

Rows are cx (1 at the top, NORTH = up), columns are cy (1 at the left, EAST =
right): the same picture as the old ASCII printMazeBT() output.
"""
from __future__ import annotations

from PySide6.QtCore import QPointF, QRectF, Qt, Signal
from PySide6.QtGui import QBrush, QColor, QFont, QPainter, QPainterPath, QPen, QPolygonF
from PySide6.QtWidgets import QSizePolicy, QToolTip, QWidget

from floodfill import flood_fill, restore_unseen, route_to_goal, wall_value
from protocol import (CELLS, HEADING_NAMES, M_HUNKNOWN, M_HWALL, M_VUNKNOWN, M_VWALL,
                      MAZE_DIM, default_grid)

# Firmware defaults (maze_1.h): goal_x1/y1 = (1,1) -> cell (1,1); goal_x2/y2 = (15,15) -> cell (8,8).
# Replaced by the values in the first PacketMapState.
DEFAULT_START = (1, 1)
DEFAULT_GOAL = (8, 8)

C_BG = QColor(0, 0, 0, 0)               # transparent: the glass card shows through
C_BOARD = QColor(9, 10, 16, 150)          # rounded board under the maze
C_FLOOR = QColor(255, 255, 255, 5)
C_FLOOR_ALT = QColor(255, 255, 255, 10)
C_POST = QColor("#4A4E64")
C_WALL = QColor("#E9ECF5")
C_WALL_UNKNOWN = QColor(140, 145, 175, 110)
C_LABEL = QColor("#5B5F73")
C_DIST = QColor("#D5D8E4")
C_START = QColor("#22C55E")
C_GOAL = QColor("#F5B83D")
C_TRAIL = QColor("#FF8A5B")              # cells driven (soft orange)
C_PATH = QColor("#8B5CF6")               # plannedPath (violet)
C_ROBOT = QColor("#FF6B35")              # robot (orange)
C_ROUTE = QColor("#22D3EE")              # live route robot -> goal (cyan)
C_TARGET = QColor("#F472B6")             # goto target picked on the HMI (pink)
C_SURE = QColor("#22C55E")               # goto preview: seen cells (fast run)
C_NEW = QColor("#F5B83D")                # goto preview: cells to explore
C_BAD = QColor("#EF4444")                # goto preview: no route
C_UNSEEN = QColor(255, 255, 255, 22)     # hatch over cells the robot has not read

# flood-fill heat: goal (warm orange) -> far (deep violet), the dashboard's two accents
HEAT_STOPS = [(0.0, QColor(255, 122, 61)), (0.35, QColor(196, 72, 120)),
              (0.7, QColor(109, 64, 200)), (1.0, QColor(36, 30, 78))]


def _heat_color(t: float, alpha: int) -> QColor:
    t = min(max(t, 0.0), 1.0)
    for (t0, c0), (t1, c1) in zip(HEAT_STOPS, HEAT_STOPS[1:]):
        if t <= t1:
            f = (t - t0) / (t1 - t0) if t1 > t0 else 0.0
            return QColor(int(c0.red() + (c1.red() - c0.red()) * f),
                          int(c0.green() + (c1.green() - c0.green()) * f),
                          int(c0.blue() + (c1.blue() - c0.blue()) * f), alpha)
    c = HEAT_STOPS[-1][1]
    return QColor(c.red(), c.green(), c.blue(), alpha)


class MazeWidget(QWidget):
    LABEL_BAND = 22
    PAD = 10
    cellPicked = Signal(int, int)      # pick mode: left click on cell (cx, cy)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setMinimumSize(360, 360)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        self.setMouseTracking(True)
        self.show_heat = True
        self.show_dist = True
        self.show_trail = True
        self.show_path = True
        self.show_route = True
        self.route_active = False      # main.py: on during EXPLORE / FAST RUN / GOTO
        self.pick_mode = False
        self.hover: tuple[int, int] | None = None
        self.reset()

    # ------------------------------------------------------------------ state
    def reset(self):
        self.raw_grid = default_grid()   # as the robot sends it (finalized after the goal)
        self.visited: frozenset | None = None
        self.grid = self.raw_grid        # shown + planned: unseen walls back to unknown
        self.run_target: tuple[int, int] | None = None     # goto target the robot reports
        self.preview: tuple | None = None   # (target, cells, n_known) picked on the HMI
        self.start = DEFAULT_START
        self.goal = DEFAULT_GOAL
        self.robot: tuple[int, int, int] | None = None   # (cx, cy, heading)
        self.trail: list[tuple[int, int]] = []
        self.path_cells: list[tuple[int, int]] = []
        self.path_text = ""
        self.route: list[tuple[int, int]] = []
        self.live: tuple[float, float, float] | None = None   # (row, col, screen angle) from telemetry
        self._recompute()

    def set_grid(self, grid, visited=None):
        """grid: maze[][] from the robot; visited: cells it has read (None = old firmware)."""
        self.raw_grid = grid
        self.visited = visited if visited else None
        self.grid = restore_unseen(grid, self.visited)
        self._recompute()

    def set_run_target(self, target):
        target = tuple(target) if target else None
        if target != self.run_target:
            self.run_target = target
            self._update_route()
            self.update()

    def set_pick_mode(self, on: bool):
        self.pick_mode = on
        self.setCursor(Qt.CursorShape.CrossCursor if on else Qt.CursorShape.ArrowCursor)
        if not on:
            self.hover = None
        self.update()

    def set_goto_preview(self, target, cells=(), n_known=0, planned=True):
        """Route a goto would take: cells[:n_known] seen (green), rest to explore (amber).
        planned False: start pose unknown, only the target is marked (no red X)."""
        self.preview = (tuple(target), list(cells), n_known, planned) if target else None
        self.update()

    def set_start_goal(self, start, goal):
        changed = (tuple(start) != self.start) or (tuple(goal) != self.goal)
        self.start, self.goal = tuple(start), tuple(goal)
        if changed:
            self._recompute()

    def set_robot(self, cx: int, cy: int, heading: int):
        if not (1 <= cx <= CELLS and 1 <= cy <= CELLS):
            return
        if not self.trail or self.trail[-1] != (cx, cy):
            self.trail.append((cx, cy))
        self.robot = (cx, cy, heading)
        self._update_route()
        self.update()

    def set_live(self, pose: tuple[float, float, float] | None):
        """Smoothed real-time pose (live_pose.py); None = draw at the map packet cell."""
        self.live = pose
        self.update()

    def set_route_active(self, on: bool):
        if on != self.route_active:
            self.route_active = on
            self._update_route()
            self.update()

    def _update_route(self):
        if self.route_active and self.robot:
            cx, cy, h = self.robot
            if self.run_target:
                dist = flood_fill(self.grid, self.run_target)
                self.route = route_to_goal(self.grid, dist, (cx, cy), h, self.run_target)
            else:
                self.route = route_to_goal(self.grid, self.dist, (cx, cy), h, self.goal)
        else:
            self.route = []

    def clear_trail(self):
        self.trail = []
        self.update()

    def set_path(self, cells: list[tuple[int, int]], text: str = ""):
        self.path_cells = list(cells)
        self.path_text = text
        self.update()

    def set_layers(self, heat=None, dist=None, trail=None, path=None, route=None):
        if route is not None:
            self.show_route = route
        if heat is not None:
            self.show_heat = heat
        if dist is not None:
            self.show_dist = dist
        if trail is not None:
            self.show_trail = trail
        if path is not None:
            self.show_path = path
        self.update()

    def _recompute(self):
        self.dist = flood_fill(self.grid, self.goal)
        self.max_dist = max((d for row in self.dist for d in row), default=0)
        self._update_route()
        self.update()

    def to_json(self) -> dict:
        return {
            "grid": self.raw_grid,
            "visited": sorted(list(c) for c in self.visited) if self.visited is not None else None,
            "start": list(self.start),
            "goal": list(self.goal),
            "robot": list(self.robot) if self.robot else None,
            "trail": [list(c) for c in self.trail],
            "path_cells": [list(c) for c in self.path_cells],
            "path_text": self.path_text,
        }

    def from_json(self, d: dict):
        grid = d["grid"]
        if len(grid) != MAZE_DIM or any(len(r) != MAZE_DIM for r in grid):
            raise ValueError("grid phải là mảng 33x33")
        self.raw_grid = [[int(v) for v in row] for row in grid]
        vis = d.get("visited")
        self.visited = frozenset(tuple(c) for c in vis) if vis else None
        self.grid = restore_unseen(self.raw_grid, self.visited)
        self.start = tuple(d.get("start", DEFAULT_START))
        self.goal = tuple(d.get("goal", DEFAULT_GOAL))
        self.robot = tuple(d["robot"]) if d.get("robot") else None
        self.trail = [tuple(c) for c in d.get("trail", [])]
        self.path_cells = [tuple(c) for c in d.get("path_cells", [])]
        self.path_text = d.get("path_text", "")
        self._recompute()

    # ------------------------------------------------------------------ geometry
    def _geometry(self):
        w, h = self.width(), self.height()
        side = min(w, h) - 2 * self.PAD - self.LABEL_BAND
        cell = max(8, int(side // CELLS))                 # integer cell size: crisp lines
        side = cell * CELLS
        x0 = int((w - side - self.LABEL_BAND) / 2) + self.LABEL_BAND
        y0 = int((h - side - self.LABEL_BAND) / 2) + self.LABEL_BAND
        return x0, y0, cell

    def _center(self, cx, cy, x0, y0, cell) -> QPointF:
        return QPointF(x0 + (cy - 0.5) * cell, y0 + (cx - 0.5) * cell)

    def _cell_at(self, pos) -> tuple[int, int] | None:
        x0, y0, cell = self._geometry()
        cy = int((pos.x() - x0) // cell) + 1
        cx = int((pos.y() - y0) // cell) + 1
        if 1 <= cx <= CELLS and 1 <= cy <= CELLS:
            return cx, cy
        return None

    # ------------------------------------------------------------------ events
    def mousePressEvent(self, ev):
        if self.pick_mode and ev.button() == Qt.MouseButton.LeftButton:
            c = self._cell_at(ev.position())
            if c is not None:
                self.cellPicked.emit(*c)
                return
        super().mousePressEvent(ev)

    def leaveEvent(self, ev):
        if self.hover is not None:
            self.hover = None
            self.update()
        super().leaveEvent(ev)

    def mouseMoveEvent(self, ev):
        c = self._cell_at(ev.position())
        if self.pick_mode and c != self.hover:
            self.hover = c
            self.update()
        if c is None:
            QToolTip.hideText()
            return
        cx, cy = c
        d = self.dist[cx][cy]
        walls = "".join(HEADING_NAMES[h] for h in range(4)
                        if wall_value(self.grid, cx, cy, h) in (M_VWALL, M_HWALL))
        unk = "".join(HEADING_NAMES[h] for h in range(4)
                      if wall_value(self.grid, cx, cy, h) in (M_VUNKNOWN, M_HUNKNOWN))
        tip = (f"Ô ({cx}, {cy})   maze[{2 * cx - 1}][{2 * cy - 1}]\n"
               f"dist: {d if d >= 0 else '-'}\n"
               f"tường: {walls or '-'}   chưa biết: {unk or '-'}")
        if self.visited is not None:
            tip += "\nrobot đã đọc tường ô này" if (cx, cy) in self.visited else "\nrobot chưa tới ô này"
        if self.pick_mode:
            tip += "\n[bấm để chọn làm đích]"
        QToolTip.showText(ev.globalPosition().toPoint(), tip, self)

    # ------------------------------------------------------------------ paint
    def paintEvent(self, _ev):
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing, True)
        x0, y0, cell = self._geometry()
        side = cell * CELLS
        pad = max(4.0, cell * 0.18)
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(C_BOARD)
        p.drawRoundedRect(QRectF(x0 - pad, y0 - pad, side + 2 * pad, side + 2 * pad), 10, 10)

        # floor (checker, very subtle)
        for cx in range(1, CELLS + 1):
            for cy in range(1, CELLS + 1):
                p.fillRect(QRectF(x0 + (cy - 1) * cell, y0 + (cx - 1) * cell, cell, cell),
                           C_FLOOR if (cx + cy) % 2 else C_FLOOR_ALT)

        # heatmap
        if self.show_heat and self.max_dist > 0:
            for cx in range(1, CELLS + 1):
                for cy in range(1, CELLS + 1):
                    d = self.dist[cx][cy]
                    if d >= 0:
                        p.fillRect(QRectF(x0 + (cy - 1) * cell, y0 + (cx - 1) * cell, cell, cell),
                                   _heat_color(d / self.max_dist, 95))

        # cells the robot has not read yet (hatched), once it has read some
        if self.visited:
            p.setPen(Qt.PenStyle.NoPen)
            p.setBrush(QBrush(C_UNSEEN, Qt.BrushStyle.BDiagPattern))
            for cx in range(1, CELLS + 1):
                for cy in range(1, CELLS + 1):
                    if (cx, cy) not in self.visited:
                        p.drawRect(QRectF(x0 + (cy - 1) * cell, y0 + (cx - 1) * cell, cell, cell))

        # start / goal cells
        for (cx, cy), col in ((self.start, C_START), (self.goal, C_GOAL)):
            if 1 <= cx <= CELLS and 1 <= cy <= CELLS:
                r = QRectF(x0 + (cy - 1) * cell, y0 + (cx - 1) * cell, cell, cell).adjusted(3, 3, -3, -3)
                fill = QColor(col)
                fill.setAlpha(70)
                p.setPen(QPen(col, max(1.5, cell * 0.05)))
                p.setBrush(fill)
                p.drawRoundedRect(r, cell * 0.12, cell * 0.12)

        # trail
        trail_pts = list(self.trail)
        if self.live and trail_pts:
            trail_pts.append(self.live[:2])          # up to where the robot really is now
        if self.show_trail and len(trail_pts) > 1:
            col = QColor(C_TRAIL)
            col.setAlpha(150)
            pen = QPen(col, max(2.0, cell * 0.09))
            pen.setCapStyle(Qt.PenCapStyle.RoundCap)
            pen.setJoinStyle(Qt.PenJoinStyle.RoundJoin)
            p.setPen(pen)
            p.setBrush(Qt.BrushStyle.NoBrush)
            p.drawPolyline(QPolygonF([self._center(cx, cy, x0, y0, cell) for cx, cy in trail_pts]))

        # planned path
        if self.show_path and len(self.path_cells) > 1:
            pts = QPolygonF([self._center(cx, cy, x0, y0, cell) for cx, cy in self.path_cells])
            glow = QColor(C_PATH)
            glow.setAlpha(60)
            for color, width in ((glow, cell * 0.34), (C_PATH, cell * 0.14)):
                pen = QPen(color, max(2.0, width))
                pen.setCapStyle(Qt.PenCapStyle.RoundCap)
                pen.setJoinStyle(Qt.PenJoinStyle.RoundJoin)
                p.setPen(pen)
                p.setBrush(Qt.BrushStyle.NoBrush)
                p.drawPolyline(pts)
            p.setPen(Qt.PenStyle.NoPen)
            p.setBrush(C_PATH)
            end = self._center(*self.path_cells[-1], x0, y0, cell)
            p.drawEllipse(end, cell * 0.16, cell * 0.16)

        # live route robot -> goal (dashed lime, on top of the planned path)
        if self.show_route and len(self.route) > 1:
            cells = self.route
            if self.live:                            # start the line at the robot, not the cell centre
                cells = [self.live[:2]] + self.route[1:]
            pts = QPolygonF([self._center(cx, cy, x0, y0, cell) for cx, cy in cells])
            glow = QColor(C_ROUTE)
            glow.setAlpha(55)
            pen = QPen(glow, max(4.0, cell * 0.30))
            pen.setCapStyle(Qt.PenCapStyle.RoundCap)
            pen.setJoinStyle(Qt.PenJoinStyle.RoundJoin)
            p.setPen(pen)
            p.setBrush(Qt.BrushStyle.NoBrush)
            p.drawPolyline(pts)
            pen = QPen(C_ROUTE, max(2.0, cell * 0.09))
            pen.setStyle(Qt.PenStyle.CustomDashLine)
            pen.setDashPattern([2.2, 1.6])
            pen.setCapStyle(Qt.PenCapStyle.RoundCap)
            pen.setJoinStyle(Qt.PenJoinStyle.RoundJoin)
            p.setPen(pen)
            p.drawPolyline(pts)
            end = self._center(*self.route[-1], x0, y0, cell)
            p.setPen(QPen(C_ROUTE, max(1.5, cell * 0.06)))
            p.drawEllipse(end, cell * 0.24, cell * 0.24)

        # goto preview: route to the picked cell (green = seen cells, amber dashed = explore)
        if self.preview:
            target, pcells, n_known, _planned = self.preview
            if len(pcells) > 1:
                sure = pcells[:max(n_known, 1)]
                new = pcells[max(n_known, 1) - 1:]
                for part, col, dashed in ((sure, C_SURE, False), (new, C_NEW, True)):
                    if len(part) < 2:
                        continue
                    pts = QPolygonF([self._center(cx, cy, x0, y0, cell) for cx, cy in part])
                    glow = QColor(col)
                    glow.setAlpha(55)
                    pen = QPen(glow, max(4.0, cell * 0.32))
                    pen.setCapStyle(Qt.PenCapStyle.RoundCap)
                    pen.setJoinStyle(Qt.PenJoinStyle.RoundJoin)
                    p.setPen(pen)
                    p.setBrush(Qt.BrushStyle.NoBrush)
                    p.drawPolyline(pts)
                    pen = QPen(col, max(2.0, cell * 0.11))
                    if dashed:
                        pen.setStyle(Qt.PenStyle.CustomDashLine)
                        pen.setDashPattern([2.0, 1.4])
                    pen.setCapStyle(Qt.PenCapStyle.RoundCap)
                    pen.setJoinStyle(Qt.PenJoinStyle.RoundJoin)
                    p.setPen(pen)
                    p.drawPolyline(pts)

        # distance numbers (after trail / path so they stay readable)
        if self.show_dist:
            f = QFont("Ubuntu Sans Mono")
            f.setStyleHint(QFont.StyleHint.Monospace)
            f.setPixelSize(max(7, int(cell * 0.30)))
            p.setFont(f)
            shadow = QColor(0, 0, 0, 200)
            col = QColor(C_DIST)
            col.setAlpha(235 if self.show_heat else 175)
            for cx in range(1, CELLS + 1):
                for cy in range(1, CELLS + 1):
                    d = self.dist[cx][cy]
                    if d < 0:
                        continue
                    r = QRectF(x0 + (cy - 1) * cell, y0 + (cx - 1) * cell, cell, cell)
                    p.setPen(shadow)
                    p.drawText(r.translated(1, 1), Qt.AlignmentFlag.AlignCenter, str(d))
                    p.setPen(col)
                    p.drawText(r, Qt.AlignmentFlag.AlignCenter, str(d))

        # walls
        known = QPen(C_WALL, max(2.0, cell * 0.10))
        known.setCapStyle(Qt.PenCapStyle.SquareCap)
        unknown = QPen(C_WALL_UNKNOWN, max(1.0, cell * 0.035))
        unknown.setStyle(Qt.PenStyle.CustomDashLine)
        unknown.setDashPattern([3, 3])
        for i in range(MAZE_DIM):
            for j in range(MAZE_DIM):
                v = self.grid[i][j]
                if i % 2 == 0 and j % 2 == 1:        # horizontal slot
                    if v not in (M_HWALL, M_HUNKNOWN):
                        continue
                    y = y0 + (i // 2) * cell
                    xa = x0 + (j // 2) * cell
                    a, b = QPointF(xa, y), QPointF(xa + cell, y)
                elif i % 2 == 1 and j % 2 == 0:      # vertical slot
                    if v not in (M_VWALL, M_VUNKNOWN):
                        continue
                    x = x0 + (j // 2) * cell
                    ya = y0 + (i // 2) * cell
                    a, b = QPointF(x, ya), QPointF(x, ya + cell)
                else:
                    continue
                p.setPen(known if v in (M_HWALL, M_VWALL) else unknown)
                p.drawLine(a, b)

        # posts
        ps = max(2.0, cell * 0.10)
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(C_POST)
        for i in range(CELLS + 1):
            for j in range(CELLS + 1):
                p.drawRect(QRectF(x0 + j * cell - ps / 2, y0 + i * cell - ps / 2, ps, ps))

        # goto target (picked, or the one the robot is running to) and hover in pick mode
        if self.pick_mode and self.hover:
            hx, hy = self.hover
            col = QColor(C_TARGET)
            col.setAlpha(60)
            p.setPen(QPen(C_TARGET, max(1.5, cell * 0.05), Qt.PenStyle.DashLine))
            p.setBrush(col)
            p.drawRoundedRect(QRectF(x0 + (hy - 1) * cell, y0 + (hx - 1) * cell, cell, cell)
                              .adjusted(2, 2, -2, -2), cell * 0.12, cell * 0.12)
        marks = []
        if self.preview:
            marks.append((self.preview[0], self.preview[3] and len(self.preview[1]) == 0))
        if self.run_target and (not self.preview or self.preview[0] != self.run_target):
            marks.append((self.run_target, False))
        for (tx, ty), bad in marks:
            if not (1 <= tx <= CELLS and 1 <= ty <= CELLS):
                continue
            c = self._center(tx, ty, x0, y0, cell)
            col = C_BAD if bad else C_TARGET
            r = cell * 0.30
            p.setBrush(Qt.BrushStyle.NoBrush)
            p.setPen(QPen(QColor(0, 0, 0, 160), max(3.0, cell * 0.12)))
            p.drawEllipse(c, r, r)
            p.setPen(QPen(col, max(2.0, cell * 0.07)))
            p.drawEllipse(c, r, r)
            if bad:
                k = r * 0.65
                p.drawLine(c + QPointF(-k, -k), c + QPointF(k, k))
                p.drawLine(c + QPointF(-k, k), c + QPointF(k, -k))
            else:
                for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                    p.drawLine(c + QPointF(dx * r * 0.55, dy * r * 0.55), c + QPointF(dx * r * 1.35, dy * r * 1.35))
                p.setPen(Qt.PenStyle.NoPen)
                p.setBrush(col)
                p.drawEllipse(c, r * 0.22, r * 0.22)

        # robot
        if self.robot:
            cx, cy, hd = self.robot
            angle = hd * 90.0
            if self.live:
                cx, cy, angle = self.live
            c = self._center(cx, cy, x0, y0, cell)
            p.save()
            p.translate(c)
            p.rotate(angle)              # 0 = NORTH (up), clockwise
            s = cell * 0.36
            body = QPainterPath()
            body.moveTo(0, -s)
            body.lineTo(s * 0.78, s * 0.72)
            body.lineTo(0, s * 0.36)
            body.lineTo(-s * 0.78, s * 0.72)
            body.closeSubpath()
            halo = QColor(C_ROBOT)
            halo.setAlpha(70)
            p.setPen(Qt.PenStyle.NoPen)
            p.setBrush(halo)
            p.drawEllipse(QPointF(0, 0), s * 1.25, s * 1.25)
            p.setPen(QPen(QColor("#FFFFFF"), max(1.2, cell * 0.04)))
            p.setBrush(C_ROBOT)
            p.drawPath(body)
            p.restore()

        # axis labels: cx on the left (rows), cy on top (columns)
        f = QFont()
        f.setPixelSize(max(9, min(13, int(cell * 0.32))))
        p.setFont(f)
        p.setPen(C_LABEL)
        for k in range(1, CELLS + 1):
            p.drawText(QRectF(x0 + (k - 1) * cell, y0 - self.LABEL_BAND, cell, self.LABEL_BAND - 4),
                       Qt.AlignmentFlag.AlignHCenter | Qt.AlignmentFlag.AlignBottom, str(k))
            p.drawText(QRectF(x0 - self.LABEL_BAND, y0 + (k - 1) * cell, self.LABEL_BAND - 5, cell),
                       Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter, str(k))
        p.drawText(QRectF(x0 - self.LABEL_BAND, y0 - self.LABEL_BAND, self.LABEL_BAND, self.LABEL_BAND),
                   Qt.AlignmentFlag.AlignCenter, "cx\\cy")
        # outer frame
        p.setPen(QPen(QColor(255, 255, 255, 18), 1))
        p.setBrush(Qt.BrushStyle.NoBrush)
        p.drawRect(QRectF(x0 - 0.5, y0 - 0.5, side + 1, side + 1))
        p.end()
