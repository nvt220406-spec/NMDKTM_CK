"""Continuous robot pose between map packets, from the 20 Hz telemetry.

The robot sends PacketMapState only at cell centres (after reading walls,
after a move). Inside a move or turn it already sends PacketTelemetry every
50 ms with d_mm (encoder distance of the current move) and the gyro yaw, so
the HMI can place the robot anywhere on the floor with no extra radio data:

    position = cell of the last map packet + d along the current heading
    arrow    = heading from the gyro yaw (turns rotate smoothly)

Pure Python (no Qt). Coordinates are floats in cell units: (row, col) with
the cell centre at integer values, like (cx, cy).
"""
from __future__ import annotations

import math

from floodfill import DIRS

CELL_CM = 25.0          # CELL_LEN_CM (config.h)
START_BACK_CM = 7.5     # V2_START_EXTRA_CM: the first move of a run starts against the back wall
FRESH_S = 0.3           # telemetry older than this is not "moving"
STALE_START_CM = 6.0    # a straight sample right after a map packet must start near d = 0

PHASE_STRAIGHT = 1
RUN_MODES = (1, 3, 5)      # EXPLORE, FAST RUN, GOTO


def _wrap(a: float) -> float:
    return (a + 180.0) % 360.0 - 180.0


class LivePose:
    def __init__(self):
        self.reset()

    def reset(self):
        self.base: tuple[int, int, int] | None = None   # last map packet (cx, cy, heading)
        self.mode: int | None = None
        self.offset: float | None = None   # screen angle = offset - yaw (0 = NORTH, clockwise)
        self.last_yaw: float | None = None
        self.last_tel_t: float | None = None
        self.first_move = False            # first straight of a run: starts 7.5 cm behind the centre
        self.await_new_move = False        # ignore a late sample of the move that just ended
        self.target: tuple[float, float, float] | None = None   # (row, col, screen angle)

    # ------------------------------------------------------------------ input
    def on_map(self, cx: int, cy: int, heading: int, mode: int, now: float,
               back_start: bool | None = None):
        """back_start: TP_FLAG_BACK_START from the robot (None = old firmware: guess
        that the first straight of a run starts against the back wall)."""
        run_start = mode in RUN_MODES and mode != self.mode
        if run_start:
            # v2Begin() zeroes the yaw just before this packet.
            self.offset = heading * 90.0
            self.last_yaw = 0.0
            self.first_move = True
        else:
            if self.base and (cx, cy) != self.base[:2]:
                self.first_move = False
            if self.moving(now):
                # Re-align the gyro frame to the maze heading at every cell centre.
                self.offset = heading * 90.0 + self.last_yaw
            elif self.offset is None:
                self.offset = heading * 90.0 + (self.last_yaw or 0.0)
        if back_start is not None:
            self.first_move = back_start
        self.mode = mode
        self.base = (cx, cy, heading)
        self.await_new_move = True
        self.target = (float(cx), float(cy), heading * 90.0)

    def on_telemetry(self, phase: int, d_mm: int, yaw_cdeg: int, now: float):
        self.last_yaw = yaw_cdeg / 100.0
        self.last_tel_t = now
        if self.base is None or self.offset is None:
            return
        cx, cy, _ = self.base
        angle = _wrap(self.offset - self.last_yaw)
        if phase != PHASE_STRAIGHT:
            self.target = (float(cx), float(cy), angle)
            return
        d_cm = d_mm / 10.0
        if self.await_new_move:
            if d_cm > STALE_START_CM:          # still the previous move (sent after the map packet)
                return
            self.await_new_move = False
        if self.first_move:
            d_cm -= START_BACK_CM
        h = int(round(angle / 90.0)) % 4
        dr, dc = DIRS[h]
        k = d_cm / CELL_CM
        self.target = (cx + dr * k, cy + dc * k, angle)

    def moving(self, now: float) -> bool:
        return self.last_tel_t is not None and now - self.last_tel_t < FRESH_S


class SmoothPose:
    """Displayed pose that eases toward the target every UI frame."""

    def __init__(self, rate: float = 0.45):
        self.rate = rate
        self.pose: tuple[float, float, float] | None = None

    def step(self, target: tuple[float, float, float] | None) -> bool:
        if target is None:
            changed = self.pose is not None
            self.pose = None
            return changed
        if self.pose is None or math.hypot(target[0] - self.pose[0], target[1] - self.pose[1]) > 3.0:
            self.pose = target                 # first pose, or a jump (new run): no glide
            return True
        r, c, a = self.pose
        k = self.rate
        da = _wrap(target[2] - a)
        new = (r + (target[0] - r) * k, c + (target[1] - c) * k, _wrap(a + da * k))
        if abs(new[0] - r) < 1e-4 and abs(new[1] - c) < 1e-4 and abs(da) < 0.05:
            return False
        self.pose = new
        return True
