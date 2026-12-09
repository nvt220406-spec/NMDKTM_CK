# maze.py - bản đồ mê cung, cập nhật tường, thuật toán loang (flood fill), đường chạy nhanh,
# lưu / đọc flash. Ánh xạ từ maze.h, maze_1.h, queues.h, profile.h (phần xây đường) và
# phần "ô đã thấy" của goto_target.h.
#
# Lưới maze[33][33] giữ nguyên quy ước của bản C++ (lưu phẳng trong bytearray, chỉ số i*33+j):
#   0 ô / tường mở, 1 cột, 2 tường dọc đã biết, 3 tường ngang đã biết,
#   4 tường dọc chưa biết, 5 tường ngang chưa biết. Ô logic (cx, cy) ở maze[2cx-1][2cy-1].
# Tường chưa biết được coi là MỞ khi loang (giả thiết lạc quan), như canMove() của bản C++.
#
# Để nhanh trên MicroPython, phép loang chạy trên 256 ô (không phải 1089 phần tử) với
# bảng láng giềng tính sẵn, và gói tường 136 byte cho HMI được cập nhật ngay khi một
# tường đổi (không phải đóng gói lại 544 tường mỗi lần gửi bản đồ).
from array import array
import struct
import config as C
import state as st
import protocol as P

N = C.MAZE_SIZE
SIZE = N * N
NORTH, EAST, SOUTH, WEST = 0, 1, 2, 3
DX = (-2, 0, 2, 0)              # dx[] / dy[] của bản C++ (bước 2 trong lưới 33x33)
DY = (0, 2, 0, -2)

maze = bytearray(SIZE)
walls = bytearray(P.WALL_BYTES)  # 544 tường x 2 bit, luôn khớp với maze
visited = bytearray(P.VISITED_BYTES)   # cellVisited: ô đã đọc tường, bit (cx-1)*16 + (cy-1)
dist = bytearray(256)            # khoảng cách loang theo ô, 255 = không tới được

_SLOTS = P.wall_slots()
_K = array("h", [-1] * SIZE)     # chỉ số maze -> thứ tự k trong gói tường
for _k, _idx in enumerate(_SLOTS):
    _K[_idx] = _k

# Bảng láng giềng: ô c, hướng d -> ô bên cạnh (-1 = ra ngoài) và chỉ số tường ở giữa.
NB = array("h", [-1] * 1024)
WI = array("h", [0] * 1024)
for _r in range(16):
    for _c in range(16):
        _mx, _my = 2 * _r + 1, 2 * _c + 1
        for _d in range(4):
            _nx, _ny = _mx + DX[_d], _my + DY[_d]
            _i = (_r * 16 + _c) * 4 + _d
            WI[_i] = (_mx + DX[_d] // 2) * N + (_my + DY[_d] // 2)
            if 0 <= _nx < N and 0 <= _ny < N:
                NB[_i] = ((_nx - 1) // 2) * 16 + (_ny - 1) // 2
_Q = bytearray(256)
_FF = bytes([255]) * 256


def cell_of(mx, my):
    """Toạ độ mảng (lẻ, lẻ) -> chỉ số ô 0..255."""
    return ((mx - 1) // 2) * 16 + (my - 1) // 2


# ----------------------------------------------------------------------------- ghi tường
def _set(idx, v):
    maze[idx] = v
    k = _K[idx]
    if k >= 0:
        code = 0 if v == 0 else (2 if v >= 4 else 1)
        b = k >> 2
        sh = (k & 3) * 2
        walls[b] = (walls[b] & (0xFF ^ (3 << sh))) | (code << sh)


def repack():
    """Đóng gói lại cả 544 tường (sau khi đổi hàng loạt)."""
    for i in range(P.WALL_BYTES):
        walls[i] = 0
    for k in range(len(_SLOTS)):
        code = P.wall_code(maze[_SLOTS[k]])
        walls[k >> 2] |= code << ((k & 3) * 2)


def wall_index(cx, cy, d):
    return WI[((cx - 1) * 16 + (cy - 1)) * 4 + d]


def set_wall(cx, cy, d):
    """update_frontWall / leftWall / rightWall: d là hướng tuyệt đối."""
    _set(wall_index(cx, cy, d), 3 if d == NORTH or d == SOUTH else 2)


def clear_wall(cx, cy, d):
    """clear_*Wall: chỉ xoá tường CHƯA BIẾT thành mở."""
    idx = wall_index(cx, cy, d)
    if maze[idx] == (5 if d == NORTH or d == SOUTH else 4):
        _set(idx, 0)


def update_front(cx, cy, h):
    set_wall(cx, cy, h)


def update_left(cx, cy, h):
    set_wall(cx, cy, (h + 3) % 4)


def update_right(cx, cy, h):
    set_wall(cx, cy, (h + 1) % 4)


def clear_front(cx, cy, h):
    clear_wall(cx, cy, h)


def clear_left(cx, cy, h):
    clear_wall(cx, cy, (h + 3) % 4)


def clear_right(cx, cy, h):
    clear_wall(cx, cy, (h + 1) % 4)


def get_walls4(cx, cy):
    """Bốn giá trị tường quanh ô (để lưu / khôi phục như saved[4] của exploreContinue)."""
    b = ((cx - 1) * 16 + (cy - 1)) * 4
    return [maze[WI[b + d]] for d in range(4)]


def put_walls4(cx, cy, vals):
    b = ((cx - 1) * 16 + (cy - 1)) * 4
    for d in range(4):
        _set(WI[b + d], vals[d])


def detect_update(ir, log, cx, cy, h):
    """detect_update_maze(): robot đứng ở tâm ô, đọc 16 mẫu mỗi cảm biến, so ngưỡng raw."""
    raw_l = ir.avg(C.IR_1, C.WALL_DETECT_SAMPLES)
    raw_f = ir.avg(C.IR_3, C.WALL_DETECT_SAMPLES)
    raw_r = ir.avg(C.IR_5, C.WALL_DETECT_SAMPLES)
    f = raw_f > C.WALL_DETECT_FRONT_RAW
    l = raw_l > C.WALL_DETECT_LEFT_RAW
    r = raw_r > C.WALL_DETECT_RIGHT_RAW
    if f:
        update_front(cx, cy, h)
    else:
        clear_front(cx, cy, h)
    if l:
        update_left(cx, cy, h)
    else:
        clear_left(cx, cy, h)
    if r:
        update_right(cx, cy, h)
    else:
        clear_right(cx, cy, h)
    log("WALLS cell %d,%d h %s: L %s (%d), F %s (%d), R %s (%d)" % (
        cx, cy, "NESW"[h], "wall" if l else "open", raw_l, "wall" if f else "open", raw_f,
        "wall" if r else "open", raw_r))


# ----------------------------------------------------------------------------- loang
def can_move(cx, cy, d):
    """canMove() từ ô (cx, cy) theo hướng d: không ra ngoài, không có tường đã biết."""
    i = ((cx - 1) * 16 + (cy - 1)) * 4 + d
    if NB[i] < 0:
        return False
    w = maze[WI[i]]
    return w != 2 and w != 3


def flood(gmx, gmy):
    """floodFill(goal): BFS từ ô đích, tường chưa biết coi như mở. dist[] theo ô."""
    d = dist
    m = maze
    nb = NB
    wi = WI
    q = _Q
    d[:] = _FF
    g = cell_of(gmx, gmy)
    d[g] = 0
    q[0] = g
    head = 0
    tail = 1
    while head < tail:
        c = q[head]
        head += 1
        nd = d[c] + 1
        b = c << 2
        for k in range(b, b + 4):
            n = nb[k]
            if n >= 0 and d[n] == 255:
                w = m[wi[k]]
                if w != 2 and w != 3:
                    d[n] = nd
                    q[tail] = n
                    tail += 1


def dist_at(cx, cy):
    """dist của ô logic, -1 nếu không tới được (như dist[][] < 0 của bản C++)."""
    v = dist[(cx - 1) * 16 + (cy - 1)]
    return -1 if v == 255 else v


def choose_best(cx, cy, h):
    """chooseBestDirection(): hướng tới ô láng giềng có dist nhỏ nhất, bằng nhau thì ưu tiên đi thẳng."""
    c = ((cx - 1) * 16 + (cy - 1)) * 4
    best = 9999
    bd = h
    for d in range(4):
        n = NB[c + d]
        if n < 0:
            continue
        w = maze[WI[c + d]]
        if w == 2 or w == 3:
            continue
        v = dist[n]
        if v == 255:
            continue
        if v < best:
            best = v
            bd = d
        elif v == best and d == h:
            bd = d
    return bd


def finalize_unknown():
    """finalizeUnknownWalls(): mọi tường chưa biết -> có tường (cho chạy nhanh)."""
    m = maze
    for i in range(SIZE):
        v = m[i]
        if v == 4:
            m[i] = 2
        elif v == 5:
            m[i] = 3
    repack()


def reset_default():
    """Lưới mặc định maze_default: tường biên đã biết, tường trong chưa biết."""
    m = maze
    for i in range(N):
        for j in range(N):
            if i % 2 == 0 and j % 2 == 0:
                v = 1
            elif i % 2 == 0:
                v = 3 if i == 0 or i == N - 1 else 5
            elif j % 2 == 0:
                v = 2 if j == 0 or j == N - 1 else 4
            else:
                v = 0
            m[i * N + j] = v
    dist[:] = _FF
    repack()


# ----------------------------------------------------------------------------- ô đã thấy (goto)
def cell_in_maze(x, y):
    return 1 <= x <= 16 and 1 <= y <= 16


def cell_seen(x, y):
    if not cell_in_maze(x, y):
        return False
    i = (x - 1) * 16 + (y - 1)
    return (visited[i >> 3] >> (i & 7)) & 1 == 1


def mark_visited(x, y):
    if cell_in_maze(x, y):
        i = (x - 1) * 16 + (y - 1)
        visited[i >> 3] |= 1 << (i & 7)


def clear_visited():
    for i in range(P.VISITED_BYTES):
        visited[i] = 0


def any_seen():
    for b in visited:
        if b:
            return True
    return False


def restore_unseen():
    """restoreUnseenWalls(): tường trong không cạnh ô nào đã thấy -> chưa biết lại."""
    n = 0
    for r in range(1, 16):
        for c in range(1, 17):
            idx = (2 * r) * N + 2 * c - 1
            if maze[idx] == 3 and not cell_seen(r, c) and not cell_seen(r + 1, c):
                _set(idx, 5)
                n += 1
    for r in range(1, 17):
        for c in range(1, 16):
            idx = (2 * r - 1) * N + 2 * c
            if maze[idx] == 2 and not cell_seen(r, c) and not cell_seen(r, c + 1):
                _set(idx, 4)
                n += 1
    return n


# ----------------------------------------------------------------------------- flash
_HDR = "<IIiii"                  # valid, version, goal x, goal y, maze size
_VALID = 0x4D415A45              # "MAZE"


def save_flash():
    """saveMazeToFlash(): ghi tệp tạm rồi đổi tên (không hỏng tệp cũ nếu mất điện giữa chừng)."""
    try:
        import os
        tmp = C.MAP_FILE + ".tmp"
        with open(tmp, "wb") as f:
            f.write(struct.pack(_HDR, _VALID, C.MAP_VERSION, st.goal_x2, st.goal_y2, N))
            f.write(maze)
            f.write(visited)
        try:
            os.remove(C.MAP_FILE)
        except OSError:
            pass
        os.rename(tmp, C.MAP_FILE)
        return True
    except OSError:
        return False


def load_flash(log):
    """loadMazeFromFlash(): kiểm tra phiên bản, ô đích, kích thước như bản C++."""
    try:
        with open(C.MAP_FILE, "rb") as f:
            data = f.read()
    except OSError:
        log("FLASH: no valid map")
        return False
    hs = struct.calcsize(_HDR)
    if len(data) < hs:
        log("FLASH: no valid map")
        return False
    valid, ver, gx, gy, msize = struct.unpack(_HDR, data[:hs])
    if valid != _VALID:
        log("FLASH: no valid map")
        return False
    if ver != C.MAP_VERSION:
        log("FLASH: version mismatch")
        return False
    if gx != st.goal_x2 or gy != st.goal_y2:
        log("FLASH: goal mismatch")
        return False
    if msize != N:
        log("FLASH: maze size mismatch")
        return False
    body = data[hs:]
    if len(body) < SIZE:
        log("FLASH: maze bytes mismatch")
        return False
    maze[:] = body[:SIZE]
    vis = body[SIZE:SIZE + P.VISITED_BYTES]
    if len(vis) == P.VISITED_BYTES:
        visited[:] = vis
    else:
        for i in range(P.VISITED_BYTES):
            visited[i] = 0xFF
        log("FLASH: no visited cells stored, all cells count as seen.")
    repack()
    log("FLASH: map loaded OK")
    return True


def clear_flash(log):
    try:
        import os
        os.remove(C.MAP_FILE)
    except OSError:
        pass
    log("FLASH: cleared")


# ----------------------------------------------------------------------------- đường chạy nhanh
def build_planned_path(smx, smy, sh, gmx, gmy):
    """buildPlannedPath(): loang từ đích, đi theo dist giảm dần, ghi F / L / R (tối đa 255 ký tự)."""
    st.planned_path = ""
    flood(gmx, gmy)
    if dist[cell_of(smx, smy)] == 255:
        return False
    out = []
    x = (smx + 1) // 2
    y = (smy + 1) // 2
    gx = (gmx + 1) // 2
    gy = (gmy + 1) // 2
    h = sh
    guard = 0
    ok = True
    while not (x == gx and y == gy) and guard < 200:
        nh = choose_best(x, y, h)
        if not can_move(x, y, nh) or dist[NB[((x - 1) * 16 + (y - 1)) * 4 + nh]] == 255:
            ok = False
            break
        diff = (nh - h + 4) % 4
        if diff == 1:
            out.append("R")
        elif diff == 3:
            out.append("L")
        elif diff == 2:
            out.append("RR")
        out.append("F")
        if nh == NORTH:
            x -= 1
        elif nh == SOUTH:
            x += 1
        elif nh == EAST:
            y += 1
        else:
            y -= 1
        h = nh
        guard += 1
    st.planned_path = "".join(out)[:255]
    return ok and x == gx and y == gy


def print_path_compact(log):
    p = st.planned_path
    log("PATH RAW: " + p)
    parts = []
    i = 0
    n = len(p)
    while i < n:
        if p[i] == "F":
            j = i
            while j < n and p[j] == "F":
                j += 1
            parts.append("%dF" % (j - i))
            i = j
        else:
            parts.append(p[i])
            i += 1
    log("PATH COMPACT: " + " ".join(parts) + " ")


reset_default()
