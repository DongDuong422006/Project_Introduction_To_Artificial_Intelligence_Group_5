"""
grid.py - Bản đồ lưới 2D, các bộ sinh bản đồ và bộ đọc bản đồ chuẩn MovingAI.

Vì sao có file này?
  Mọi thuật toán (A*, LPA*, D* Lite, ST-A*) đều cần MỘT định nghĩa thống nhất về
  "đồ thị": ô nào đi được, chi phí một bước là bao nhiêu. Gom hết vào lớp Grid để
  các thuật toán so sánh trên CÙNG một mô hình -> kết quả so sánh mới công bằng.

Quy ước:
  * Ô được đánh số nguyên u = r * w + c (nhanh hơn tuple, dùng được làm khoá dict).
  * Di chuyển 4 hướng chi phí 1; 4 hướng chéo chi phí `diag_cost` (mặc định sqrt(2)).
  * KHÔNG cắt góc: đi chéo chỉ hợp lệ khi cả hai ô "vai" kề cạnh đều trống
    (robot có kích thước thật không thể lách qua khe giữa hai tường chéo nhau).
  * Đồ thị vô hướng và đối xứng: succ(u) == pred(u). Tính chất này được
    LPA*/D* Lite khai thác để không cần lưu danh sách tiền nhiệm.
"""
import math
import random
from collections import deque

SQRT2 = math.sqrt(2.0)
DIRS4 = [(-1, 0), (1, 0), (0, -1), (0, 1)]
DIAGS = [(-1, -1), (-1, 1), (1, -1), (1, 1)]


from functools import lru_cache


@lru_cache(maxsize=2)
def _geometry(h, w):
    """Immutable adjacency shared by grids with identical dimensions."""
    result = []
    for u in range(h * w):
        r, c = divmod(u, w)
        cardinal = tuple((r+dr)*w+c+dc for dr, dc in DIRS4
                         if 0 <= r+dr < h and 0 <= c+dc < w)
        diagonal = tuple(((r+dr)*w+c+dc, r*w+c+dc, (r+dr)*w+c)
                         for dr, dc in DIAGS
                         if 0 <= r+dr < h and 0 <= c+dc < w)
        result.append((cardinal, diagonal))
    return tuple(result)


class Grid:
    def __init__(self, h, w, blocked=None, diagonal=True, diag_cost=SQRT2):
        self.h, self.w = h, w
        self.n = h * w
        self.b = list(blocked) if blocked is not None else [False] * (h * w)
        self.diagonal = diagonal
        self.diag_cost = diag_cost
        self._geometry = _geometry(h, w)

    # ---------- tiện ích toạ độ ----------
    def idx(self, r, c):
        return r * self.w + c

    def rc(self, u):
        return divmod(u, self.w)

    def copy(self):
        return Grid(self.h, self.w, self.b, self.diagonal, self.diag_cost)

    def free_cells(self):
        return [u for u in range(self.n) if not self.b[u]]

    # ---------- đồ thị ----------
    def neighbors(self, u):
        """Return legal edges; cache geometry only, never obstacle state."""
        b = self.b
        if b[u]:
            return []
        edges = self._geometry[u]
        out = [(v, 1.0) for v in edges[0] if not b[v]]
        if self.diagonal:
            out.extend((v, self.diag_cost) for v, a, c in edges[1]
                       if not b[v] and not b[a] and not b[c])
        return out

    def is_valid_move(self, u, v):
        """Check a single edge, including diagonal shoulder cells."""
        if not (0 <= u < self.n and 0 <= v < self.n):
            return False
        b, w = self.b, self.w
        if b[u] or b[v]:
            return False
        ur, uc = divmod(u, w)
        vr, vc = divmod(v, w)
        dr, dc = abs(ur - vr), abs(uc - vc)
        if dr + dc == 1:
            return True
        return (self.diagonal and dr == dc == 1
                and not b[ur * w + vc] and not b[vr * w + uc])

    def cost(self, u, v):
        ur, uc = divmod(u, self.w)
        vr, vc = divmod(v, self.w)
        return 1.0 if (ur == vr or uc == vc) else self.diag_cost

    def around(self, u):
        """Ô u và tối đa 8 ô xung quanh (dùng khi ô u đổi trạng thái:
        mọi cạnh bị ảnh hưởng đều có đầu mút nằm trong tập này)."""
        r, c = divmod(u, self.w)
        res = []
        for dr in (-1, 0, 1):
            for dc in (-1, 0, 1):
                nr, nc = r + dr, c + dc
                if 0 <= nr < self.h and 0 <= nc < self.w:
                    res.append(nr * self.w + nc)
        return res

    # ---------- heuristic ----------
    def heuristic(self, name="octile"):
        w = self.w
        D2 = self.diag_cost if self.diagonal else None

        def octile(u, v):
            dx = abs(u % w - v % w)
            dy = abs(u // w - v // w)
            return dx + dy + (D2 - 2.0) * min(dx, dy)

        def manhattan(u, v):
            return abs(u % w - v % w) + abs(u // w - v // w)

        def euclid(u, v):
            return math.hypot(u % w - v % w, u // w - v // w)

        def chebyshev(u, v):
            return max(abs(u % w - v % w), abs(u // w - v // w))

        def zero(u, v):
            return 0.0

        table = {"octile": octile, "manhattan": manhattan, "euclid": euclid,
                 "chebyshev": chebyshev, "zero": zero}
        if not self.diagonal and name == "octile":
            return manhattan
        return table[name]


# --------------------------------------------------------------------------
# Bộ sinh bản đồ (mô phỏng 3 họ bản đồ trong bộ benchmark MovingAI:
# random-*, room-*, maze-*)
# --------------------------------------------------------------------------
def random_map(h, w, density, rng, **kw):
    blocked = [rng.random() < density for _ in range(h * w)]
    return Grid(h, w, blocked, **kw)


def rooms_map(h, w, rng, room=8, **kw):
    """Các phòng vuông cạnh `room`, ngăn bằng tường dày 1, mỗi bức tường có 1 cửa."""
    g = Grid(h, w, **kw)
    step = room + 1
    for r in range(h):
        for c in range(w):
            if r % step == room or c % step == room:
                g.b[r * w + c] = True
    # mở cửa
    for r0 in range(room, h, step):          # tường ngang
        for c0 in range(0, w, step):
            seg = [c for c in range(c0, min(c0 + room, w))]
            if seg:
                g.b[r0 * w + rng.choice(seg)] = False
    for c0 in range(room, w, step):          # tường dọc
        for r0 in range(0, h, step):
            seg = [r for r in range(r0, min(r0 + room, h))]
            if seg:
                g.b[rng.choice(seg) * w + c0] = False
    return g


def maze_map(h, w, rng, braid=0.15, **kw):
    """Mê cung hành lang rộng 1 (recursive backtracker) + `braid` tỉ lệ tường bị
    đục thêm để tạo vòng (nếu không có vòng thì chỉ có 1 đường đi -> không có gì để lập kế hoạch lại)."""
    h -= (h % 2 == 0)
    w -= (w % 2 == 0)
    g = Grid(h, w, [True] * (h * w), **kw)
    stack = [(1, 1)]
    g.b[1 * w + 1] = False
    while stack:
        r, c = stack[-1]
        opts = []
        for dr, dc in ((-2, 0), (2, 0), (0, -2), (0, 2)):
            nr, nc = r + dr, c + dc
            if 0 < nr < h - 1 and 0 < nc < w - 1 and g.b[nr * w + nc]:
                opts.append((nr, nc, dr, dc))
        if not opts:
            stack.pop()
            continue
        nr, nc, dr, dc = rng.choice(opts)
        g.b[(r + dr // 2) * w + (c + dc // 2)] = False
        g.b[nr * w + nc] = False
        stack.append((nr, nc))
    # đục thêm tường để có vòng
    walls = [(r, c) for r in range(1, h - 1) for c in range(1, w - 1)
             if g.b[r * w + c] and ((r % 2 == 1) != (c % 2 == 1))]
    rng.shuffle(walls)
    for r, c in walls[: int(len(walls) * braid)]:
        g.b[r * w + c] = False
    return g


def load_movingai(path, **kw):
    """Đọc file .map của MovingAI (dữ liệu mở: https://movingai.com/benchmarks/grids.html)."""
    with open(path) as f:
        lines = [ln.rstrip("\n") for ln in f]
    h = int(lines[1].split()[1])
    w = int(lines[2].split()[1])
    rows = lines[4:4 + h]
    g = Grid(h, w, **kw)
    for r, row in enumerate(rows):
        for c, ch in enumerate(row[:w]):
            # '.', 'G', 'S' đi được; '@', 'O', 'T', 'W' là vật cản
            g.b[r * w + c] = ch in "@OTW"
    return g


# --------------------------------------------------------------------------
# Thành phần liên thông và chọn cặp (start, goal)
# --------------------------------------------------------------------------
def components(grid):
    comp = [-1] * grid.n
    sizes = []
    for s in range(grid.n):
        if grid.b[s] or comp[s] != -1:
            continue
        cid = len(sizes)
        comp[s] = cid
        q = deque([s])
        cnt = 0
        while q:
            u = q.popleft()
            cnt += 1
            for v, _ in grid.neighbors(u):
                if comp[v] == -1:
                    comp[v] = cid
                    q.append(v)
        sizes.append(cnt)
    return comp, sizes


def sample_pair(grid, rng, min_frac=0.5, tries=2000):
    """Chọn (start, goal) cùng thành phần liên thông lớn nhất và cách xa nhau
    (>= min_frac * (h + w)/2 theo heuristic) để bài toán đủ khó."""
    comp, sizes = components(grid)
    big = max(range(len(sizes)), key=lambda i: sizes[i])
    cells = [u for u in range(grid.n) if comp[u] == big]
    H = grid.heuristic("octile")
    need = min_frac * (grid.h + grid.w) / 2.0
    best = None
    for _ in range(tries):
        s, t = rng.choice(cells), rng.choice(cells)
        d = H(s, t)
        if d >= need:
            return s, t
        if best is None or d > best[0]:
            best = (d, s, t)
    return best[1], best[2]


def make_map(kind, rng, size=64, **kw):
    if kind.startswith("random"):
        dens = float(kind.split("-")[1]) / 100.0 if "-" in kind else 0.2
        return random_map(size, size, dens, rng, **kw)
    if kind == "rooms":
        return rooms_map(size, size, rng, **kw)
    if kind == "maze":
        return maze_map(size, size, rng, **kw)
    raise ValueError(kind)
