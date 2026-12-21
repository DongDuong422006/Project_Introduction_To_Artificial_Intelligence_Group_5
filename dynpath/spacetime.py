"""
spacetime.py - MỨC 2: vật cản động có quỹ đạo BIẾT TRƯỚC -> A* không-thời-gian (ST-A*).

Vì sao có file này?
  Với vật cản chuyển động, "ô này có đi được không" phụ thuộc THỜI ĐIỂM. A* thường
  coi bản đồ là một ảnh chụp tĩnh nên có thể dẫn robot vào đúng ô mà 3 bước sau vật
  cản mới tới. Giải pháp chuẩn: mở rộng trạng thái từ (ô) thành (ô, t) và thêm hành
  động ĐỨNG CHỜ (wait) - nhiều khi chờ một nhịp rẻ hơn đi vòng cả đoạn dài.

Mô hình thời gian rời rạc: mỗi tick robot làm đúng một việc (đi 8 hướng hoặc chờ),
mọi hành động tốn 1 tick -> mục tiêu là tối thiểu hoá THỜI GIAN đến đích.
Vì thế lưới ở Mức 2 dùng diag_cost = 1 (đi chéo cũng mất 1 tick).

Hai loại va chạm phải kiểm tra:
  1. Va chạm đỉnh: sau khi cả hai di chuyển, robot và vật cản cùng ở một ô.
  2. Va chạm cạnh (hoán đổi): robot đi u->v trong lúc vật cản đi v->u (hai bên
     "xuyên qua nhau" giữa hai tick mà kiểm tra đỉnh không phát hiện).

Heuristic: khoảng cách ngắn nhất trên bản đồ tường (bỏ qua vật cản động). Đây là cận dưới
của thời gian thật, nên vẫn admissible; đồng thời "thật" hơn Chebyshev nên mở rộng ít nút hơn.
"""
import heapq
import math
import time

from .astar import dijkstra_map, astar, SearchResult
from .grid import Grid


class PatrolObstacle:
    """Vật cản đi qua lại (ping-pong) dọc một đoạn đường cho trước."""

    def __init__(self, cells, phase=0):
        self.cells = list(cells)
        self.L = len(self.cells)
        self.period = max(1, 2 * (self.L - 1))
        self.phase = phase

    def pos(self, t):
        k = (t + self.phase) % self.period
        if k >= self.L:
            k = self.period - k
        return self.cells[k]


class Schedule:
    """Bảng chiếm chỗ occ[t] (tập ô bị chiếm) và moves[t] (các cặp a->b vật cản đi trong tick t)."""

    def __init__(self, obstacles, horizon):
        self.T = horizon
        self.occ, self.moves = [], []
        for t in range(horizon + 2):
            self.occ.append({o.pos(t) for o in obstacles})
        for t in range(horizon + 1):
            self.moves.append({(o.pos(t), o.pos(t + 1)) for o in obstacles
                               if o.pos(t) != o.pos(t + 1)})

    def collides(self, u, v, t):
        """Robot đi u -> v (v == u nghĩa là chờ) trong tick t -> t+1 có va chạm không?"""
        if v in self.occ[t + 1]:
            return True
        if u != v and (v, u) in self.moves[t]:
            return True
        return False


def make_patrols(grid, rng, n, length=(4, 9), avoid=()):
    """Sinh n vật cản tuần tra: chọn đoạn thẳng (ngang/dọc) toàn ô trống."""
    obs, tries = [], 0
    while len(obs) < n and tries < 5000:
        tries += 1
        L = rng.randint(*length)
        r, c = rng.randrange(grid.h), rng.randrange(grid.w)
        if rng.random() < 0.5:
            cells = [(r, c + i) for i in range(L)]
        else:
            cells = [(r + i, c) for i in range(L)]
        if any(not (0 <= a < grid.h and 0 <= b < grid.w) for a, b in cells):
            continue
        ids = [a * grid.w + b for a, b in cells]
        if any(grid.b[u] for u in ids):
            continue
        o = PatrolObstacle(ids, phase=rng.randrange(2 * (L - 1)))
        if o.pos(0) in avoid:
            continue
        obs.append(o)
    return obs


def st_astar(grid, start, goal, schedule, h_map=None, t_max=None):
    """A* trên không gian (ô, t). Trả SearchResult; path là chuỗi ô theo từng tick
    (ô lặp lại nghĩa là robot đứng chờ)."""
    t0 = time.perf_counter()
    T = schedule.T if t_max is None else min(t_max, schedule.T)
    if not (0 <= start < grid.n and 0 <= goal < grid.n) or grid.b[start] or grid.b[goal] or start in schedule.occ[0]:
        return SearchResult([], math.inf, 0, 0, time.perf_counter() - t0, max_open=0, states_stored=0)
    if h_map is None:
        if grid.diagonal and grid.diag_cost != 1.0:
            h_grid = Grid(grid.h, grid.w, grid.b, diagonal=grid.diagonal, diag_cost=1.0)
            h_map = dijkstra_map(h_grid, goal)
        else:
            h_map = dijkstra_map(grid, goal)
    if h_map[start] > T:
        return SearchResult([], math.inf, 0, 0, time.perf_counter() - t0, max_open=0, states_stored=0)
    s0 = (start, 0)
    parent = {s0: None}
    h0 = h_map[start]
    # (f, h, t, u): hoà f thì ưu tiên h nhỏ hơn (gần đích hơn) -> ít nút mở rộng hơn
    open_list = [(h0, h0, 0, start)]
    expansions, generated, max_open = 0, 1, 1
    while open_list:
        f, hu, t, u = heapq.heappop(open_list)
        expansions += 1
        if u == goal:
            path, st = [], (u, t)
            while st is not None:
                path.append(st[0])
                st = parent[st]
            path.reverse()
            return SearchResult(path, float(t), expansions, generated,
                                time.perf_counter() - t0,
                                max_open=max_open, states_stored=len(parent))
        if t >= T:
            continue
        # hành động chờ + các hướng đi
        cand = [u] + [v for v, _ in grid.neighbors(u)]
        for v in cand:
            if (v, t + 1) in parent or schedule.collides(u, v, t):
                continue
            hv = h_map[v]
            if t + 1 + hv > T:
                continue
            parent[(v, t + 1)] = (u, t)
            heapq.heappush(open_list, (t + 1 + hv, hv, t + 1, v))
            if len(open_list) > max_open:
                max_open = len(open_list)
            generated += 1
    return SearchResult([], math.inf, expansions, generated, time.perf_counter() - t0,
                        max_open=max_open, states_stored=len(parent))


# --------------------------------------------------------------------------
# Các baseline cho Mức 2 (đều thực thi trên cùng lịch vật cản `schedule`)
# --------------------------------------------------------------------------
def execute_open_loop(schedule, path):
    """Đếm số va chạm khi robot chạy theo đường đi cố định (không đổi ý)."""
    col = 0
    for t, (u, v) in enumerate(zip(path, path[1:])):
        if schedule.collides(u, v, t):
            col += 1
    return col


def baseline_static_astar(grid, start, goal, schedule):
    """Bỏ qua vật cản động khi lập kế hoạch (A* thuần trên tường)."""
    res = astar(grid, start, goal)
    col = execute_open_loop(schedule, res.path) if res.found else 0
    return res, col


def baseline_reactive_astar(grid, start, goal, schedule, max_ticks=None):
    """A* replanning KHÔNG dự đoán: mỗi tick coi các ô vật cản đang đứng là tường tĩnh,
    đi bước đầu tiên của đường tìm được. Không biết vật cản sắp đi đâu nên vẫn va chạm."""
    t0 = time.perf_counter()
    T = schedule.T if max_ticks is None else min(max_ticks, schedule.T)
    snap = grid.copy()
    u, t, col, exp, plans = start, 0, 0, 0, 0
    max_open, max_states = 0, 0
    path = [u]
    while u != goal and t < T:
        for c in schedule.occ[t]:
            snap.b[c] = True
        res = astar(snap, u, goal) if not snap.b[u] else None
        for c in schedule.occ[t]:
            snap.b[c] = grid.b[c]
        plans += 1
        if res is not None:
            exp += res.expansions
            if res.max_open > max_open:
                max_open = res.max_open
            if res.states_stored > max_states:
                max_states = res.states_stored
        if res is None or not res.found or len(res.path) < 2:
            v = u            # không có đường -> chờ
        else:
            v = res.path[1]
        if schedule.collides(u, v, t):
            col += 1
        u, t = v, t + 1
        path.append(u)
    ok = (u == goal)
    res = SearchResult(path if ok else [], float(t) if ok else math.inf, exp, plans,
                       time.perf_counter() - t0, max_open=max_open, states_stored=max_states)
    res.trajectory = path        # quỹ đạo đã đi, kể cả khi không tới đích (để phát lại trên web)
    return res, col
