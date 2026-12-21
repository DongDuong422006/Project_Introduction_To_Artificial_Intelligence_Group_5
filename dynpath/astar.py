"""
astar.py - A* và các biến thể "họ best-first" dùng làm nền tảng (Mức 1) và baseline.

Vì sao có file này?
  A* là điểm xuất phát của cả đề tài. Mọi thuật toán nâng cao (LPA*, D* Lite) đều
  là A* được "tái sử dụng kết quả cũ" nên phải có bản A* chuẩn để (a) kiểm chứng
  tính đúng đắn (chi phí của LPA*/D* Lite phải bằng chi phí A*), (b) làm mốc đếm
  số nút mở rộng.

Công thức:  f(n) = g(n) + w * h(n)
  w = 1, h = 0   -> Dijkstra       (tối ưu nhưng mở rộng rất nhiều nút)
  w = 1, h admissible -> A*        (tối ưu)
  w > 1          -> Weighted A*    (nhanh hơn, chi phí <= w * tối ưu)
  chỉ dùng h     -> Greedy Best-First (rất nhanh nhưng không đảm bảo tối ưu)
"""
import heapq
import math
import time
from dataclasses import dataclass, field

INF = math.inf


@dataclass
class SearchResult:
    path: list            # danh sách ô từ start đến goal ([] nếu không có đường)
    cost: float           # chi phí đường đi (inf nếu không có)
    expansions: int       # số lần một nút được lấy ra khỏi OPEN và mở rộng
    generated: int        # số lần đẩy vào OPEN
    time: float           # giây
    expanded: list = field(default_factory=list)   # các nút đã mở rộng (để vẽ vùng tìm kiếm)
    max_open: int = 0                              # kích thước cực đại của hàng đợi OPEN
    states_stored: int = 0                         # số trạng thái phân biệt đã lưu trong g/parent
    found: bool = field(init=False)

    def __post_init__(self):
        self.found = bool(self.path)


def astar(grid, start, goal, heuristic="octile", weight=1.0, greedy=False, record_expanded=True):
    """A* tổng quát. Cho phép mở rộng lại nút nếu tìm được g nhỏ hơn
    (cần thiết khi heuristic không nhất quán, ví dụ Manhattan trên lưới 8 hướng
    hoặc Weighted A*)."""
    t0 = time.perf_counter()
    H = grid.heuristic(heuristic)
    if not (0 <= start < grid.n and 0 <= goal < grid.n) or grid.b[start] or grid.b[goal]:
        return SearchResult([], INF, 0, 0, time.perf_counter() - t0, max_open=0, states_stored=0)
    g = {start: 0.0}
    parent = {start: None}
    h0 = H(start, goal)
    # (f, h, g_lúc_đẩy, nút): hoà f thì ưu tiên h nhỏ hơn (gần đích hơn) -> ít nút hơn
    open_list = [(h0 if greedy else weight * h0, h0, 0.0, start)]
    expansions, generated, max_open = 0, 1, 1
    found = False
    expanded = []
    while open_list:
        f, hu, gu, u = heapq.heappop(open_list)
        if gu > g[u] + 1e-12:          # bản ghi cũ (đã có g tốt hơn) -> bỏ
            continue
        expansions += 1
        if record_expanded:
            expanded.append(u)
        if u == goal:
            found = True
            break
        for v, c in grid.neighbors(u):
            ng = gu + c
            if ng < g.get(v, INF) - 1e-12:
                g[v] = ng
                parent[v] = u
                hv = H(v, goal)
                fv = hv if greedy else ng + weight * hv
                heapq.heappush(open_list, (fv, hv, ng, v))
                if len(open_list) > max_open:
                    max_open = len(open_list)
                generated += 1
    path = []
    if found:
        u = goal
        while u is not None:
            path.append(u)
            u = parent[u]
        path.reverse()
    return SearchResult(path, g[goal] if found else INF, expansions, generated,
                        time.perf_counter() - t0, expanded,
                        max_open=max_open, states_stored=len(g))


def dijkstra(grid, start, goal, record_expanded=True):
    return astar(grid, start, goal, heuristic="zero", record_expanded=record_expanded)


def greedy_best_first(grid, start, goal, heuristic="octile", record_expanded=True):
    return astar(grid, start, goal, heuristic=heuristic, greedy=True, record_expanded=record_expanded)


def dijkstra_map(grid, source):
    """Khoảng cách ngắn nhất từ `source` tới MỌI ô (dùng làm heuristic 'thật'
    cho A* không-thời-gian: bỏ qua vật cản động nên không bao giờ đánh giá quá cao)."""
    dist = [INF] * grid.n
    dist[source] = 0.0
    pq = [(0.0, source)]
    while pq:
        d, u = heapq.heappop(pq)
        if d > dist[u]:
            continue
        for v, c in grid.neighbors(u):
            nd = d + c
            if nd < dist[v]:
                dist[v] = nd
                heapq.heappush(pq, (nd, v))
    return dist


def path_cost(grid, path):
    return sum(grid.cost(a, b) for a, b in zip(path, path[1:]))
