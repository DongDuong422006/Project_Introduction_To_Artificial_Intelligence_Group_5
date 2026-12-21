"""
lpa_star.py - Lifelong Planning A* (LPA*) - Koenig, Likhachev & Furcy (2004).

Vì sao có LPA*?
  A* replanning vứt toàn bộ công sức cũ rồi tìm lại từ đầu mỗi khi bản đồ đổi.
  Nhưng một vật cản mới chỉ làm hỏng một vùng nhỏ của cây tìm kiếm, phần còn lại
  vẫn đúng. LPA* GIỮ LẠI giá trị g của lần tìm trước và chỉ sửa những nút bị ảnh hưởng.

Hai đại lượng cho mỗi nút (đây là ý tưởng cốt lõi):
  g(u)   : giá trị "đang tin" là chi phí từ start tới u (như g của A*).
  rhs(u) : giá trị "nhìn một bước" = min_{p kề u} ( g(p) + c(p,u) ), rhs(start) = 0.
  - g == rhs  : nút "nhất quán"  -> không cần làm gì.
  - g >  rhs  : "quá nhất quán"  (tìm ra đường ngắn hơn, ví dụ vật cản biến mất)
  - g <  rhs  : "dưới nhất quán" (đường cũ bị hỏng,  ví dụ vật cản xuất hiện)
  Chỉ các nút KHÔNG nhất quán mới nằm trong hàng đợi ưu tiên U.

Khoá ưu tiên: k(u) = [ min(g,rhs) + h(u, goal) ; min(g,rhs) ]  (so sánh từ điển)
  Thành phần 1 giống f = g + h của A*; thành phần 2 để phá hoà.

LƯU Ý quan trọng: LPA* tìm xuôi từ một start CỐ ĐỊNH. Khi robot di chuyển thì start
đổi nên khoá k thay đổi theo -> không dùng nguyên xi cho robot di động được; đó là lý
do D* Lite ra đời (xem dstar_lite.py). Ở đây LPA* được đánh giá ở thí nghiệm
"lập kế hoạch tăng dần với start cố định".
"""
import heapq
import math

INF = math.inf

EPS = 1e-9


def _val_eq(a, b):
    return a == b or (not math.isinf(a) and not math.isinf(b) and abs(a - b) <= EPS)


def key_less(a, b):
    """So sánh khoá từ điển CÓ DUNG SAI. Khoá của nút trên đường tối ưu thường HOÀ với
    khoá của đích ở thành phần thứ nhất (h chính xác dọc đường); sai số số thực ~1e-15
    sẽ làm so sánh thường sai và vòng lặp dừng sớm với g lỗi thời."""
    if a[0] < b[0] - EPS:
        return True
    if a[0] > b[0] + EPS:
        return False
    return a[1] < b[1] - EPS


class LPAStar:
    def __init__(self, grid, start, goal, heuristic="octile"):
        self.grid = grid
        self.start, self.goal = start, goal
        self.H = grid.heuristic(heuristic)
        self.g, self.rhs = {}, {start: 0.0}
        self.U, self.inq = [], {}
        self.expansions = 0
        self.max_open = 0
        self.max_states = 0
        self.trace = None          # nếu là list: ghi lại các nút được mở rộng (để phát lại trên web)
        self._insert(start, self._key(start))

    # --- hàng đợi ưu tiên có xoá lười (lazy deletion) ---
    def _key(self, u):
        m = min(self.g.get(u, INF), self.rhs.get(u, INF))
        # làm tròn để sai số 1e-14 không làm đảo thứ tự heap giữa các khoá "hoà"
        return (round(m + self.H(u, self.goal), 9), round(m, 9))

    def _insert(self, u, k):
        self.inq[u] = k
        if len(self.inq) > self.max_open:
            self.max_open = len(self.inq)
        heapq.heappush(self.U, (k[0], k[1], u))

    def _top_key(self):
        U, inq = self.U, self.inq
        while U and inq.get(U[0][2]) != (U[0][0], U[0][1]):
            heapq.heappop(U)
        return (U[0][0], U[0][1]) if U else (INF, INF)

    def _pop(self):
        k0, k1, u = heapq.heappop(self.U)
        del self.inq[u]
        return u

    # --- hai thao tác cốt lõi ---
    def update_vertex(self, u):
        if u != self.start:
            best = INF
            for v, c in self.grid.neighbors(u):
                gv = self.g.get(v, INF) + c
                if gv < best:
                    best = gv
            self.rhs[u] = best
        self.inq.pop(u, None)
        if not _val_eq(self.g.get(u, INF), self.rhs.get(u, INF)):
            self._insert(u, self._key(u))

    def compute_shortest_path(self):
        g, rhs = self.g, self.rhs
        goal = self.goal
        while True:
            top = self._top_key()
            if not self.U or not (key_less(top, self._key(goal)) or not _val_eq(rhs.get(goal, INF), g.get(goal, INF))):
                break
            u = self._pop()
            self.expansions += 1
            if self.trace is not None:
                self.trace.append(u)
            if g.get(u, INF) > rhs.get(u, INF) + EPS:      # quá nhất quán -> hạ g xuống rhs
                g[u] = rhs[u]
                for v, _ in self.grid.neighbors(u):
                    self.update_vertex(v)
            else:                                     # dưới nhất quán -> đặt g = inf, tính lại
                g[u] = INF
                self.update_vertex(u)
                for v, _ in self.grid.neighbors(u):
                    self.update_vertex(v)
        states = len(self.g.keys() | self.rhs.keys())
        if states > self.max_states:
            self.max_states = states

    def memory_stats(self):
        return {
            "max_open": self.max_open,
            "max_states": self.max_states,
            "open_now": len(self.inq),
            "states_now": len(self.g.keys() | self.rhs.keys()),
        }

    # --- giao diện cho môi trường động ---
    def cells_changed(self, cells):
        """Gọi SAU KHI đã sửa grid.b cho các ô trong `cells`."""
        touched = set()
        for c in cells:
            if self.grid.b[c] and c != self.start:  # rhs(start)=0 là điều kiện biên, không được ghi đè
                # Ô vừa thành vật cản: mọi cạnh qua nó đứt (chi phí = inf). Đặt g = rhs = inf
                # ngay để sau này, khi ô được mở lại, các ô kề không đọc phải g CŨ (lỗi thời).
                self.g[c] = INF
                self.rhs[c] = INF
                self.inq.pop(c, None)
            touched.update(self.grid.around(c))
        for u in touched:
            self.update_vertex(u)

    def solve(self):
        """Chạy tính toán lại và trả (chi phí, đường đi, số nút mở rộng trong lần này)."""
        before = self.expansions
        self.compute_shortest_path()
        cost = self.g.get(self.goal, INF)
        return cost, self.extract_path(), self.expansions - before

    def extract_path(self):
        if self.g.get(self.goal, INF) == INF:
            return []
        path, cur = [self.goal], self.goal
        for _ in range(self.grid.n):
            if cur == self.start:
                path.reverse()
                return path
            best, bp = INF, None
            for p, c in self.grid.neighbors(cur):
                val = self.g.get(p, INF) + c
                if val < best:
                    best, bp = val, p
            if bp is None:
                return []
            path.append(bp)
            cur = bp
        return []
