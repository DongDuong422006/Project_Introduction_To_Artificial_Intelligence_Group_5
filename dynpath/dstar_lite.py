"""
dstar_lite.py - D* Lite (Koenig & Likhachev, 2002).

Vì sao có D* Lite?
  Robot DI CHUYỂN nên start luôn đổi. LPA* tìm xuôi từ start -> mỗi lần robot đi
  một bước, toàn bộ khoá ưu tiên (phụ thuộc h(start, u)) sai hết, phải khởi tạo lại.
  Mẹo của D* Lite: tìm NGƯỢC từ goal về robot. Goal đứng yên nên g(u) = "khoảng
  cách từ u tới đích" vẫn còn nguyên giá trị khi robot nhích đi. Robot chỉ việc
  đi tham lam xuống dốc: chọn ô kề có c(s, s') + g(s') nhỏ nhất.

Còn một vấn đề: heuristic h(robot, u) trong khoá k đổi mỗi khi robot di chuyển, khiến
các khoá đã nằm sẵn trong hàng đợi bị "lệch". Cách sửa: biến km (key modifier)
cộng dồn quãng robot đã đi: km += h(s_last, s_start). Vì h nhất quán nên khoá cũ + km
vẫn là cận dưới của khoá mới, nên KHÔNG cần sắp xếp lại hàng đợi. Khi lấy một nút ra,
nếu khoá lưu < khoá tính lại thì chỉ cần đẩy lại với khoá mới (lazy re-insertion).

Khoá:  k(u) = [ min(g,rhs) + h(s_start, u) + km ; min(g,rhs) ]
rhs(goal) = 0;  rhs(u) = min_{s' kề u} ( c(u,s') + g(s') ).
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


class DStarLite:
    def __init__(self, grid, start, goal, heuristic="octile"):
        self.grid = grid
        self.s_start = start
        self.s_last = start
        self.goal = goal
        self.H = grid.heuristic(heuristic)
        self.km = 0.0
        self.g, self.rhs = {}, {goal: 0.0}
        self.U, self.inq = [], {}
        self.expansions = 0
        self.max_open = 0
        self.max_states = 0
        self.trace = None          # nếu là list: ghi lại các nút được mở rộng (để phát lại trên web)
        self._insert(goal, self._key(goal))
        self.compute_shortest_path()      # lần lập kế hoạch đầu tiên

    def _key(self, u):
        m = min(self.g.get(u, INF), self.rhs.get(u, INF))
        # làm tròn để sai số 1e-14 không làm đảo thứ tự heap giữa các khoá "hoà"
        return (round(m + self.H(self.s_start, u) + self.km, 9), round(m, 9))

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

    def update_vertex(self, u):
        if u != self.goal:
            best = INF
            for v, c in self.grid.neighbors(u):
                val = c + self.g.get(v, INF)
                if val < best:
                    best = val
            self.rhs[u] = best
        self.inq.pop(u, None)
        if not _val_eq(self.g.get(u, INF), self.rhs.get(u, INF)):
            self._insert(u, self._key(u))

    def compute_shortest_path(self):
        g, rhs, s = self.g, self.rhs, self.s_start
        while True:
            top = self._top_key()
            if not self.U or not (key_less(top, self._key(s)) or not _val_eq(rhs.get(s, INF), g.get(s, INF))):
                break
            k_old = top
            u = self._pop()
            k_new = self._key(u)
            if key_less(k_old, k_new):                       # khoá đã cũ vì km tăng -> đẩy lại
                self._insert(u, k_new)
            elif g.get(u, INF) > rhs.get(u, INF) + EPS:   # quá nhất quán
                self.expansions += 1
                if self.trace is not None:
                    self.trace.append(u)
                g[u] = rhs[u]
                for v, _ in self.grid.neighbors(u):
                    self.update_vertex(v)
            else:                                    # dưới nhất quán
                self.expansions += 1
                if self.trace is not None:
                    self.trace.append(u)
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

    # --- giao diện cho robot ---
    def move_to(self, pos):
        self.s_start = pos

    def cells_changed(self, cells):
        """Gọi SAU KHI đã sửa grid.b. Trả số nút mở rộng trong lần cập nhật này."""
        before = self.expansions
        self.km += self.H(self.s_last, self.s_start)
        self.s_last = self.s_start
        touched = set()
        for c in cells:
            if self.grid.b[c] and c != self.goal:   # rhs(goal)=0 là điều kiện biên, không được ghi đè
                # Ô vừa thành vật cản: mọi cạnh qua nó đứt (chi phí = inf). Đặt g = rhs = inf
                # ngay để sau này, khi ô được mở lại, các ô kề không đọc phải g CŨ (lỗi thời).
                self.g[c] = INF
                self.rhs[c] = INF
                self.inq.pop(c, None)
            touched.update(self.grid.around(c))
        for u in touched:
            self.update_vertex(u)
        self.compute_shortest_path()
        return self.expansions - before

    def next_step(self):
        """Bước tham lam: ô kề s_start có c + g nhỏ nhất. None nếu không còn đường."""
        s = self.s_start
        if s == self.goal:
            return None
        best, bn = INF, None
        for v, c in self.grid.neighbors(s):
            val = c + self.g.get(v, INF)
            if val < best:
                best, bn = val, v
        return bn

    def cost_to_go(self):
        return self.g.get(self.s_start, INF)

    def path(self):
        """Đường đi tham lam từ s_start tới goal theo g hiện tại (chỉ để hiển thị/kiểm tra)."""
        p, u = [self.s_start], self.s_start
        for _ in range(self.grid.n):
            if u == self.goal:
                return p
            best, bn = INF, None
            for v, c in self.grid.neighbors(u):
                val = c + self.g.get(v, INF)
                if val < best:
                    best, bn = val, v
            if bn is None:
                return []
            p.append(bn)
            u = bn
        return []
