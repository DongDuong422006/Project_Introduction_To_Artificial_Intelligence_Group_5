"""
dynamic_env.py - MỨC 3: môi trường động CHỈ QUAN SÁT ĐƯỢC TRONG TẦM NHÌN.

Vì sao có file này?
  Ở thực tế robot không có "lịch" của vật cản (như Mức 2). Nó chỉ có cảm biến nhìn trong
  bán kính R. Do đó thế giới có HAI phiên bản tách biệt:
     - thế giới THẬT (env.dyn): vị trí thật của mọi vật cản động;
     - bản đồ NIỀM TIN (belief grid): tường (luôn biết) + vật cản động đang nằm trong tầm nhìn.
  Kế hoạch được lập trên niềm tin; bản đồ ngoài tầm nhìn được coi là thoáng ("giả định
  không gian trống" - freespace assumption, cùng giả định với bài báo D* Lite).

Hai loại vật cản động (đúng với đề bài "xuất hiện hoặc biến mất"):
  * movers: vật cản đi ngẫu nhiên (random walk) - chiếm ô này rồi rời đi.
  * popups: vật cản bất chợt XUẤT HIỆN rồi BIẾN MẤT sau `popup_life` tick.

Thứ tự trong một tick (quan trọng để mô hình an toàn, không va chạm):
  cảm biến -> robot quyết định & di chuyển vào ô hiện đang trống -> vật cản di chuyển
  (không được bước vào ô robot đang đứng). Vì robot chỉ đi vào ô trống đã nhìn thấy
  (tầm nhìn >= 1), mô hình không có va chạm; cái giá của việc thiếu thông tin được đo
  bằng số bước thừa, số lần chờ và công sức lập kế hoạch.
"""
import random

from .grid import Grid


class DynamicEnv:
    def __init__(self, walls: Grid, start, goal, n_movers=10, popup_rate=0.3,
                 popup_life=10, radius=5, seed=0, spawn_near=True):
        self.walls = walls
        self.start, self.goal = start, goal
        self.radius = radius
        self.rng = random.Random(seed)
        self.popup_rate, self.popup_life = popup_rate, popup_life
        self.spawn_near = spawn_near
        self.movers = []
        free = [u for u in walls.free_cells() if u not in (start, goal)]
        self.rng.shuffle(free)
        # không đặt vật cản ngay sát robot lúc đầu
        sr, sc = walls.rc(start)
        for u in free:
            if len(self.movers) >= n_movers:
                break
            r, c = walls.rc(u)
            if max(abs(r - sr), abs(c - sc)) > 2:
                self.movers.append(u)
        self.popups = {}        # ô -> số tick còn lại
        self.t = 0

    # ---- thế giới thật ----
    @property
    def dyn(self):
        return set(self.movers) | set(self.popups)

    def visible_cells(self, pos):
        r, c = self.walls.rc(pos)
        R, h, w = self.radius, self.walls.h, self.walls.w
        return [rr * w + cc
                for rr in range(max(0, r - R), min(h, r + R + 1))
                for cc in range(max(0, c - R), min(w, c + R + 1))]

    def observe(self, pos):
        """Tập ô vật cản động nằm trong tầm nhìn (khoảng cách Chebyshev <= R)."""
        r, c = self.walls.rc(pos)
        R, w = self.radius, self.walls.w
        out = set()
        for u in self.dyn:
            ur, uc = divmod(u, w)
            if abs(ur - r) <= R and abs(uc - c) <= R:
                out.add(u)
        return out

    # ---- động lực học ----
    def step(self, robot_pos):
        """Một tick của vật cản. Vật cản không bước vào ô robot hay ô đã bị chiếm."""
        walls = self.walls
        taken = set(self.movers) | set(self.popups) | {robot_pos}
        newpos = []
        for u in self.movers:
            taken.discard(u)
            opts = [v for v, _ in self._nb4(u) if v not in taken]
            v = self.rng.choice(opts) if (opts and self.rng.random() < 0.8) else u
            taken.add(v)
            newpos.append(v)
        self.movers = newpos
        # popups: hết hạn thì biến mất
        for u in list(self.popups):
            self.popups[u] -= 1
            if self.popups[u] <= 0:
                del self.popups[u]
        # popup mới xuất hiện (gần robot cho đủ "ảnh hưởng", vì xuất hiện tít xa thì vô hại)
        if self.rng.random() < self.popup_rate:
            if self.spawn_near:
                cand = self._cells_near(robot_pos, 2 * self.radius)
            else:
                cand = list(range(walls.n))
            for _ in range(10):
                u = self.rng.choice(cand)
                if not walls.b[u] and u not in taken and u not in (self.goal, self.start):
                    self.popups[u] = self.popup_life
                    break
        self.t += 1

    def _nb4(self, u):
        w, h, b = self.walls.w, self.walls.h, self.walls.b
        r, c = divmod(u, w)
        for dr, dc in ((-1, 0), (1, 0), (0, -1), (0, 1)):
            nr, nc = r + dr, c + dc
            if 0 <= nr < h and 0 <= nc < w and not b[nr * w + nc]:
                yield nr * w + nc, 1.0

    def _cells_near(self, pos, R):
        r, c = self.walls.rc(pos)
        h, w = self.walls.h, self.walls.w
        return [rr * w + cc for rr in range(max(0, r - R), min(h, r + R + 1))
                for cc in range(max(0, c - R), min(w, c + R + 1))]
