"""
agents.py - Các "robot" (tác tử) dùng chung vòng mô phỏng Mức 3.

Mỗi tác tử trả lời cùng một câu hỏi: "biết bản đồ niềm tin vừa đổi ở các ô này,
robot đang đứng ở pos, đi bước nào?". Chỉ khác nhau ở CÁCH lập lại kế hoạch:
  AStarLazyAgent  : A* replanning "lười"  - chỉ tìm lại khi đường hiện tại bị chặn.
  AStarEveryAgent : A* replanning "chăm"  - tìm lại từ đầu ở MỌI tick (cận trên chi phí).
  DStarLiteAgent  : D* Lite               - sửa kế hoạch tăng dần, tái dùng g cũ.
Vòng chạy `run_episode` giống hệt nhau cho cả ba nên so sánh là công bằng.
"""
import time

from .astar import astar
from .dstar_lite import DStarLite
from .dynamic_env import DynamicEnv


class AStarLazyAgent:
    name = "A* replan (khi bị chặn)"

    def __init__(self, belief, start, goal):
        self.belief, self.goal = belief, goal
        self.path, self.i = [], 0
        self.replans, self.expansions, self.plan_time = 0, 0, 0.0
        self.max_open, self.max_states = 0, 0
        self._plan(start)

    def _plan(self, pos):
        t0 = time.perf_counter()
        res = astar(self.belief, pos, self.goal)
        self.plan_time += time.perf_counter() - t0
        self.replans += 1
        self.expansions += res.expansions
        if res.max_open > self.max_open:
            self.max_open = res.max_open
        if res.states_stored > self.max_states:
            self.max_states = res.states_stored
        self.path, self.i = res.path, 0

    def decide(self, pos, changed):
        # Validate edges as well as vertices: a new obstacle beside a diagonal
        # invalidates that edge even when neither endpoint is blocked.
        blocked = not self.path or any(
            not self.belief.is_valid_move(u, v)
            for u, v in zip(self.path[self.i:], self.path[self.i + 1:])
        )
        if blocked:
            self._plan(pos)
        if len(self.path) < 2 or self.i + 1 >= len(self.path):
            return None
        self.i += 1
        return self.path[self.i]


class AStarEveryAgent(AStarLazyAgent):
    name = "A* replan (mỗi tick)"

    def __init__(self, belief, start, goal):
        super().__init__(belief, start, goal)
        self._initial_ready = True

    def decide(self, pos, changed):
        if self._initial_ready and not changed:
            self._initial_ready = False
            return self.path[1] if len(self.path) >= 2 else None
        self._initial_ready = False
        self._plan(pos)
        return self.path[1] if len(self.path) >= 2 else None


class DStarLiteAgent:
    name = "D* Lite"

    def __init__(self, belief, start, goal):
        self.belief = belief
        t0 = time.perf_counter()
        self.d = DStarLite(belief, start, goal)
        self.plan_time = time.perf_counter() - t0
        self.expansions = self.d.expansions
        self.max_open = self.d.max_open
        self.max_states = self.d.max_states
        self.replans = 1

    def decide(self, pos, changed):
        t0 = time.perf_counter()
        self.d.move_to(pos)
        if changed:
            self.d.cells_changed(changed)
            self.replans += 1
        self.expansions = self.d.expansions
        self.max_open = self.d.max_open
        self.max_states = self.d.max_states
        self.plan_time += time.perf_counter() - t0
        return self.d.next_step()


AGENTS = {"astar_lazy": AStarLazyAgent, "astar_every": AStarEveryAgent,
          "dstar_lite": DStarLiteAgent}


def run_episode(walls, start, goal, agent_key, seed, n_movers=10, popup_rate=0.3,
                popup_life=10, radius=5, max_ticks=600, record=False):
    """Chạy một lượt mô phỏng. Mỗi tick: quan sát -> cập nhật niềm tin -> tác tử quyết
    định -> robot đi -> vật cản đi. Trả dict số liệu (kèm quỹ đạo nếu record)."""
    env = DynamicEnv(walls, start, goal, n_movers, popup_rate, popup_life, radius, seed)
    belief = walls.copy()                       # niềm tin = tường + vật cản động đang thấy
    pos = start
    seen = env.observe(pos)                     # quan sát đầu tiên trước khi lập kế hoạch
    for u in seen:
        belief.b[u] = True
    agent = AGENTS[agent_key](belief, start, goal)
    moves = waits = t = 0
    cost = 0.0
    traj, snaps = [pos], []
    stats = [(agent.replans, agent.expansions)]   # số liệu tích luỹ sau mỗi tick (chỉ để vẽ/phát lại)
    while pos != goal and t < max_ticks:
        obs = env.observe(pos)
        changed = obs ^ seen                    # ô vừa lọt vào / rời khỏi tầm nhìn có vật cản
        for u in changed:
            belief.b[u] = (u in obs) or walls.b[u]
        seen = obs
        if record:
            snaps.append((pos, set(env.dyn), set(seen)))
        nxt = agent.decide(pos, changed)
        if nxt is None:
            waits += 1                          # không có đường trong niềm tin -> đứng chờ
        else:
            cost += walls.cost(pos, nxt)
            pos = nxt
            moves += 1
        traj.append(pos)
        stats.append((agent.replans, agent.expansions))
        env.step(pos)
        t += 1
    out = dict(success=pos == goal, ticks=t, moves=moves, waits=waits, cost=cost,
               replans=agent.replans, expansions=agent.expansions,
               plan_time=agent.plan_time, max_open=agent.max_open,
               max_states=agent.max_states)
    if record:
        snaps.append((pos, set(env.dyn), set(seen)))   # khung cuối: trạng thái sau tick cuối
        out["traj"], out["snaps"], out["stats"] = traj, snaps, stats
    return out
