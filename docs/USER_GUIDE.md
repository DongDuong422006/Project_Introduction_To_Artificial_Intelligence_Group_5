# Hướng dẫn sử dụng Dynamic Path Planning

[← Quay lại README](../README.md)

Mã nguồn và thí nghiệm cho đề tài **"Nghiên cứu thuật toán tìm kiếm A* cho bài toán lập kế hoạch đường đi
trong môi trường có vật cản động"** (Nhập môn Trí tuệ Nhân tạo).

Một robot đi trên lưới 2D từ Start đến Goal; có tường (vật cản tĩnh) và vật cản động xuất hiện, biến mất
hoặc di chuyển. Dự án cài đặt từ đầu 6 nhóm thuật toán, 3 mức môi trường, bộ kiểm thử đúng đắn và bộ
thí nghiệm sinh số liệu + hình cho báo cáo.

---

## Mục lục
1. [Yêu cầu và cài đặt](#1-yêu-cầu-và-cài-đặt)
2. [Chạy nhanh trong 3 bước](#2-chạy-nhanh-trong-3-bước)
3. [Cấu trúc thư mục](#3-cấu-trúc-thư-mục)
4. [Hướng dẫn từng lệnh](#4-hướng-dẫn-từng-lệnh)
5. [Dùng thư viện trong code của bạn](#5-dùng-thư-viện-trong-code-của-bạn)
6. [Tham số môi trường và ý nghĩa](#6-tham-số-môi-trường-và-ý-nghĩa)
7. [Định dạng file kết quả (CSV)](#7-định-dạng-file-kết-quả-csv)
8. [Dùng bản đồ MovingAI (dữ liệu mở)](#8-dùng-bản-đồ-movingai-dữ-liệu-mở)
9. [Tự tạo bản đồ / kịch bản riêng](#9-tự-tạo-bản-đồ--kịch-bản-riêng)
10. [Xử lý sự cố thường gặp](#10-xử-lý-sự-cố-thường-gặp)
11. [Lưu ý khi đọc kết quả](#11-lưu-ý-khi-đọc-kết-quả)

---

## 1. Yêu cầu và cài đặt

**Yêu cầu:** Python 3.9 trở lên cho lõi; khuyến nghị Python 3.13 cho môi trường đầy đủ. Phần lõi thuật toán (`dynpath/`) và `tests/`
**chỉ dùng thư viện chuẩn của Python**, không cần cài gì thêm. Các thư viện bên ngoài chỉ cần khi chạy
thí nghiệm và vẽ hình:

| Thư viện | Dùng cho |
|---|---|
| `pandas` | `experiments/` (tổng hợp, xuất CSV), `scripts/make_figures.py` |
| `numpy`, `matplotlib` | `scripts/make_figures.py` (vẽ hình) |
| `imageio`, `pillow` | `scripts/make_figures.py` (xuất ảnh động GIF) |

### Cài đặt (khuyến nghị dùng môi trường ảo)

**Windows (PowerShell / CMD):**
```bat
python -m venv .venv
.venv\Scripts\activate
python -m pip install -r requirements.txt
```

**macOS / Linux:**
```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
```

Kiểm tra: `python --version` (phải ≥ 3.9) và `python -c "import pandas, matplotlib"` không báo lỗi.

> Luôn chạy lệnh **từ thư mục gốc repository** (nơi có dynpath/) để Python tìm thấy gói `dynpath`.

---

## 2. Chạy nhanh trong 3 bước

```bash
python -X utf8 -m tests          # 1) kiểm thử: phải in dòng cuối "TẤT CẢ KIỂM THỬ ĐẠT"
python -m experiments    # 2) chạy thí nghiệm -> results/*.csv
python -m scripts.make_figures   # 3) vẽ hình -> figures/*.png và figures/demo_dstar_lite.gif
```

Chỉ muốn thử nhanh: `python -m experiments --quick`. **Lưu ý:** lệnh này ghi đè CSV báo cáo; hãy chạy trong bản clone/worktree riêng.

### Xem robot chạy trên bản đồ (ảnh động)

```bash
python -m scripts.demo            # tạo file demo.gif trong thư mục hiện tại (mở bằng trình duyệt hoặc trình xem ảnh)
python -m scripts.demo --show     # mở cửa sổ xem trực tiếp (cần máy có màn hình)
```
Cần đã cài `matplotlib`, `numpy`, `pillow` (xem mục 1). Chú giải: ô xám = tường, ô vuông đỏ = vật cản động,
chấm xanh lá = robot, sao vàng = đích, đường xanh dương = quỹ đạo đã đi, khung xanh nét đứt = tầm nhìn.
Lệnh in ra kết quả một dòng: số tick, số bước, số lần chờ, chi phí, số nút mở rộng.

Đổi kịch bản bằng tham số:
```bash
python -m scripts.demo --agent astar_every --map maze         # đổi thuật toán (astar_lazy | astar_every | dstar_lite) và bản đồ
python -m scripts.demo --movers 30 --radius 3 --seed 7        # nhiều vật cản, tầm nhìn hẹp; đổi --seed để có kịch bản khác
python -m scripts.demo --map random-20 --size 64 --out a.gif  # chọn họ bản đồ, kích thước, tên file đầu ra
```
Bản đồ hợp lệ: `random-10`, `random-20`, `random-30`, `rooms`, `maze`.

### Trang web phát lại lượt chạy (khớp 100% với báo cáo)

Mở file `web/index.html` bằng trình duyệt (nhấp đúp; không cần Python hay mạng). Trang có **4 tab**, mỗi tab phát lại
đúng các lượt chạy của một phần thí nghiệm trong báo cáo:

| Tab | Chọn được | Phát lại | Đối chiếu với |
|---|---|---|---|
| Mức 1: bản đồ tĩnh | 5 loại bản đồ, 3 cặp Start–Goal, 9 thuật toán/heuristic | Các nút được mở rộng theo thứ tự, rồi đường đi | `level1_raw.csv` |
| Mức 2: biết trước quỹ đạo | 9 cấu hình (3 bản đồ × 5/10/20 vật cản), 3 kịch bản, 3 thuật toán | Robot né hoặc đâm vật cản tuần tra, vòng đỏ = va chạm | `level2_raw.csv` |
| Mức 3: chỉ thấy trong tầm nhìn | 15 cấu hình, 3 kịch bản, 3 thuật toán | Robot, vật cản động, khung tầm nhìn | `level3_raw.csv` |
| Tăng dần: LPA* và D* Lite | 24 cấu hình (2 bản đồ × 3 vùng đổi × k), 5 đợt đầu, 3 thuật toán | Các nút A*/LPA*/D* Lite mở rộng sau mỗi đợt thay đổi | `incremental.csv` |

Dưới bản đồ luôn có hai bảng: so sánh các thuật toán trên đúng kịch bản đang xem, và số liệu trung bình trong báo cáo.

Tính năng của trang:
* **Xem cạnh nhau:** tích "Xem cạnh nhau 3 thuật toán" để phát đồng thời 3 thuật toán trên cùng kịch bản (Mức 1: Dijkstra, A\*, Greedy). Ở Mức 1 và tăng dần, mọi thuật toán mở rộng cùng số nút mỗi khung hình nên thuật toán ít nút hơn xong sớm hơn.
* **Thanh tua** dưới bản đồ, và phím tắt: Space chạy hoặc tạm dừng, ←/→ lùi hoặc tiến một bước, Home về đầu.
* **Link riêng cho từng kịch bản:** địa chỉ trang (phần sau dấu #) tự ghi nhớ tab, lựa chọn và chế độ cạnh nhau; gửi link đó là người nhận thấy đúng kịch bản.
* Chú giải thay đổi theo tab; giao diện tự đổi sáng/tối và dùng được trên điện thoại.
* Ở Mức 2, lượt mà A\* replan không đến được đích cũng được phát lại (robot đi lòng vòng đến hết 200 tick).

Vì sao khớp: trang **không tự cài lại thuật toán**; nó phát lại các lượt chạy do chính mã Python ghi lại.
Khi xuất, `scripts/export_web.py` chạy lại thí nghiệm và đối chiếu với CSV (nút mở rộng, chi phí, va chạm, số lần chờ, số lần
cập nhật... tuỳ phần); chỉ cần một con số lệch là dừng và không ghi file. Thời gian (ms) lấy thẳng từ CSV.

Tạo lại trang web (cần các CSV của bản chạy ĐẦY ĐỦ, không phải `--quick`):
```bash
python -m experiments               # nếu chưa có hoặc đã lỡ chạy --quick
python -m scripts.export_web                # in "KHỚP 100%" rồi ghi web/index.html
```
`web/template.html` là khung giao diện; sửa giao diện ở đó rồi chạy lại `scripts/export_web.py`.
Muốn nhiều kịch bản hơn, đổi `N_PAIR1`, `N_EP2`, `N_EP3`, `N_BATCH` ở đầu `scripts/export_web.py` (file sẽ to hơn).
Giới hạn: chỉ phát lại các cấu hình đã có trong thí nghiệm; không nhập tham số tuỳ ý, vì khi đó phải tự tính lại
và sẽ không còn đối chiếu được với báo cáo.

---

## 3. Cấu trúc thư mục

```
dynpath/
├── dynpath/                    # thư viện thuật toán (chỉ dùng thư viện chuẩn)
│   ├── grid.py                 # lưới 2D, heuristic, sinh bản đồ, đọc .map MovingAI
│   ├── astar.py                # A*, Dijkstra, Greedy, Weighted A*, dijkstra_map
│   ├── spacetime.py            # A* không-thời-gian (ST-A*), vật cản tuần tra, baseline  [Mức 2]
│   ├── dynamic_env.py          # môi trường động, tầm nhìn giới hạn                         [Mức 3]
│   ├── lpa_star.py             # LPA*  (lập kế hoạch tăng dần, Start cố định)
│   ├── dstar_lite.py           # D* Lite (lập kế hoạch tăng dần cho robot di động)
│   └── agents.py               # 3 tác tử + vòng mô phỏng run_episode                       [Mức 3]
├── scripts/                    # demo, xuất web, vẽ hình
├── tests/                      # kiểm thử theo module
├── experiments/                # thí nghiệm theo từng mức
├── notebooks/                  # notebook tương tác
├── docs/                       # kiến trúc và báo cáo tối ưu
├── web/                        # index.html (trang phát lại, mở trực tiếp) và template.html (khung giao diện)
├── results/                    # CSV kết quả (đã chạy sẵn, có thể sinh lại)
├── figures/                    # hình PNG + demo_dstar_lite.gif
├── benchmarks/                 # nơi đặt file .map của MovingAI
└── README.md
```

### Ba mức bài toán

| Mức | Môi trường | Thuật toán so sánh | Module chính |
|---|---|---|---|
| 1 | Bản đồ tĩnh | Dijkstra, Greedy, A* (4 heuristic), Weighted A* | `astar.py` |
| 2 | Vật cản động, **biết trước** quỹ đạo | A* bỏ qua vật cản, A* replan không dự đoán, **ST-A*** | `spacetime.py` |
| 3 | Vật cản động, **chỉ thấy** trong bán kính R | A* replan (lười / mỗi tick), **D\* Lite** | `dynamic_env.py`, `agents.py` |
| + | Thí nghiệm tăng dần, Start cố định | A* tính lại, **LPA\***, **D\* Lite** | `lpa_star.py`, `dstar_lite.py` |

---

## 4. Hướng dẫn từng lệnh

### 4.1 `python -X utf8 -m tests`
Chạy 11 nhóm kiểm thử (gồm regression và kiểm tra kiến trúc); các nhóm chức năng in một dòng `OK ...`:

| Kiểm thử | Kiểm tra điều gì |
|---|---|
| A* == Dijkstra | A* cho chi phí tối ưu, mở rộng không nhiều hơn Dijkstra |
| Manhattan không admissible | Heuristic Manhattan trên lưới 8 hướng cho đường không ngắn hơn và đôi khi dài hơn tối ưu |
| LPA* và D* Lite tăng dần | Sau 25 đợt đổi bản đồ ngẫu nhiên, chi phí bằng A* tính lại từ đầu |
| D* Lite với robot di chuyển | Robot vừa đi vừa nhận thay đổi vẫn đúng (kiểm tra `km`) |
| ST-A* | Đường trả về không có va chạm đỉnh/cạnh |
| D* Lite trong môi trường Mức 3 | Khớp A* trên bản đồ niềm tin ở mọi tick mô phỏng |
| Bộ đọc MovingAI | Đọc `.map` đúng ký hiệu ô |
| Ghi vết LPA* / D* Lite | Số nút ghi vết bằng số nút mở rộng; đường đi có chi phí đúng (dùng cho trang web phát lại) |
| `run_episode` | Cả 3 tác tử chạy xong và đến đích |

Nếu một kiểm thử sai, chương trình dừng ở dòng `AssertionError` tương ứng.

### 4.2 `python -m experiments`
```bash
python -m experiments                     # toàn bộ (Mức 1, 2, tăng dần, 3)
python -m experiments --quick             # rút gọn để thử nhanh
python -m experiments --level 1           # chỉ Mức 1
python -m experiments --level 2           # chỉ Mức 2
python -m experiments --level inc         # chỉ thí nghiệm tăng dần (LPA*/D* Lite, Start cố định)
python -m experiments --level 3           # chỉ Mức 3
python -m experiments --level 1 --movingai benchmarks/den312d.map   # thêm bản đồ MovingAI vào Mức 1
```

| Tham số | Ý nghĩa |
|---|---|
| `--quick` | Giảm số bản đồ/lượt chạy; ghi đè CSV, nên dùng worktree riêng |
| `--level {all,1,2,3,inc}` | Chọn thí nghiệm cần chạy, mặc định `all` |
| `--movingai F1.map F2.map ...` | Thêm các bản đồ MovingAI (chỉ áp dụng cho Mức 1) |

Mỗi thí nghiệm ghi một file CSV vào `results/` (xem [mục 7](#7-định-dạng-file-kết-quả-csv)) và in
một dòng `== ... xong`. Mọi thí nghiệm dùng **seed cố định** nên chạy lại cho đúng cùng số nút mở rộng
và chi phí (chỉ cột thời gian ms thay đổi nhẹ theo máy).

### 4.3 `python -m scripts.make_figures`
Đọc `results/*.csv` (phải chạy `experiments/` trước) rồi tạo trong `figures/`:

| File | Nội dung |
|---|---|
| `fig1_maps.png` | Ba họ bản đồ và đường đi của A* |
| `fig2_search_effort.png` | Vùng tìm kiếm của Dijkstra / A* / Greedy |
| `fig3_level1.png` | Mức 1: số nút mở rộng và chi phí vượt tối ưu |
| `fig4_level2.png` | Mức 2: tỉ lệ không va chạm, va chạm, thời gian/cận dưới |
| `fig5_incremental.png` | A* vs LPA* vs D* Lite theo vùng thay đổi |
| `fig6_level3.png` | Mức 3: nút mở rộng và chi phí theo mật độ, tầm nhìn, tốc độ xuất hiện |
| `fig7_trajectory.png` | Bốn ảnh chụp một lượt chạy của D* Lite |
| `demo_dstar_lite.gif` | Ảnh động lượt chạy của D* Lite (ô đỏ = vật cản, khung xanh = tầm nhìn) |

---

## 5. Dùng thư viện trong code của bạn

Đặt file `.py` của bạn ở thư mục gốc repository (hoặc `export PYTHONPATH=.`). Tất cả ví dụ dưới đây đã được chạy thử.
Mỗi ô lưới được đánh số nguyên `u = hàng * số_cột + cột`; dùng `g.idx(r, c)` để đổi từ toạ độ sang số và `g.rc(u)` để đổi ngược lại.

### 5.1 Tạo bản đồ và chạy A*
```python
import random
from dynpath.grid import make_map, sample_pair
from dynpath.astar import astar, dijkstra, greedy_best_first

rng = random.Random(0)
g = make_map("rooms", rng, 48)        # "random-10" | "random-20" | "random-30" | "rooms" | "maze"
s, t = sample_pair(g, rng)            # Start/Goal cùng vùng liên thông, cách xa nhau

r = astar(g, s, t, heuristic="octile", weight=1.0)
print(r.found, r.cost, r.expansions, r.generated, r.time)
print([g.rc(u) for u in r.path])      # đường đi dưới dạng (hàng, cột)

astar(g, s, t, weight=2.0)            # Weighted A*
greedy_best_first(g, s, t)            # Greedy
dijkstra(g, s, t)                     # Dijkstra
```
`SearchResult` có các trường: `path` (rỗng nếu không có đường), `cost`, `expansions`, `generated`,
`time` (giây), `found`, `expanded` (danh sách nút đã mở rộng).
Heuristic hợp lệ: `"octile"` (mặc định, nên dùng), `"euclid"`, `"chebyshev"`, `"manhattan"`, `"zero"`.

### 5.2 LPA* (Start cố định, bản đồ đổi)
```python
from dynpath.lpa_star import LPAStar

lpa = LPAStar(g, s, t)                # g là Grid; LPA* giữ tham chiếu tới g
cost, path, n_exp = lpa.solve()       # lần đầu: giống một lần A*

cell = r.path[len(r.path) // 2]
g.b[cell] = True                      # 1) tự sửa bản đồ: True = vật cản
lpa.cells_changed([cell])             # 2) báo ô nào vừa đổi
cost, path, n_exp = lpa.solve()       # 3) tính lại tăng dần (n_exp thường rất nhỏ)
```
**Thứ tự quan trọng:** sửa `g.b` trước, rồi mới gọi `cells_changed`.

### 5.3 D* Lite (robot di chuyển)
```python
from dynpath.dstar_lite import DStarLite

belief = make_map("random-20", rng, 40)
s3, t3 = sample_pair(belief, rng)
d = DStarLite(belief, s3, t3)         # lập kế hoạch lần đầu ngay trong hàm khởi tạo
pos = s3
while pos != t3:
    nxt = d.next_step()               # bước tham lam; None nếu không còn đường
    if nxt is None:
        break
    pos = nxt                         # ... robot đi thật ở đây ...
    d.move_to(pos)
    changed = []                      # các ô mà cảm biến vừa thấy đổi trạng thái
    # for c in changed: belief.b[c] = <True/False>
    if changed:
        d.cells_changed(changed)      # km + cập nhật + tính lại
print(d.cost_to_go(), d.expansions)
```

### 5.4 A* không-thời-gian (Mức 2)
```python
from dynpath.spacetime import make_patrols, Schedule, st_astar
from dynpath.astar import dijkstra_map

g4 = make_map("random-10", rng, 31, diag_cost=1.0)   # Mức 2: mỗi bước (kể cả chéo) = 1 tick
s4, t4 = sample_pair(g4, rng)
obstacles = make_patrols(g4, rng, n=10, length=(4, 8))   # 10 vật cản đi qua lại
schedule = Schedule(obstacles, horizon=200)               # bảng chiếm chỗ theo thời gian
res = st_astar(g4, s4, t4, schedule, h_map=dijkstra_map(g4, t4))
print(res.found, res.cost)            # cost = thời gian (tick) đến đích
print(res.path)                       # ô theo từng tick; ô lặp lại = đứng chờ
```
Nên chọn Start/Goal không nằm trên ô vật cản ở `t = 0` (kiểm tra `s4 in schedule.occ[0]`).

### 5.5 Mô phỏng Mức 3 (chỉ thấy trong tầm nhìn)
```python
from dynpath.agents import run_episode

out = run_episode(g, s, t, "dstar_lite",       # "astar_lazy" | "astar_every" | "dstar_lite"
                  seed=1, n_movers=15, popup_rate=0.3, popup_life=10,
                  radius=5, max_ticks=500)
print(out["success"], out["cost"], out["waits"], out["replans"], out["expansions"], out["plan_time"])
```
Thêm `record=True` để nhận thêm `out["traj"]` (quỹ đạo) và `out["snaps"]` (ảnh chụp từng tick, dùng để vẽ hình).
Trả về: `success`, `ticks`, `moves`, `waits`, `cost`, `replans`, `expansions`, `plan_time` (giây).

---

## 6. Tham số môi trường và ý nghĩa

| Tham số | Nơi dùng | Ý nghĩa | Giá trị trong báo cáo |
|---|---|---|---|
| `kind` / density | `make_map` | Họ bản đồ; `random-N` là N% ô bị chặn | 10, 20, 30, rooms, maze |
| `diag_cost` | `Grid(...)`, `make_map(..., diag_cost=)` | Chi phí bước chéo; mặc định √2. Đặt 1.0 cho Mức 2 (thời gian rời rạc) | √2 (Mức 1, 3), 1.0 (Mức 2) |
| `diagonal` | `Grid` | `False` = chỉ 4 hướng | `True` |
| `weight` | `astar` | Hệ số w trong f = g + w·h | 1.0, 1.5, 2, 5 |
| `n_movers` | `run_episode` | Số vật cản đi ngẫu nhiên | 5, 15, 30 |
| `popup_rate` | `run_episode` | Xác suất mỗi tick xuất hiện một vật cản bật lên gần robot | 0.0, 0.3, 0.8 |
| `popup_life` | `run_episode` | Số tick vật cản bật lên tồn tại rồi biến mất | 10 |
| `radius` | `run_episode` | Bán kính tầm nhìn (ô vuông, khoảng cách Chebyshev) | 2, 5, 10 |
| `max_ticks` | `run_episode` | Quá số tick này coi như thất bại | 500 |
| `seed` | `run_episode` | Hạt giống môi trường (cùng seed → cùng trạng thái ngẫu nhiên ban đầu; diễn tiến có thể phụ thuộc robot) | 1000 + chỉ số lượt |
| `horizon` | `Schedule` | Số tick tối đa lập lịch/tìm kiếm của ST-A* | 200 |

**Quy ước mô hình:** đi 8 hướng, **không cắt góc**; tường luôn được biết; vật cản động chỉ được thấy trong
tầm nhìn (giả định không gian trống cho phần ngoài tầm nhìn); mỗi tick robot đi trước, vật cản đi sau và không bước vào ô robot đứng.

---

## 7. Định dạng file kết quả (CSV)

Tất cả nằm trong `results/`, mã hoá UTF-8, mở được bằng Excel hoặc `pandas.read_csv`.

| File | Mỗi dòng là | Cột |
|---|---|---|
| `level1_raw.csv` | Một thuật toán trên một cặp Start–Goal | `map`, `algo`, `expansions`, `cost`, `opt` (chi phí tối ưu), `ratio` (= cost/opt), `ms` |
| `level1_summary.csv` | Trung bình theo (bản đồ, thuật toán) | `map`, `algo`, `expansions`, `ratio`, `ratio_max`, `ms` |
| `level2_raw.csv` | Một thuật toán trên một ca Mức 2 | `map`, `n_obs`, `algo`, `ok` (đến đích không va chạm), `collisions`, `time_steps`, `expansions`, `ms`, `lb` (cận dưới thời gian) |
| `incremental.csv` | Trung bình theo cấu hình tăng dần | `map`, `region` (gần start / gần goal / ngẫu nhiên), `k` (số ô đổi mỗi đợt), `algo`, `exp_per_update`, `ms_per_update`, `batches` |
| `level3_raw.csv` | Một lượt mô phỏng của một tác tử | `success`, `ticks`, `moves`, `waits`, `cost`, `replans`, `expansions`, `plan_time` (giây), `sweep`, `map`, `movers`, `radius`, `popup_rate`, `agent`, `episode`, `base` (chi phí A* trên bản đồ tĩnh) |

Ví dụ phân tích lại bằng pandas:
```python
import pandas as pd
d = pd.read_csv("results/level3_raw.csv")
print(d.groupby("agent")[["success", "expansions", "plan_time"]].mean())
```

---

## 8. Dùng bản đồ MovingAI (dữ liệu mở)

Bản đồ trong báo cáo là **bản đồ sinh** (mô phỏng ba họ random / room / maze của bộ benchmark MovingAI).
Để chạy trên dữ liệu gốc:

1. Vào <https://movingai.com/benchmarks/grids.html>, tải một bộ bản đồ (ví dụ *Dragon Age: Origins*) và giải nén.
2. Chép các file `.map` (ví dụ `den312d.map`) vào thư mục `benchmarks/`.
3. Chạy: `python -m experiments --level 1 --movingai benchmarks/den312d.map`
   (có thể liệt kê nhiều file). Kết quả nằm trong `results/level1_*.csv` với cột `map` là tên file.

Dùng trong code:
```python
from dynpath.grid import load_movingai
g = load_movingai("benchmarks/den312d.map")      # ký hiệu . G S = đi được; @ O T W = vật cản
```
Bản đồ lớn có thể làm tăng đáng kể thời gian và bộ nhớ; chưa có benchmark quy mô lớn đầy đủ.

---

## 9. Tự tạo bản đồ / kịch bản riêng

**Bản đồ vẽ tay:**
```python
from dynpath.grid import Grid
from dynpath.astar import astar

g = Grid(5, 5)                                    # lưới 5x5 trống
for c in (1, 2, 3):
    g.b[g.idx(2, c)] = True                       # một bức tường ở hàng 2
res = astar(g, g.idx(0, 0), g.idx(4, 4))
print([g.rc(u) for u in res.path])
```

**Bản đồ từ ma trận 0/1** (1 = tường):
```python
m = [[0, 0, 1], [0, 1, 0], [0, 0, 0]]
g = Grid(3, 3, blocked=[bool(x) for row in m for x in row])
```

**Chỉ 4 hướng:** `Grid(h, w, diagonal=False)` hoặc `make_map("rooms", rng, 48, diagonal=False)`.

**Thêm thuật toán mới vào Mức 3:** viết một lớp có `__init__(self, belief, start, goal)` và
`decide(self, pos, changed) -> ô kề kế tiếp hoặc None`, có các thuộc tính `replans`, `expansions`, `plan_time`;
đăng ký vào từ điển `AGENTS` trong `dynpath/agents.py`. `run_episode` sẽ chạy tác tử đó như ba tác tử có sẵn.

---

## 10. Xử lý sự cố thường gặp

| Triệu chứng | Nguyên nhân và cách xử lý |
|---|---|
| `ModuleNotFoundError: No module named 'dynpath'` | Chạy lệnh ngoài thư mục gốc repository. Chuyển về thư mục gốc rồi chạy lại, hoặc `export PYTHONPATH=.` (Windows: `set PYTHONPATH=.`). |
| `ModuleNotFoundError: No module named 'pandas'` (hoặc matplotlib, imageio) | Chưa cài thư viện: `python -m pip install -r requirements.txt`; kiểm tra đã kích hoạt môi trường ảo. |
| `scripts/make_figures.py` báo không tìm thấy `results/level1_raw.csv` | Chưa chạy thí nghiệm: `python -m experiments` trước. |
| Hình có chữ tiếng Việt bị ô vuông | Cài font hỗ trợ tiếng Việt (DejaVu Sans, Arial, Segoe UI) hoặc đổi `font.family` trong `scripts/make_figures.py`. |
| Thời gian ms khác với báo cáo | Bình thường: ms phụ thuộc máy (có thể dao động giữa các lần chạy). Số nút mở rộng, chi phí và tỉ lệ thì giống hệt khi dùng cùng seed. |
| Mức 3 chạy rất chậm | Giảm số lượt (`--quick`) hoặc kích thước bản đồ; replan mỗi tick là cấu hình tốn nhất. |
| `AssertionError` khi chạy `tests/` | Thuật toán bị sửa sai. Dòng báo lỗi chỉ ra kiểm thử nào; xem mục 3.6 của báo cáo về các lỗi hay gặp (sai số khoá số thực, g cũ ở ô bị chặn, ô đích bị chiếm). |
| `LPAStar`/`DStarLite` cho kết quả sai sau khi đổi bản đồ | Phải **sửa `grid.b` trước**, rồi mới gọi `cells_changed([...])` với đúng các ô đã đổi. |
| `st_astar` không tìm thấy đường | Vật cản chặn kín trong `horizon` tick, hoặc Start/Goal bị chiếm ở `t = 0`; tăng `horizon` hoặc đổi cặp Start–Goal. |

---

## 11. Lưu ý khi đọc kết quả

* **Số nút mở rộng** là thước đo độc lập phần cứng; **thời gian (ms)** là Python thuần nên hằng số của D* Lite
  (nhiều thao tác sổ sách) bị phóng đại so với C++.
* Bản đồ trong báo cáo là bản đồ sinh; để dùng dữ liệu mở gốc xem [mục 8](#8-dùng-bản-đồ-movingai-dữ-liệu-mở).
* Mức 3 mỗi cấu hình chỉ có 20 lượt và chưa có khoảng tin cậy: đừng suy diễn từ chênh lệch nhỏ ở từng ô số liệu.
* Mức 2 chỉ giữ các ca mà ST-A* tìm được nghiệm, nên "100% đến đích" của ST-A* là do cách chọn ca; so sánh có ý nghĩa là về va chạm và thời gian.
* Mô hình Mức 3 tránh va chạm theo quy tắc mô phỏng (robot đi trước, vật cản không bước vào ô robot đang đứng).

## Tài liệu tham khảo chính
* Hart, Nilsson, Raphael (1968) - A*.
* Koenig, Likhachev (2002) - D* Lite. Koenig, Likhachev, Furcy (2004) - Lifelong Planning A*.
* Silver (2005) - Cooperative Pathfinding (A* không-thời-gian).
* Sturtevant (2012) - Benchmarks for grid-based pathfinding (MovingAI).


### Kiểm thử và đo hiệu năng sau tối ưu

Trên Windows, dùng `python -X utf8 -m tests` để tránh lỗi mã hóa console. Cài thư viện báo cáo bằng `python -m pip install -r requirements.txt`.

Chạy `python -X utf8 -m benchmarks.benchmark_core --profile` để đo A*, LPA*, D* Lite trên cùng chuỗi thay đổi xác định trước. Xem [OPTIMIZATION_REPORT.md](OPTIMIZATION_REPORT.md) về phạm vi và giới hạn phép đo.

## Jupyter Notebook

Cài dependencies: `python -m pip install -r requirements-notebook.txt`. Mở JupyterLab từ thư mục gốc bằng `python -m jupyterlab` và chạy notebooks/01_dynamic_pathfinding.ipynb từ đầu đến cuối. Notebook chỉ import engine, không ghi đè CSV. Xem [kiến trúc](ARCHITECTURE.md).

Chạy test: `python -X utf8 -m tests` hoặc cài requirements-dev.txt rồi `python -m pytest`.
