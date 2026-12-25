# Dynamic Path Planning

**Nhập môn Trí tuệ nhân tạo · Nhóm 5**

Nghiên cứu thuật toán tìm kiếm A* cho bài toán lập kế hoạch đường đi trong môi trường có vật cản động.

[![Core tests](https://github.com/DongDuong422006/Project_Introduction_To_Artificial_Intelligence_Group_5/actions/workflows/tests.yml/badge.svg?branch=main)](https://github.com/DongDuong422006/Project_Introduction_To_Artificial_Intelligence_Group_5/actions/workflows/tests.yml)
![Python](https://img.shields.io/badge/Python-3.9%2B-3776AB?logo=python&logoColor=white)
![Jupyter](https://img.shields.io/badge/Jupyter-Notebook-F37626?logo=jupyter&logoColor=white)

[Giới thiệu](#giới-thiệu) · [Demo](#demo) · [Cài đặt và chạy](#cài-đặt-và-chạy) · [Kiến trúc](#kiến-trúc) · [Kết quả](#kết-quả-thực-nghiệm)

## Giới thiệu

Robot cần tìm đường từ Start đến Goal trên lưới 2D có tường và vật cản xuất hiện, biến mất hoặc di chuyển. Đề tài khảo sát sự đánh đổi giữa **chất lượng đường đi, công sức tìm kiếm và thời gian lập kế hoạch** khi mức độ thông tin về môi trường thay đổi.

| Phạm vi | Mô hình | Thuật toán |
|---|---|---|
| Mức 1 | Bản đồ tĩnh | Dijkstra, Greedy, A*, Weighted A* |
| Mức 2 | Biết trước quỹ đạo vật cản | A* tĩnh, A* reactive, Space-Time A* |
| Mức 3 | Chỉ quan sát trong bán kính cảm biến | A* Lazy, A* Every Tick, D* Lite |
| Thí nghiệm tăng dần | Start cố định, cập nhật vật cản | A* replanning, LPA*, D* Lite |

Lưới cho phép di chuyển tám hướng, không cắt góc. Mức 1 và 3 dùng chi phí đi chéo √2; Mức 2 dùng một tick cho mỗi hành động (kể cả chờ).

## Demo

<p align="center">
  <img src="figures/demo_dstar_lite.gif" alt="Robot D* Lite di chuyển trong môi trường có vật cản động" width="520">
</p>

<p align="center"><em>D* Lite trong môi trường quan sát cục bộ — ô đỏ: vật cản động, khung xanh: tầm nhìn, đường xanh: quỹ đạo.</em></p>

| Công cụ | Cách sử dụng |
|---|---|
| [Web replay](web/index.html) | Tải hoặc clone repository, mở `web/index.html` trong trình duyệt; không cần máy chủ |
| [Jupyter Notebook](notebooks/01_dynamic_pathfinding.ipynb) | Thay đổi tham số, chạy thuật toán và xem biểu đồ |
| Demo Python | `python -m scripts.demo --show` hoặc xuất GIF |

Web phát lại các lượt chạy Python đã ghi, có so sánh cạnh nhau, điều khiển tốc độ và thanh tua; không phải một bộ thuật toán JavaScript độc lập. Khi xuất lại, script kiểm tra các chỉ số thực nghiệm với CSV.

## Cài đặt và chạy

Lõi thuật toán và bộ kiểm thử chuẩn chỉ cần Python 3.9+. Khuyến nghị **Python 3.13** cho đầy đủ môi trường thực nghiệm và notebook.

```bash
git clone https://github.com/DongDuong422006/Project_Introduction_To_Artificial_Intelligence_Group_5.git
cd Project_Introduction_To_Artificial_Intelligence_Group_5
python -m venv .venv
```

Kích hoạt môi trường:

| Windows PowerShell | macOS / Linux |
|---|---|
| `.venv\Scripts\Activate.ps1` | `source .venv/bin/activate` |

Windows CMD: `.venv\Scripts\activate.bat`. Tất cả lệnh sau chạy từ **thư mục gốc repository**, không phải thư mục con `dynpath/`.

```bash
python -m pip install -r requirements.txt -r requirements-dev.txt
python -X utf8 -m tests
python -m pytest
```

### Jupyter Notebook

```bash
python -m pip install -r requirements-notebook.txt
python -m jupyterlab
```

Mở [notebooks/01_dynamic_pathfinding.ipynb](notebooks/01_dynamic_pathfinding.ipynb), chọn kernel của môi trường ảo và chạy Run All. Notebook import trực tiếp engine, không sao chép thuật toán hoặc ghi đè kết quả nghiên cứu.

### Ví dụ sử dụng A*

```python
import random
from dynpath.grid import make_map, sample_pair
from dynpath.astar import astar

rng = random.Random(42)
grid = make_map("random-20", rng, 32)
start, goal = sample_pair(grid, rng)
result = astar(grid, start, goal, heuristic="octile")

print(result.found, result.cost, result.expansions)
```

### Chạy thực nghiệm và tái tạo báo cáo

```bash
python -X utf8 -m experiments
python -X utf8 -m scripts.make_figures
python -X utf8 -m scripts.export_web
python -X utf8 -m benchmarks.benchmark_core --profile
```

> **Lưu ý:** `experiments` ghi đè CSV trong `results/`. Dùng bản clone hoặc worktree riêng khi chạy `--quick` hay thêm bản đồ MovingAI, để không làm thay đổi dữ liệu công bố. Web replay yêu cầu CSV đầy đủ theo cấu hình chuẩn.

Xem [hướng dẫn chi tiết](docs/USER_GUIDE.md) để chạy từng mức, sử dụng API, điều chỉnh tham số hoặc xử lý sự cố.

## Kiến trúc

```mermaid
flowchart TD
    NB["Jupyter Notebook"] --> CORE["dynpath · Python engine"]
    EXP["Experiments / benchmarks"] --> CORE
    TEST["Tests / CI"] --> CORE
    DEMO["Python demo"] --> CORE
    EXP --> CSV["results/*.csv"]
    CSV --> FIG["Figures / GIF"]
    CORE --> WEB["Web exporter"]
    CSV --> WEB
    WEB --> HTML["web/index.html"]
```

```text
.
├── dynpath/       # A*, LPA*, D* Lite, ST-A*, grid, agents
├── experiments/   # level1, level2, level3, incremental
├── tests/         # correctness, regression, architecture
├── notebooks/     # trình bày và thực nghiệm tương tác
├── benchmarks/    # benchmark hiệu năng và bản đồ MovingAI
├── scripts/       # demo, make_figures, export_web
├── results/       # dữ liệu CSV công bố
├── figures/       # biểu đồ và ảnh động
├── web/           # web replay và template
├── docs/          # hướng dẫn, kiến trúc, báo cáo tối ưu
├── .github/       # CI trên GitHub Actions
├── pyproject.toml
└── requirements*.txt
```

Engine không phụ thuộc vào notebook, giao diện web hay các thư viện phân tích dữ liệu. [Chi tiết thiết kế](docs/ARCHITECTURE.md).

## Kết quả thực nghiệm

### Mức 1 — Bản đồ ngẫu nhiên, mật độ vật cản 20%

Tổng hợp 50 cặp Start–Goal trên 5 bản đồ ngẫu nhiên 64×64 (mật độ vật cản 20%):

| Thuật toán | Nút mở rộng TB | Chi phí vượt tối ưu TB | OPEN đỉnh TB | Trạng thái lưu TB |
|---|---:|---:|---:|---:|
| Dijkstra | 2.357,32 | 0% | 100,28 | 2.415,92 |
| A* Octile | 338,42 | 0% | 165,94 | 429,20 |
| A* Manhattan | 128,80 | 2,86% | 113,72 | 200,94 |
| Weighted A* (w = 1,5) | 64,84 | 3,59% | 92,44 | 152,56 |
| Greedy | 57,46 | 7,76% | 91,54 | 147,66 |

A* Octile giảm khoảng **85,6% số nút mở rộng** so với Dijkstra trong tập ca này, đồng thời giữ nguyên chi phí tối ưu. Nguồn: [level1_summary.csv](results/level1_summary.csv).

<p align="center"><img src="figures/fig2_search_effort.png" alt="So sánh vùng mở rộng nút của Dijkstra, A* và Greedy" width="850"></p>

### Mức 2 — Môi trường động biết trước quỹ đạo

Tổng hợp 270 ca khả thi cho mỗi thuật toán trên 3 loại bản đồ (`random-10`, `rooms`, `maze`, lưới 31×31) với 5, 10 và 20 vật cản tuần tra (30 ca/cấu hình):

| Thuật toán | Đến đích không va chạm | Va chạm TB / lượt | Thời gian / cận dưới | Nút mở rộng TB | Thời gian tìm kiếm TB | OPEN đỉnh TB | Trạng thái lưu TB |
|---|---:|---:|---:|---:|---:|---:|---:|
| A* tĩnh (bỏ qua vật cản) | 57,78% | 0,97 | 1,00 | 137,67 | 1,47 ms | 68,83 | 181,34 |
| A* reactive (replan không dự đoán) | 72,22% | 0,39 | 1,27¹ | 6.067,34 | 57,59 ms | 71,91 | 224,96 |
| Space-Time A* (ST-A*) | 100%² | 0,00 | 1,05 | 148,79 | 1,93 ms³ | 157,63 | 305,38 |

Khi số vật cản tăng từ 5 lên 20, tỷ lệ đến đích không va chạm của A* tĩnh giảm từ **78,89% xuống 33,33%**, còn A* reactive giảm từ **88,89% xuống 53,33%** và phải lập kế hoạch lại liên tục (lên tới **8.274** nút mở rộng TB ở mức 20 vật cản). Space-Time A* tìm kiếm trên không gian `(vị trí, thời điểm)` nên tránh va chạm hoàn toàn với thời gian đến đích chỉ cao hơn cận dưới tĩnh trung bình **4,85%**, đánh đổi bằng kích thước hàng đợi `OPEN` và số trạng thái lưu lớn hơn.

¹ Tính trên 252/270 ca về đích (18 ca không hoàn thành trong giới hạn thời gian). ² Tính trên tập ca khả thi được lọc theo điều kiện ST-A* có nghiệm. ³ Chưa bao gồm thời gian tiền xử lý bảng heuristic tĩnh. Nguồn: [level2_raw.csv](results/level2_raw.csv).

<p align="center"><img src="figures/fig4_level2.png" alt="Kết quả thực nghiệm Mức 2 so sánh A* tĩnh, A* reactive và Space-Time A*" width="850"></p>

### Mức 3 — Môi trường quan sát cục bộ

Tổng hợp 300 lượt cho mỗi tác tử trên các cấu hình thực nghiệm đã công bố (lưới 48×48, quét theo mật độ vật cản, tầm nhìn và tốc độ xuất hiện):

| Tác tử | Tỷ lệ đến đích | Nút mở rộng TB | Thời gian lập kế hoạch TB | OPEN đỉnh TB | Trạng thái lưu TB |
|---|---:|---:|---:|---:|---:|
| A* Lazy | 98,67% | 1.970 | 17,06 ms | 131,27 | 464,27 |
| A* Every Tick | 99,33% | 13.579 | 119,18 ms | 135,05 | 474,55 |
| D* Lite | 99,33% | 814 | 59,64 ms | 106,89 | 610,59 |

D* Lite giảm công sức tìm kiếm nhưng không luôn nhanh hơn A* Lazy do chi phí quản lý trạng thái tăng dần. Nguồn: [level3_raw.csv](results/level3_raw.csv).

<p align="center"><img src="figures/fig6_level3.png" alt="Kết quả thực nghiệm tác tử ở mức 3" width="850"></p>

### Thí nghiệm tăng dần — Cập nhật vật cản trên bản đồ 64×64

Tổng hợp 24 cấu hình trên 2 loại bản đồ (`random-20`, `rooms`, lưới 64×64) qua 3 vùng thay đổi (`gần start`, `gần goal`, `ngẫu nhiên`) và 4 quy mô cập nhật `k ∈ {1, 5, 20, 60}` (30 đợt/cấu hình; riêng `random-20`, `gần start`, `k = 60` có 28 đợt khả thi):

| Thuật toán | Nút mở rộng TB / đợt | Thời gian TB / đợt | OPEN đỉnh TB | Trạng thái lưu TB |
|---|---:|---:|---:|---:|
| A* tính lại | 434,79 | 7,96 ms | 270,67 | 890,54 |
| LPA* | 171,01 | 26,61 ms | 246,38 | 1.669,21 |
| D* Lite | 187,34 | 23,70 ms | 247,21 | 1.731,96 |

- **Đối xứng hướng tìm kiếm:** khi vật cản thay đổi **gần start**, D* Lite (tìm ngược từ goal) chỉ mở rộng trung bình **76,34** nút/đợt (so với LPA* **333,41** và A* **351,24**); ngược lại khi thay đổi **gần goal**, LPA* (tìm xuôi từ start) chỉ mở rộng **62,10** nút/đợt (so với D* Lite **349,04** và A* **607,85**).
- **Đánh đổi theo quy mô cập nhật:** với thay đổi nhỏ (`k = 1`), D* Lite (**11,16** nút; **1,97 ms**) và LPA* (**24,03** nút; **5,29 ms**) nhanh hơn A* tính lại (**329,84** nút; **7,55 ms**). Khi `k` lớn (`k = 60`), chi phí duy trì giá trị `g`/`rhs` và hàng đợi ưu tiên khiến thời gian thực thi chậm hơn A* dù số nút mở rộng vẫn thấp hơn. Nguồn: [incremental.csv](results/incremental.csv).

<p align="center"><img src="figures/fig5_incremental.png" alt="So sánh số nút mở rộng mỗi đợt cập nhật của A* tính lại, LPA* và D* Lite" width="850"></p>

### Phạm vi và giới hạn

- Kết quả công bố chủ yếu dựa trên bản đồ sinh; dự án hỗ trợ đọc MovingAI nhưng chưa dùng bộ dữ liệu gốc trong bảng tổng hợp trên.
- Mức 2 chỉ giữ các ca ST-A* tìm được nghiệm; không diễn giải tỷ lệ 100% như tỷ lệ thành công vô điều kiện. Thời gian ST-A* chưa tính tiền xử lý heuristic.
- Mức 3 tránh va chạm theo quy tắc mô phỏng; môi trường phản ứng theo robot nên cùng seed không bảo đảm quỹ đạo vật cản giống nhau giữa các tác tử.
- Chỉ số bộ nhớ đỉnh (`max_open`, `states_stored`/`max_states`) được ghi đầy đủ trong cả 4 bộ CSV dưới `results/`; thời gian thực thi phụ thuộc máy và cấu hình chạy.
- Chưa có khoảng tin cậy thống kê và benchmark bộ nhớ quy mô lớn. Không suy rộng kết quả thành tuyên bố thuật toán luôn nhanh hơn.

Báo cáo profiling và tối ưu engine: [OPTIMIZATION_REPORT.md](docs/OPTIMIZATION_REPORT.md).

## Tài liệu

| Tài liệu | Nội dung |
|---|---|
| [USER_GUIDE.md](docs/USER_GUIDE.md) | API, tham số, định dạng CSV, MovingAI, xử lý sự cố |
| [ARCHITECTURE.md](docs/ARCHITECTURE.md) | Phân chia module, entry point, quy tắc phụ thuộc |
| [OPTIMIZATION_REPORT.md](docs/OPTIMIZATION_REPORT.md) | Sửa lỗi, profiling, benchmark trước/sau và giới hạn |

## Tài liệu tham khảo

- Hart, Nilsson & Raphael (1968). *A Formal Basis for the Heuristic Determination of Minimum Cost Paths*.
- Koenig & Likhachev (2002). *D\* Lite*.
- Koenig, Likhachev & Furcy (2004). *Lifelong Planning A\**.
- Silver (2005). *Cooperative Pathfinding*.
- Sturtevant (2012). *Benchmarks for Grid-Based Pathfinding*. [MovingAI benchmarks](https://movingai.com/benchmarks/grids.html).

---

**Nhóm 5 — Đồ án Nhập môn Trí tuệ nhân tạo**
