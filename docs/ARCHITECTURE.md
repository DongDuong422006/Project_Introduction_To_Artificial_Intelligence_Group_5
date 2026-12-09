# Kiến trúc Dynamic Path Planning

| Khu vực | Trách nhiệm |
|---|---|
| dynpath/ | Engine thuật toán, grid, môi trường và agent |
| experiments/ | Bốn module nghiên cứu, CLI chung |
| tests/ | Test theo chức năng, regression và guard kiến trúc |
| benchmarks/ | Benchmark hiệu năng và dữ liệu đầu vào |
| scripts/ | Demo, tạo hình, xuất web đã đối chiếu |
| notebooks/ | Minh họa tương tác; import engine |
| results/, figures/, web/ | Kết quả công bố (giữ nguyên trong refactor) |

Chạy CLI từ thư mục gốc: python -m experiments, python -m scripts.demo,
python -m scripts.make_figures, python -m scripts.export_web,
python -m benchmarks.benchmark_core và python -X utf8 -m tests.
Engine không phụ thuộc notebook, web hoặc thư viện báo cáo.
Không dùng --quick để cập nhật kết quả công bố; dùng bản clone/worktree riêng để chạy thử.
