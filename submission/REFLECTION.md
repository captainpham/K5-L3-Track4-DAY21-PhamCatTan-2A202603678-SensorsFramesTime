# Tự đánh giá (Reflection)

## Dùng AI

| Công cụ | Dùng cho việc gì | Chỗ AI gợi ý sai và cách bạn phát hiện |
|---|---|---|
| Trợ lý AI trong IDE (Antigravity / Gemini) | Tóm tắt cấu trúc dự án và các bước làm từ CP0–CP6; hỗ trợ cài môi trường, gợi ý triển khai các hàm trong `starter/*.py` theo đặc tả và công thức slide; hỗ trợ tổng hợp số liệu từ `results/*.json` vào báo cáo. Không đưa `tests/fixtures/` hay log người khác cho AI. | Khi dự đoán ở CP0 (câu 5), kịch bản dự đoán ban đầu thiên về đoạn chạy thẳng nhanh nhất S1 (1,5 m/s) là đoạn đo τ rõ nhất; khi đối chiếu trực tiếp với đường cost trong `results/cp5_time.json` và hình `results/fig_cp5_cost.png`, phát hiện đoạn quay tại chỗ S3 (90°/s) mới có đáy nhọn hơn gấp ~15 lần (biên độ 266,3 px so với 18,0 px ở S1). |

**Kết quả tự kiểm chứng và cách kiểm tra:**
- Kiểm chứng trực tiếp cả 4 lỗi cài sẵn B1–B4 bằng cách viết các hàm TODO trước rồi chạy `python run.py check CP2/CP3/CP5` để đọc chính xác thông báo lỗi và đối chiếu từng con số (ví dụ: B1 hoán đổi `cx/cy` nên ảnh 1280×720 cho `[0.45, -0.3]` thay vì `[0.1, 0.05]`; B4 dùng `t_recv` làm $\tau$ hụt đúng 30 ms).
- Tự kiểm chứng dấu của công thức hiệu chuẩn $\Delta u = a + b/Z$ và `world_shift` (`dx_S1 / dx_S2 = 1,96 ≈ 2`, `tau_S1 = 96,43 ms` khớp với `estimate_tau = 95,50 ms`) cùng mức giảm RMS tái chiếu trên S0 (từ `6,57 px` xuống `0,069 px`) và độ thẳng tường sau deskew ở S3 (từ `14,04 cm` xuống `1,65 cm`).
- Chạy `python evaluate.py` đạt `70.0/70.0` trên bộ test công khai và `python run.py submit-check` để xác nhận không vi phạm `FROZEN.sha256` và số liệu báo cáo khớp `results/`.

## Việc tốn nhiều thời gian nhất

Phần tốn nhiều thời gian và dễ nhầm nhất là **CP4 và CP5**: kiểm soát chính xác quy ước tên ma trận biến đổi (`T_a_b` đưa điểm từ hệ `b` sang hệ `a`), dấu của góc xoay $\theta$ và độ dịch $d$ khi cập nhật `T_B_L`, cũng như chuỗi 5 bước biến đổi có bù thời gian từ `{L}(t_point)` sang `{W}` rồi quay về `{B}(t_cam)` và `{C}` trong `project_center_at_camera_time` và `deskew_scan`.

## Một điều bạn sẽ kiểm tra ngay khi làm với robot thật

Kiểm tra ngay **đồng bộ đồng hồ và nguồn timestamp của từng cảm biến** (xem driver đang gắn thời điểm phần cứng lúc đo `t_meas` hay thời điểm phần mềm lúc nhận `t_recv`, đồng hồ giữa LiDAR/camera/odom có dùng chung nguồn PTP/NTP hay không) trước khi chạy bất kỳ bước hiệu chuẩn extrinsics hay nhận diện 3D nào, đồng thời chạy thử một vòng quay tại chỗ nhìn vào bức tường phẳng để kiểm tra nhanh cả $\tau$ lẫn deskew.
