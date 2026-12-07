# Báo cáo Lab Day 21: Cảm biến, hệ toạ độ và thời gian

## 1. Dự đoán

Điền mục này **trước** khi viết mã, và không sửa lại sau đó. Bạn sẽ đối chiếu dự đoán với kết quả ở mục 6.

| # | Câu hỏi | Dự đoán và lý do |
|---|---|---|
| 1 | Robot đứng yên mà điểm LiDAR vẫn lệch khỏi cọc trong ảnh. Nguyên nhân là gì? | Do sai số hiệu chuẩn ngoại tham (extrinsics) giữa LiDAR và camera (lệch góc lắp đặt hoặc vị trí tịnh tiến so với tệp calib). Khi robot đứng yên, độ trễ thời gian không gây lệch. |
| 2 | Khi robot chạy, điểm LiDAR lệch thêm theo hướng chạy. Nguyên nhân là gì? | Do lệch thời gian (timestamp offset / độ trễ) giữa LiDAR và camera mà không bù chuyển động của robot giữa hai thời điểm đo. |
| 3 | Loại lệch nào thay đổi theo khoảng cách tới vật, và thay đổi thế nào? | Lệch tịnh tiến thay đổi theo khoảng cách: vật càng xa (Z càng lớn) thì độ lệch pixel càng giảm (tỉ lệ nghịch với Z, dạng 1/Z). Lệch góc xoay tạo độ lệch pixel gần như không đổi theo khoảng cách. |
| 4 | Loại lệch nào thay đổi theo vận tốc, và thay đổi thế nào? | Lệch do sai lệch thời gian (τ) thay đổi theo vận tốc: vận tốc càng lớn thì độ dịch vị trí càng lớn, tỉ lệ thuận với vận tốc (Δx ≈ v·τ). |
| 5 | Đoạn nào (S0 đứng yên, S1 chạy 1,5 m/s, S2 chạy 0,75 m/s, S3 quay 90°/s) đo độ lệch thời gian rõ nhất? | Dự đoán ban đầu là S1 (chạy thẳng nhanh nhất 1,5 m/s) vì vận tốc dài lớn nhất nên độ dịch lớn nhất; S0 không đo được vì đứng yên. (Sẽ đối chiếu lại với S3 khi chạy thí nghiệm). |
| 6 | Khi mất GNSS 30 s, nguồn nào đáng tin nhất: IMU, encoder hay giữ nguyên mẫu GNSS cuối? | Encoder đáng tin nhất vì đo trực tiếp quãng đường bánh xe. Giữ mẫu GNSS cuối bị đứng yên nên sai bằng cả quãng đường đi được, còn IMU tích phân hai lần gia tốc có bias nên sai số tăng nhanh theo t². |

## 2. Cảm biến (CP1)

Lấy số từ `results/cp1_sensors.json`:

| Luồng | Tần số đo được (Hz) | Khoảng mất mẫu (thời điểm, độ dài) | Độ cũ p95 của mẫu khi có ảnh (ms) |
|---|---|---|---|
| camera | 30,00 | 2 khoảng: t = 7,073 s (0,067 s); t = 16,707 s (0,066 s) | — |
| LiDAR | 10,00 | Không có | 98,51 |
| odom | 100,00 | Không có | 9,83 |
| GNSS | 10,00 | 1 khoảng: t = 11,950 s (3,100 s) | 2051,86 |

Sai số vị trí sau 30 s mất GNSS (m): IMU 20,05, encoder 0,62, giữ mẫu GNSS cuối 45,00 (quãng đường thật 45,00 m; trôi yaw IMU khi đứng yên ngoại suy 60 s là −31,16° với gyro bias −0,00906 rad/s).

Vì sao sai số vị trí của IMU tăng theo t²: Gia tốc kế luôn có sai số lệch không (bias $b_a$). Khi tích phân lần thứ nhất để lấy vận tốc, sai số tăng tuyến tính theo thời gian ($\Delta v = b_a \cdot t$). Khi tích phân lần thứ hai từ vận tốc sang vị trí, sai số tích lũy thành bậc hai theo thời gian ($\Delta p = \frac{1}{2} b_a t^2$), nên thời gian gấp đôi làm sai số vị trí tăng gấp bốn (ví dụ sau 30 s sai tới 20,05 m).

## 3. Bảng chẩn đoán (CP4, CP5)

| Triệu chứng | Nguyên nhân | Phép thử để phân biệt | Số đo trên log của bạn | Cách sửa | Sửa ở đâu |
|---|---|---|---|---|---|
| Đứng yên: lệch 6,57 px (RMS ban đầu; Δu từ −3,66 px ở cọc gần Z = 5,71 m đến −7,57 px ở cọc xa Z = 34,69 m) | Sai số lắp đặt ngoại tham (extrinsics) giữa LiDAR và camera gồm cả lệch xoay θ quanh trục z và lệch tịnh tiến ngang d theo trục y của {B} (`kind = "both"`). Khi đứng yên độ trễ thời gian không gây lệch. | Fit tuyến tính $\Delta u = a + b/Z$ trên đoạn S0 (`results/fig_cp4_du_vs_Z.png`): hằng số $a = -8,35$ px cho thấy có lệch xoay không đổi theo Z, còn độ dốc $b = +26,89$ px·m ($\Delta u$ đổi từ −3,66 px tại 5,71 m sang −7,57 px tại 34,69 m) chứng tỏ có thêm lệch tịnh tiến tỉ lệ $1/Z$. | θ = −0,598°, d = +3,84 cm (0,0384 m); RMS tái chiếu trước/sau khi sửa: 6,57 / 0,07 px (`0,069 px`) | Quét lưới cực tiểu hóa RMS tái chiếu trên S0 để tìm $(\theta, d)$ và cập nhật `T_B_L` mới (`rot_z(θ) @ R_cũ`, `t_cũ + (0, d, 0)`). | Tệp hiệu chuẩn ngoại tham (`calib.json` → `results/calib_corrected.json`), giữ nguyên `T_B_C` theo quy ước lab. |
| Khi chạy: lệch 0,145 m ở S1 (1,50 m/s) và 0,074 m ở S2 (0,75 m/s) | Timestamp `scan_stamp` của LiDAR bị gắn lúc driver nhận nên trễ hơn thời điểm đo thật một lượng $\tau$, đồng thời không bù chuyển động robot giữa thời điểm đo LiDAR và thời điểm chụp ảnh `t_meas`. | (1) `world_shift` với $\tau = 0$: đo độ dịch cọc trong {W} ở hai tốc độ khác nhau cho tỷ số `dx_S1 / dx_S2 = 0,1447 / 0,0738 = 1,96 ≈ 2` (tỉ lệ thuận vận tốc 1,50 / 0,75 m/s). (2) Đường cost theo $\tau$ (`results/fig_cp5_cost.png`): S0 đứng yên phẳng (0,85–0,98 px), S3 quay 90°/s có đáy rất nhọn (1,46–267,77 px) ngay tại $\tau \approx 95,5$ ms. | τ = 95,50 ms; độ dịch ở S1/S2 = 0,145 / 0,074 m (tỉ số 1,96; `tau_S1 = 96,43 ms`, `tau_S2 = 98,43 ms`); RMS S3 giảm từ 157,47 px xuống 1,25 px; độ dịch S1/S2 sau bù còn 0,0016 / 0,0021 m | Gắn đúng timestamp đo thật (`t_point = scan_stamp − τ + t_rel` cho LiDAR, dùng `t_meas` thay vì `t_recv` cho camera) và nội suy pose odometry đưa điểm từ `t_point` sang `{W}` rồi về `{B}` lúc `t_cam` (và deskew về đầu vòng quét `t0`). | (1) Driver/firmware gắn timestamp (trừ offset $\tau$ cho LiDAR, xuất `t_meas` cho camera); (2) bước nội suy pose & deskew trong pipeline chiếu LiDAR–camera. |

Hình dẫn chứng: `results/fig_cp4_du_vs_Z.png`, `results/fig_cp5_cost.png`.

## 4. Đo được và không đo được

1. Vì sao từ dữ liệu này chỉ xác định được ᶜT_L, mà không tách được lỗi của ᴮT_L với lỗi của ᴮT_C? Khi robot đứng yên (S0), phép chiếu chỉ so sánh vị trí cọc đo bởi LiDAR với pixel thấy trên camera, tức chỉ quan sát được phép biến đổi tương đối $^C T_L = ({}^B T_C)^{-1} {}^B T_L$. Nếu cùng xoay/dịch cả LiDAR và camera theo cùng một phép biến đổi $E$ so với thân xe {B} ($^B T_L' = E \cdot {}^B T_L$ và $^B T_C' = E \cdot {}^B T_C$) thì $^C T_L$ giữ nguyên và ảnh chiếu hoàn toàn không đổi. Vì vậy không thể tách sai số thuộc về $^B T_L$ hay $^B T_C$ nếu chỉ nhìn cặp LiDAR–camera khi đứng yên; lab quy ước giữ nguyên $^B T_C$ và dồn hiệu chỉnh sang $^B T_L$.
2. Vì sao đường cost theo τ phẳng ở S0, đáy thoải ở S2 và đáy nhọn ở S3? Dẫn đường `curves.S0`–`curves.S3` trong `results/cp5_time.json` và hình cost. Trên dải thử `grid_ms` từ −50 đến 250 ms (`results/fig_cp5_cost.png` và `results/cp5_time.json`):
   - `curves.S0` (`s0_curve_n_pairs = 824`): dao động cực nhỏ trong `[0,848; 0,984]` px (biên độ 0,136 px), gần như phẳng vì robot đứng yên ($\mathbf{v}=0, \omega=0$) nên pose không đổi theo thời gian, thay đổi $\tau$ không làm thay đổi vị trí chiếu của cọc.
   - `curves.S2` (chạy thẳng 0,75 m/s): dao động trong `[0,939; 1,531]` px (biên độ 0,591 px, đáy thoải quanh 80 ms), vì robot chạy thẳng chậm hướng dọc trục quang (trục Z của camera): độ dịch dọc $v\Delta\tau$ nhỏ và chỉ tạo thay đổi góc nhìn rất nhỏ lên tọa độ ngang $u$ (cọc càng gần tâm ảnh, chuyển động dọc Z càng khó thấy trên pixel).
   - `curves.S1` (chạy thẳng 1,50 m/s): dao động mạnh hơn S2 trong `[0,968; 18,956]` px (biên độ 17,988 px, đáy tại 96 ms) do tốc độ gấp đôi và các cọc đi gần camera tạo thị sai lớn hơn.
   - `curves.S3` (quay tại chỗ 90°/s): dao động cực mạnh trong `[1,463; 267,768]` px (biên độ 266,305 px, đáy cực nhọn tại 96 ms trên lưới thô và 95,50 ms trên lưới mịn), vì xoay với $\omega = 90^\circ/\text{s} \approx 1,57$ rad/s làm mọi cọc ở mọi khoảng cách đều quét ngang ảnh với tốc độ $\approx f\omega \approx 1257$ px/s (~1,26 px mỗi mili-giây sai lệch $\tau$), cho độ nhạy lớn gấp hàng trăm lần S2.
3. Nếu chỉ có log đứng yên thì tìm được gì, không tìm được gì? Muốn hiệu chuẩn lại sau va chạm thì log cần có những đoạn chuyển động nào?
   - Chỉ có log đứng yên: tìm được ngoại tham tương đối $^C T_L$ (cụ thể góc lệch $\theta$ và độ dịch $d$ nếu có cọc ở nhiều khoảng cách $Z$ gần–xa khác nhau), nhưng **không** tìm được độ trễ thời gian $\tau$, không kiểm được deskew, và không tách được $^B T_L$ với $^B T_C$ so với trục chuyển động của thân robot.
   - Quy trình hiệu chuẩn & kiểm lại sau va chạm cần log gồm ít nhất: (a) một đoạn đứng yên (giống S0) nhìn thấy nhiều vật mốc ở các khoảng cách gần–xa khác nhau (từ vài mét đến vài chục mét) để tách $\theta$ và $d$ rồi cập nhật tệp calib; (b) một đoạn quay tại chỗ/rẽ có tốc độ góc lớn (giống S3) để đo nhạy $\tau$ và kiểm tra độ thẳng tường sau deskew; (c) một đoạn chạy thẳng (giống S1) đi qua vật mốc để kiểm tra độ nhất quán `world_shift` và hướng trục tiến của robot.
4. Trong `results/cp5_time.json`, τ theo calib ban đầu (`tau_initial_calib_ms`) là 97,75 ms. Chênh lệch ban đầu trừ đã sửa (`tau_delta_initial_minus_corrected_ms`) là +2,25 ms. Giải thích kết quả: Khi dùng calib ban đầu chưa sửa (còn lệch góc $\theta = -0,598^\circ$ và lệch ngang $d = +3,84$ cm), trong đoạn S3 robot quay với tốc độ góc hằng số theo một chiều nên sai số góc tĩnh $\theta$ gây ra độ lệch pixel ngang giống với một độ dịch thời gian $\Delta\tau \approx -\theta / \omega$. Bộ tối ưu `estimate_tau` đã vô tình hấp thụ một phần sai số hình học chưa sửa vào $\tau$, làm ước lượng bị kéo lệch thêm +2,25 ms. Do đó cần hiệu chuẩn extrinsics khi đứng yên (CP4) **trước** khi ước lượng độ lệch thời gian (CP5) để hai sai số không bù trừ lẫn nhau.

## 5. Bốn lỗi cài sẵn

| Lỗi | Triệu chứng (thông báo của test trước khi sửa) | Nguyên nhân | Cách sửa |
|---|---|---|---|
| B1 `camera.normalize` | `test_normalize_b1` fail: `AssertionError: normalize sai với ảnh 1280×720: kiểm lại cx, cy lấy từ đâu trong K (lỗi cài sẵn B1)` — trả `[0.45, -0.3]` thay vì `[0.1, 0.05]`, kéo theo `test_backproject_roundtrip` và `test_ray_slide21` cùng fail. (Test ảnh vuông có `cx == cy` sẽ không phát hiện ra). | Đọc nhầm vị trí tâm ảnh trong ma trận $K$: lấy `K[1, 2]` (cy) để trừ cho `u` và lấy `K[0, 2]` (cx) để trừ cho `v`. | Đổi lại `x = (uv[:, 0] - K[0, 2]) / K[0, 0]` và `y = (uv[:, 1] - K[1, 2]) / K[1, 1]`. |
| B2 `frames.chain` | `test_chain_order_b2` fail: `AssertionError: chain(A, B) phải bằng A @ B: phép bên phải (B) được áp dụng trước (lỗi cài sẵn B2)` — phần tử (0,3) ra `1.0` thay vì `-1.0`, (1,3) ra `2.0` thay vì `0.0`; kéo theo `test_lidar_to_camera_slide36` và `test_lidar_to_camera_random` fail. | Vòng lặp nhân ngược thứ tự `out = np.asarray(T, float) @ out`, dẫn tới `chain(A, B) = B @ A` thay vì `A @ B`. | Sửa phép nhân thành `out = out @ np.asarray(T, float)`. |
| B3 `frames.R_B_from_C` | `test_R_B_from_C_slide29_b3` fail: `AssertionError: (1; 0,5; 10) trong {C} = (10; −1; −0,5) trong {B}: kiểm lại bảng đổi trục (lỗi cài sẵn B3)` — trả `[10., 1., -0.5]` thay vì `[10., -1., -0.5]`. | Hàng thứ 2 của ma trận xoay đặt `[1.0, 0.0, 0.0]` tương ứng $y_B = +x_C$ thay vì $y_B = -x_C$ (trục y ngược dấu, định thức $\det(R) = -1$, không phải ma trận xoay thuận tay phải). | Sửa hàng thứ 2 thành `[-1.0, 0.0, 0.0]` để `R_B_from_C` đúng bảng đổi trục và có $\det(R) = +1$. |
| B4 `timing.camera_time` | `test_camera_time_b4` fail: `AssertionError: ghép theo thời điểm đo, không theo lúc nhận (lỗi cài sẵn B4)` — trả `[1.03, 2.03]` thay vì `[1.0, 2.0]` (lệch +30 ms), kéo theo `test_estimate_tau[P1]` và `test_estimate_tau[P2]` ước lượng $\tau$ bị hụt đúng 30 ms (`0.06975` vs `0.100`, `0.050` vs `0.080`). | Hàm trả về `cam["t_recv"]` (thời điểm driver nhận ảnh, trễ 30 ms so với phơi sáng) thay vì `cam["t_meas"]`. | Sửa hàm trả về `cam["t_meas"]`. |

## 6. Đối chiếu dự đoán

1. **Dự đoán 1 — Đúng:** Khi đứng yên (S0), độ lệch ban đầu có RMS `6,57 px` đúng là do sai số extrinsics (`θ = −0,598°`, `d = +3,84 cm`); sau khi hiệu chuẩn `T_B_L`, RMS trên S0 giảm ngay xuống `0,069 px`.
2. **Dự đoán 2 — Đúng:** Khi robot chạy mà chưa bù thời gian ($\tau = 0$), điểm cọc bị dịch dọc hướng chạy (`0,145 m` ở S1, `0,074 m` ở S2) và RMS tăng vọt lên `9,50 px` ở S1 và `157,47 px` ở S3. Sau khi bù $\tau = 95,50$ ms và nội suy pose, RMS giảm xuống `0,97 px` (S1) và `1,25 px` (S3), độ dịch vị trí còn `~0,002 m`.
3. **Dự đoán 3 — Đúng:** Kết quả CP4 (`results/fig_cp4_du_vs_Z.png`) xác nhận $\Delta u$ biến thiên theo $1/Z$ từ `−3,66 px` tại `Z = 5,71 m` đến `−7,57 px` tại `Z = 34,69 m` (hệ số `b = +26,89 px·m` tương ứng lệch tịnh tiến `d = +3,84 cm`), tiệm cận hằng số `a = −8,35 px` khi $Z \to \infty$ (tương ứng lệch xoay `θ = −0,598°`).
4. **Dự đoán 4 — Đúng:** `world_shift` ở $\tau = 0$ cho độ dịch ở S1 (`1,50 m/s`) là `0,1447 m`, gần đúng gấp đôi độ dịch ở S2 (`0,75 m/s`) là `0,0738 m` (tỷ số `1,96 ≈ 2,0`), đúng quy luật tuyến tính $\Delta x \approx v \cdot \tau$.
5. **Dự đoán 5 — Sai (một phần):** Ban đầu dự đoán S1 (chạy thẳng 1,5 m/s) đo $\tau$ rõ nhất vì tốc độ tịnh tiến cao nhất. Thực tế số liệu `results/cp5_time.json` cho thấy **S3 (quay 90°/s)** mới là đoạn đo $\tau$ rõ nhất với đường cost cực nhọn (biên độ `266,31 px`, từ `1,46` đến `267,77 px`), vượt xa S1 (biên độ `17,99 px`) và S2 (biên độ `0,59 px`). Lý do: chạy thẳng làm vật chủ yếu thay đổi độ sâu $Z$ nên tốc độ dịch pixel ngang nhỏ, còn quay 90°/s xoay toàn bộ trường nhìn ngang qua camera với tốc độ $\approx f\omega \approx 1257$ px/s ở mọi khoảng cách $Z$.
6. **Dự đoán 6 — Đúng:** Sau 30 s mất GNSS (`results/cp1_sensors.json`), encoder có sai số nhỏ nhất (`0,62 m`), kế đến là IMU (`20,05 m` do sai số tích phân hai lần gia tốc tăng theo $t^2$), và tệ nhất là giữ mẫu GNSS cuối (`45,00 m`, bằng đúng cả quãng đường đi được).

## 7. Deskew

RMS khoảng cách từ điểm tường tới đường thẳng, trước/sau deskew: 0,1404 / 0,0165 m (`results/cp5_deskew.json`, trung vị trên 32 vòng quét đoạn S3; xem `results/fig_cp5_deskew.png`).

Deskew sửa được gì, không sửa được gì:
- **Sửa được:** biến dạng hình học nội bộ **trong phạm vi một vòng quét** (motion distortion) do robot di chuyển/quay trong suốt 100 ms LiDAR quét từng tia (khiến tường thẳng bị cong/gãy khi quay 90°/s — RMS giảm từ 14,04 cm xuống 1,65 cm).
- **Không sửa được:** sai số extrinsics (`T_B_L`), sai số offset đồng hồ $\tau$ giữa mốc vòng quét `scan_stamp` với camera (deskew chỉ dùng `t_rel` đưa điểm về đầu vòng `t0`, nếu `t0` lệch do $\tau$ sai hoặc odometry bị trôi/trễ thì toàn bộ đám mây điểm đã deskew vẫn bị dịch nguyên khối), hay biến dạng do **vật thể khác tự chuyển động** (như người đi bộ, xe chạy ngược chiều — vì deskew chỉ bù chuyển động của chính robot bằng odometry).

## 8. Giới hạn

Log mô phỏng khác robot thật ở các điểm chính sau và ảnh hưởng trực tiếp tới kết luận:
- **Vật thể tĩnh & đã phân đoạn sẵn:** Trong lab dùng cọc đứng yên và nhãn `label` có sẵn nên không có nhiễu phát hiện (false positive/box jitter) hay chuyển động độc lập của người đi bộ; trên robot thật người tự di chuyển sẽ làm tăng sai số tái chiếu dù extrinsics và $\tau$ đều đúng.
- **Odometry gần như lý tưởng:** Odometry mô phỏng gần như chính xác (nhiễu 2 mm, 0,03°), bỏ qua trượt bánh (wheel slip) khi tăng tốc, phanh hoặc quay tại chỗ — trên robot thật trượt bánh ở S3 sẽ làm méo kết quả deskew và sai lệch ước lượng $\tau$.
- **Mô hình cảm biến đơn giản hóa:** Camera không có méo ống kính (`dist = 0`), không có rolling shutter, và chỉ xét sai số 2 bậc tự do $(\theta, d)$ thay vì đủ 6 bậc tự do (roll, pitch, yaw, x, y, z) cũng như độ trễ $\tau$ giả định không đổi (không có clock drift hay jitter mạng lớn). Do đó trên robot thật cần hiệu chuẩn đủ 6 DoF, khử méo ống kính và dùng đồng bộ phần cứng (PTP/PPS/trigger) thay vì chỉ trừ một hằng số $\tau$ cố định.
