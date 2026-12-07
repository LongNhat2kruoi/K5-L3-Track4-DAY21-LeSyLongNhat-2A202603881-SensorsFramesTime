# Báo cáo Lab Day 21: Cảm biến, hệ toạ độ và thời gian

## 1. Dự đoán

Điền mục này **trước** khi viết mã, và không sửa lại sau đó. Bạn sẽ đối chiếu dự đoán với kết quả ở mục 6.

| # | Câu hỏi | Dự đoán và lý do |
|---|---|---|
| 1 | Robot đứng yên mà điểm LiDAR vẫn lệch khỏi cọc trong ảnh. Nguyên nhân là gì? | Sai góc hoặc vị trí lắp LiDAR so với camera; đứng yên loại ảnh hưởng của trễ thời gian. |
| 2 | Khi robot chạy, điểm LiDAR lệch thêm theo hướng chạy. Nguyên nhân là gì? | Timestamp LiDAR trễ so với thời điểm đo thật, nên phép chiếu dùng sai pose. |
| 3 | Loại lệch nào thay đổi theo khoảng cách tới vật, và thay đổi thế nào? | Lệch tịnh tiến giảm gần theo 1/Z; lệch xoay tạo sai số pixel gần như cố định. |
| 4 | Loại lệch nào thay đổi theo vận tốc, và thay đổi thế nào? | Lệch do trễ thời gian tăng gần tuyến tính với vận tốc khi chuyển động thẳng. |
| 5 | Đoạn nào (S0 đứng yên, S1 chạy 1,5 m/s, S2 chạy 0,75 m/s, S3 quay 90°/s) đo độ lệch thời gian rõ nhất? | S3: tốc độ góc lớn làm sai lệch pixel rõ và thay đổi nhanh theo τ. |
| 6 | Khi mất GNSS 30 s, nguồn nào đáng tin nhất: IMU, encoder hay giữ nguyên mẫu GNSS cuối? | Encoder vì đo quãng đường trực tiếp; IMU tích lũy bias, còn mẫu GNSS cuối không theo robot. |

## 2. Cảm biến (CP1)

Lấy số từ `results/cp1_sensors.json`:

| Luồng | Tần số đo được (Hz) | Khoảng mất mẫu (thời điểm, độ dài) | Độ cũ p95 của mẫu khi có ảnh (ms) |
|---|---|---|---|
| camera | 30,003 | (12,974 s; 0,066585 s), (13,174 s; 0,066580 s) | — |
| LiDAR | 10,001 | Không có | 97,859 |
| odom | 100,000 | Không có | 9,862 |
| GNSS | 10,000 | (11,950 s; 3,100 s) | 2051,843 |

Sai số vị trí sau 30 s mất GNSS (m): IMU 31,248, encoder 0,591, giữ mẫu GNSS cuối 45,000.

Vì sao sai số vị trí của IMU tăng theo t²: bias gia tốc không đổi tạo sai số vận tốc tỷ lệ với t; tích phân thêm một lần cho sai số vị trí xấp xỉ ½·bias·t². Trong log này encoder có sai số nhỏ nhất.

## 3. Bảng chẩn đoán (CP4, CP5)

| Triệu chứng | Nguyên nhân | Phép thử để phân biệt | Số đo trên log của bạn | Cách sửa | Sửa ở đâu |
|---|---|---|---|---|---|
| Đứng yên: lệch RMS 8,343 px | Sai phép biến đổi lắp đặt giữa LiDAR và camera | So Δu theo 1/Z ở cọc gần/xa: tại Z=5,68 m, Δu=4,92 px; tại Z=29,66 m, Δu=9,79 px; fit cho a=10,915 px, b=−34,401 px·m, chứng tỏ cả góc lẫn dịch ngang | θ = 0,782°, d = −4,940 cm; RMS tái chiếu trước/sau khi sửa: 8,343/0,081 px | Hiệu chuẩn lại ma trận LiDAR theo cọc tĩnh | `T_B_L` trong calib, theo quy ước giữ `T_B_C` |
| Khi chạy: lệch dọc x 0,194 m ở S1 | Timestamp vòng quét LiDAR trễ so với thời điểm đo | Sau sửa calib, so S1 và S2 khi giả τ=0: dịch 0,194/0,094 m, tỷ số 2,061 gần tỷ số tốc độ 1,500/0,750; quét cost ở S0/S3 | τ = 129,5 ms; độ dịch ở S1/S2 = 0,194/0,094 m khi chưa bù thời gian, còn 0,0002/−0,0026 m sau bù | Gắn timestamp lúc đo và bù pose bằng nội suy tại thời điểm từng điểm | Driver LiDAR để sửa timestamp; bước đồng bộ và nội suy pose trong pipeline |

Hình dẫn chứng: `results/fig_cp4_du_vs_Z.png`, `results/fig_cp5_cost.png`.

## 4. Đo được và không đo được

1. Quan sát ảnh chỉ phụ thuộc tích `(T_B_C)⁻¹ T_B_L`; nhiều cặp ma trận gắn trên body có cùng tích này. Muốn tách riêng cần mốc ngoài độc lập hoặc đo trực tiếp vị trí camera và LiDAR trên body. Ở đây giữ `T_B_C` cố định theo quy ước.
2. Tại S0 robot đứng yên nên đổi τ hầu như không đổi pose: `curves.S0` khoảng 0,83–0,96 px trên toàn lưới. S2 chạy 0,75 m/s nên biến thiên yếu: `curves.S2` khoảng 1,63 px ở −50 ms, đáy khoảng 0,95 px gần 130 ms. S3 quay 90°/s nên rất nhạy: `curves.S3` từ 304,56 px ở −50 ms xuống 1,35 px tại 130 ms rồi tăng lên 201,39 px ở 250 ms. Xem `results/cp5_time.json` và `results/fig_cp5_cost.png`.
3. Chỉ đứng yên có thể tìm phép biến đổi tương đối giữa hai cảm biến bằng cọc gần/xa, nhưng không xác định được τ vì pose không đổi theo thời gian. Sau va chạm cần đoạn đứng yên nhìn cọc ở nhiều khoảng cách để hiệu chuẩn extrinsics, rồi đoạn chạy ở hai tốc độ và quay tại chỗ để tìm τ; kiểm lại bằng sai số tái chiếu và độ thẳng tường.
4. `tau_initial_calib_ms` là 126,0 ms. `tau_delta_initial_minus_corrected_ms` là −3,5 ms (τ đã sửa = 129,5 ms). Sai số calib ban đầu bị hấp thụ một phần vào ước lượng trễ; dùng calib đã sửa giảm sự đánh đổi giữa lỗi hình học và lỗi thời gian.

## 5. Bốn lỗi cài sẵn

| Lỗi | Triệu chứng (thông báo của test trước khi sửa) | Nguyên nhân | Cách sửa |
|---|---|---|---|
| B1 `camera.normalize` | `normalize sai với ảnh 1280×720: kiểm lại cx, cy lấy từ đâu trong K` | Lấy cx từ K[1,2] và cy từ K[0,2] | Dùng K[0,2] cho u, K[1,2] cho v |
| B2 `frames.chain` | `chain(A, B) phải bằng A @ B` | Nhân ma trận mới ở bên trái làm đảo thứ tự biến đổi | Cập nhật `out = out @ T` |
| B3 `frames.R_B_from_C` | `(1; 0,5; 10) trong {C} = (10; −1; −0,5) trong {B}` | Hàng y_B có dấu dương sai | Hàng y_B = [−1, 0, 0] |
| B4 `timing.camera_time` | `ghép theo thời điểm đo, không theo lúc nhận` | Dùng `t_recv`, bị trễ bởi truyền/driver | Trả `t_meas` |

## 6. Đối chiếu dự đoán

1. Đúng: S0 vẫn có RMS 8,343 px trước sửa calib; sau sửa còn 0,081 px.
2. Đúng: sau khi sửa calib, S1 có dịch 0,194 m khi giả τ=0; tìm τ=129,5 ms làm dịch gần 0.
3. Đúng: Δu thay đổi từ 4,92 px ở 5,68 m đến 9,79 px ở 29,66 m; fit có thành phần b/Z = −34,401/Z và thành phần góc 10,915 px.
4. Đúng: S1 1,500 m/s dịch 0,194 m, S2 0,750 m/s dịch 0,094 m; tỷ số dịch 2,061.
5. Đúng: S3 có đáy rất nhọn tại ~130 ms, trong khi S0 gần phẳng và S2 chỉ biến thiên nhỏ.
6. Đúng: sai số encoder 0,591 m, IMU 31,248 m, giữ GNSS cuối 45,000 m sau 30 s.

## 7. Deskew

RMS khoảng cách từ điểm tường tới đường thẳng, trước/sau deskew: 0,140834 / 0,016691 m (`results/cp5_deskew.json`, trung vị 32 vòng quét S3).

Deskew đưa từng điểm trong cùng vòng quét về pose lúc đầu vòng, nên giảm méo chuyển động của tường. Nó không sửa sai extrinsics, sai timestamp gốc, hay sự dịch giữa các vòng quét và ảnh nếu chưa bù τ.

## 8. Giới hạn

Log mô phỏng dùng cọc và tường đứng yên, nhãn cọc đã biết và odometry được coi là chuẩn. Robot thật có vật chuyển động, occlusion, phản xạ LiDAR không đều, sai odometry, rung và độ trễ thay đổi; các yếu tố đó làm cost nhiễu, có thể gây ghép sai cọc và khiến ước lượng θ, d, τ kém chính xác. Cần kiểm lại trên dữ liệu thật ở nhiều tốc độ, khoảng cách và điều kiện ánh sáng.
