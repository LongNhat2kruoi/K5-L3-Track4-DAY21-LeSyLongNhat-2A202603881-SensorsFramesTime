# Tự đánh giá (Reflection)

## Dùng AI

| Công cụ | Dùng cho việc gì | Chỗ AI gợi ý sai và cách bạn phát hiện |
|---|---|---|
| OpenAI Codex | Đọc hướng dẫn, gợi ý và triển khai các hàm trong `starter/`, đối chiếu test, phân tích số đo, soạn báo cáo | Bản đầu của `world_shift` nội suy tất cả tâm cọc, kể cả vòng quét ở mép log ngoài khoảng odom; `run.py all` báo `ExtrapolationError`. Đã giới hạn thời điểm truy vấn cho các vòng ngoài đoạn cần tính và chạy lại thành công. |

Nếu không dùng AI, ghi "không dùng" trong bảng. Mô tả một kết quả bạn tự kiểm chứng và cách kiểm tra.

## Việc tốn nhiều thời gian nhất

Hiệu chuẩn extrinsics và kiểm tra phối hợp với τ trên log riêng. Đã tự kiểm chứng kết quả bằng 34 test CP1–CP5, `evaluate.py` đạt 70/70 điểm công khai và `run.py all` tạo đầy đủ số đo: RMS S0 giảm từ 8,343 xuống 0,081 px.

## Một điều bạn sẽ kiểm tra ngay khi làm với robot thật

Kiểm tra timestamp của LiDAR có ghi lúc đo thật hay lúc driver nhận, rồi đối chiếu với camera bằng đoạn quay tại chỗ.
