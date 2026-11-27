# MAX IR stream: xem cảm biến IR trực tiếp trên web

ESP32-S3 đọc cảm biến IR (bus GPIO15/16) khoảng 7 lần mỗi giây và gửi từng mẫu qua Wi-Fi (UDP broadcast, cổng 47800). Server Python nhận dữ liệu và hiển thị trên trang web: hai mắt, biểu đồ 20 giây và dòng báo "vật bên trái / phải / giữa". Firmware này không điều khiển motor.

```powershell
$py = "D:\.espressif\python_env\idf5.5_py3.11_env\Scripts\python.exe"

# 1. Nhập Wi-Fi 2.4 GHz (một lần, lưu trong ESP32; mật khẩu gõ ẩn)
& $py ..\max-ir-stream\tools\set_wifi.py --port COM12

# 2. Chạy server, mở http://localhost:8080 (hoặc địa chỉ IP in ra, từ điện thoại cùng mạng)
& $py ..\max-ir-stream\server\ir_server.py

# Chưa có Wi-Fi: đọc thẳng qua cáp USB
& $py ..\max-ir-stream\server\ir_server.py --serial COM12 --no-udp
```

- Lần đầu Windows hỏi quyền tường lửa cho Python thì chọn **Private network**.
- Nếu router chặn broadcast (giao diện vẫn báo "Đang chờ dữ liệu"), đặt IP máy chạy server: `set_wifi.py --port COM12 --server 192.168.x.y`.
- Build/nạp: `powershell -ExecutionPolicy Bypass -File scripts\idf_direct.ps1 -C ..\max-ir-stream -p COM12 flash` (từ `max-wheels-phase1`).
- Mỗi lần chạy server sẽ ghi log CSV vào `logs/ir_stream_<thời gian>.csv`.

Dữ liệu mỗi mẫu: `d9` (analog mắt trái), `da` (analog mắt phải), `dd` (byte phát hiện, nửa cao là mắt trái), `seq`, `t` (ms từ lúc khởi động), `err` (tổng số lần đọc lỗi), `rssi`. Giao diện coi là "thấy vật" khi một mắt cao hơn mức nền ít nhất một ngưỡng (mặc định +24) trong 2 mẫu liền. Ngưỡng chỉnh được bằng thanh trượt. Bấm "Lấy lại mức nền" sau mỗi lần đổi chỗ hoặc bật/tắt đèn.
