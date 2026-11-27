# MAX wheels phase 1 — ghi chú làm việc

Firmware ESP-IDF cho ESP32-S3, xem README.md cho đấu nối và ý nghĩa log.

## Build / nạp / đọc log

ESP-IDF 5.5.2 nằm ở `D:\esp\v5.5.2\esp-idf`, tools ở `D:\.espressif`. Không dùng `idf.py` trực tiếp trong shell thường (IDF_PATH trống, Python 3.14 hệ thống làm export.ps1 lỗi) — dùng wrapper:

```powershell
powershell -ExecutionPolicy Bypass -File scripts\idf.ps1 build
powershell -ExecutionPolicy Bypass -File scripts\idf.ps1 -p COMx flash
```

`idf.py monitor` cần terminal tương tác, không chạy được khi tự động. Dùng `scripts/bench.py` bằng Python của venv IDF:

```powershell
D:\.espressif\python_env\idf5.5_py3.11_env\Scripts\python.exe scripts\bench.py --list
D:\.espressif\python_env\idf5.5_py3.11_env\Scripts\python.exe scripts\bench.py --reset --until "ready=\d" --seconds 15
```

Log lưu trong `logs/`, Backtrace được giải mã tự động từ `build/max_wheels_phase1.elf`.

Bài test hai bánh: `tools/wheel_test.py --port COMx` (chỉ discovery) hoặc thêm `--confirm-lifted` (d, l, r, b). `--replay <log>` phân tích lại log không cần board.

## An toàn motor

- Phím `l`, `r`, `b` làm bánh quay. Chỉ gửi (`--allow-motion`) khi người dùng vừa xác nhận trong lượt hội thoại hiện tại rằng bánh đã kê khỏi sàn và có cách ngắt nguồn truyền động.
- `s` (dừng) và `d` (discovery) gửi được không cần hỏi.
- Flash firmware mới để chạy bánh cũng chờ cùng lượt xác nhận đó.
- Không tự đổi `runSpeed`, `runUs`, `noMotionUs` hay mapping chân để "thử xem" — đề xuất trước.
