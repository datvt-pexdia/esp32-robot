# MAX Buddy — test cảm biến IR (Meccano M.A.X. smart module type 0x04)

Firmware riêng, tách khỏi `max-wheels-phase1`. **Không điều khiển motor**: nếu motor nằm trên cùng chuỗi, chúng chỉ nhận `0x00` (dừng) liên tục.

## Đấu nối

- Bus giống bench bánh xe: GPIO17 (TX open-drain) và GPIO18 (RX) cùng vào một chân LV của BSS138, HV nối DATA chuỗi module.
- **Nguồn:** chưa tìm được tài liệu nào ghi điện áp port smart module hoặc của cảm biến IR. Cảm biến dùng cùng giắc 3 dây (nguồn, GND, DATA) và cùng giao thức với motor, nên cách an toàn nhất là **cắm nối tiếp vào chuỗi motor đang chạy được**, dùng chung nguồn và mức DATA. PDF 02 (mục 5) có trace MeccaBrain chạy cấu hình "motor + cảm biến trên một chuỗi"; khi đó cảm biến là slot 2.
- **Cấu hình đang dùng (2026-11-25): cảm biến cắm một mình (slot 0)**, thay vào đúng giắc của chuỗi motor: cùng nguồn **5 V** (motor đã chạy ổn ở mức này), GND chung và DATA (HV của BSS138).

## Giao thức

| Bước | Frame | Phản hồi |
|---|---|---|
| Dò | `FF FE FE FE FE An` (vòng qua 4 slot) | `FE` nếu có module |
| Hỏi loại | byte slot = `FC` | `04` = cảm biến IR (`05` = motor) |
| Khởi động IR | byte slot = `DF` (MeccaBrain gửi lúc khởi động) | `00` |
| Đọc | byte slot = `DD`, ví dụ `FF DD FE FE FE 7n` khi IR ở slot 0 | 4 bit cao = mắt trái, 4 bit thấp = mắt phải |

Nguồn: [Arduino forum — Meccano MAX and Arduino](https://forum.arduino.cc/t/meccano-max-and-arduino/533601) (bài 19, 36, 41, 52), `01-Meccano-MAX-Control-codes.pdf`, `02-Meccano-MAX-command-codes-starting.pdf`.

**Chưa có driver IR nào đã kiểm chứng**, nên firmware có 3 cách đọc để so sánh (phím `1`/`2`/`3`, `m` = chế độ kế tiếp):

| Phím | Chế độ | Nguồn | Khởi động | Lệnh đọc | Cách hiểu byte |
|---|---|---|---|---|---|
| `1` | `forum` (mặc định) | Arduino forum | `DF` ×5 | `DD` | nửa trái / nửa phải |
| `2` | `pdf` | PDF 01 (PDF 02 chỉ có phần dò) | không | `DD` | nửa trái / phải, 0 … 0xD, ~12 mm/bước |
| `3` | `mc` | [MeccaChannel](https://github.com/MrDreamBot/MeccaChannel) `MeccaMaxIRDevice` (tác giả ghi "not working yet") | không | `A0` | cả byte, mm ≈ 962 − 6,75 × byte |

Mỗi lần chạy, `tools/ir_capture.py` đo lần lượt cả 3 chế độ, mỗi chế độ 3 s (`--mode forum|pdf|mc` để đo một chế độ). Chế độ nào có trả lời, mỗi nửa byte đổi đúng theo mắt bị che và đổi theo khoảng cách thì là chế độ đúng.

**Thang đo chưa chắc:** số lớn hơn = vật xa hơn. Đo thử trên diễn đàn: `0x22` ≈ 50 mm, `0x66` ≈ 100 mm, `0xAA` ≈ 150 mm (≈ 12,5 mm/bước), có người nói không tuyến tính. PDF 01 ghi `0xD` ≈ 2 m, mâu thuẫn với các điểm đo trên. Firmware in `left_mm~`/`right_mm~` = bước × 12,5 mm **chỉ để tham khảo**. Cần đo lại bằng thước.

## Build / nạp / đọc

Từ thư mục `max-wheels-phase1`:

```powershell
powershell -ExecutionPolicy Bypass -File scripts\idf.ps1 -C ..\max-ir-test build
powershell -ExecutionPolicy Bypass -File scripts\idf.ps1 -C ..\max-ir-test -p COM12 flash
D:\.espressif\python_env\idf5.5_py3.11_env\Scripts\python.exe scripts\bench.py --port COM12 --reset --seconds 20
```

Log in ra:
- `discovery ...` và `module slot=N type=.. name=..` cho từng slot;
- `ready=1 ir_slot=N mode=forum`;
- `ir ... mode=.. cmd=DD rx=XX value=V left=L right=R ...` (chế độ `mc` in thêm `mc_mm~`).

Phím console: `d` dò lại, `v` bật/tắt in mọi lần đọc (mặc định bật, khoảng 20 lần/s), `1`/`2`/`3`/`m` đổi chế độ đọc.

Sau khi test xong, nạp lại firmware bánh xe từ `max-wheels-phase1` nếu cần chạy motor.

## Kịch bản test

**Chuẩn bị:** cảm biến cắm một mình vào giắc của chuỗi motor (slot 0), cùng nguồn và DATA; thước; bìa trắng khoảng A5; một vật tối màu; phía trước trống khoảng 1 m. Trái/phải tính theo hướng cảm biến nhìn ra (như khi lắp trên robot).

| # | Bài | Người test làm | Kiểm tra | Đạt khi |
|---|---|---|---|---|
| 1 | Nhận diện | — | `module slot=...` | slot 0 = `04`, slot 1–3 trống |
| 2 | Nền, nhiễu | Để trống 10 s | Giá trị nền, dao động, tỉ lệ lỗi | OK ≥ 95%, dao động ≤ 1 bước |
| 3 | Trái/phải | Che riêng từng mắt ở ~5 cm, 5 s | Chỉ nibble của mắt đó đổi | Không đảo |
| 4 | Thang đo | Bìa trắng giữa phía trước ở 2, 4, 6, 8, 10, 12, 14 cm đo bằng thước 14 cm; 21 và 29,7 cm dùng cạnh tờ A4 (hoặc 28 cm = 2 lần thước, đánh dấu bút chì) (mỗi mốc ~11 s) | Bảng cm → giá trị | Tăng đơn điệu; xác định tầm xa tối đa |
| 5 | Màu | Vật tối ở 10 và 20 cm | So với bìa trắng | Ghi độ chênh |
| 6 | Góc (tuỳ chọn) | Bìa 10 cm chếch 30–45° trái/phải | Mắt nào thấy | Ghi vùng nhìn |
| 7 | Tốc độ cập nhật | — | Số lần đọc/s từ log | ≥ 10 lần/s |

Kết quả cần có: bảng giá trị → cm đo thật, tầm xa tối đa, độ nhiễu, ngưỡng "vật cản gần" cho hành vi đi dạo. Đọc cảm biến trong lúc motor chạy là bài riêng, làm sau khi ghép firmware.
