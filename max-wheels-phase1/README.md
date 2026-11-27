# MAX Buddy — Phase 1, debug hai bánh

Firmware bench ESP-IDF 5.4+ cho ESP32-S3. Log về máy tính qua USB-UART, 115200 baud. Mỗi lượt chạy có giới hạn 1,5 giây và cần lệnh mới từ monitor. Ngưỡng kẹt 650 ms là giá trị thử, cần chỉnh theo log trên bánh thật.

## Đấu thử

- Giữ hai Smart Motor zin mắc chuỗi như hiện tại. Cấp nguồn motor theo cấu hình đã chạy được và nối chung GND với S3. Dùng một bộ điều khiển trên đường DATA trong lúc thử.
- GPIO17 (TX open-drain) và GPIO18 (RX input) cùng vào **một nút DATA phía 3,3 V** của BSS138. Đầu tương ứng bên HV nối DATA motor. Đây là hai GPIO trên cùng một dây bus, tránh nhầm thành hai dây DATA motor.
- Nối LV vào 3V3, GND chung, HV vào mức cao phù hợp với bus đã xác nhận. BSS138 cung cấp đường kéo lên; GPIO17 nhả đường khi phát bit HIGH hoặc đứng chờ. Cả hai GPIO đổi được trong main.cpp nếu đã dùng cho phần khác.
- Kê hai bánh lên khỏi sàn cho lượt thử đầu. Firmware gửi STOP qua DATA; nếu đường DATA bị đứt thì phải dừng bằng cách cắt nguồn truyền động.

## Build và chạy

```text
idf.py set-target esp32s3
idf.py -p COMx flash monitor
```

Thay COMx bằng cổng của đầu USB-UART trên DevKit. Khi firmware báo ready=1, gõ l để chạy bánh trái, r để chạy bánh phải, b để chạy cả hai, s để dừng, d để chạy lại discovery. Bản thử dùng mã tốc độ 0x44. Xác nhận chiều ở từng bánh trước khi đặt xuống sàn; hai cờ forwardCcw có thể đổi theo cách lắp thực tế.

| Điều cần thấy | Dấu hiệu trong log |
|---|---|
| Nhận diện cả hai motor | Mỗi slot đi từ phản hồi FE đến mã loại 05. |
| Đúng thứ tự trái/phải | l chỉ quay bánh trái, r chỉ quay bánh phải. Nếu bị đảo, kiểm tra lại vị trí chuỗi trước khi sửa mapping. |
| Bánh đang quay | valid=1, position đổi theo thời gian. Vị trí có thể nhảy khi qua mốc 0. |
| Bánh ở đúng vị trí 0 | valid=1, position=0. |
| Mất DATA hoặc frame xấu | valid=0, position=none; status cho biết no_reply, bad_pulse, incomplete hay out_of_range (giá trị > 0x4F). Hai lượt lỗi liên tiếp trên bánh đang chạy kích hoạt feedback_lost. |
| Nghi kẹt | Bánh đang được yêu cầu chạy, phản hồi hợp lệ nhưng vị trí đứng lâu hơn `stall_limit_ms` (650 ms; riêng khi đang đọc `0` được nới theo tốc độ đo, tối đa 2 s, vì motor trả `0` trên ~8 mã quanh mốc 0). Log suspected_stall và gửi STOP cả hai. |
| Vị trí trước/sau STOP | `stop reason=... before=L,R`, rồi `stop_reply phase=stop` (ngay khi STOP) và `phase=settle` (sau 300 ms) cho từng slot. `run end ... stop=stop_confirmed` khi cả hai slot phản hồi hợp lệ và đứng yên; `still_moving` kèm `moving=L,R` khi bánh còn trôi. |

Để thử mất phản hồi, ngắt DATA khi motor đang dừng và chạy lại discovery. Để thử kẹt, chỉ thực hiện trên giá kê với tải thử có thể nhả, sẵn cách ngắt nguồn. Ghi log riêng cho bánh trái, bánh phải, cả hai và các lượt lặp lại. Dừng firmware với Ctrl+] trong idf.py monitor.

## Trình tự lệnh motor (đã kiểm chứng trên bánh thật)

Theo `01-Meccano-MAX-Control-codes.pdf` và `02-Meccano-MAX-command-codes-starting.pdf`:

- Discovery: `FE` → `FE`, `FC` → `05` cho từng slot, sau đó gửi `FF 00 00 FE FE Cn` cho cả hai slot (chế độ vận hành).
- Chạy: frame tốc độ (`0x42…0x4F`) **một lần**, rồi phát frame **hướng** (`0x3n` CCW / `0x2n` CW, tiến = trái `34`, phải `24`) **liên tục**, hỏi phản hồi luân phiên. Motor chỉ quay khi còn nhận frame hướng. Bánh không chạy nhận `0x00`.
- Dừng: `00 00` rồi `40 40`, hỏi cả hai slot. Lúc rảnh firmware vẫn phát `FF 00 00 FE FE` liên tục (như MeccaBrain) và in `idle slot=..` khi vị trí đổi.
- **Không dùng `0x20` làm lệnh dừng:** PDF 01 ghi `0x20`/`0x30` là dừng, nhưng trên bench bánh phải nhận `0x20` liên tục vẫn quay ~30 rpm, và để bus im sau STOP thì bánh phải tự chạy nhanh dần.
- Phím: `l/r/b` chạy 1,5 s, `L/R/B` chạy 10 s, `f` đảo chiều cho các lượt sau.

## Test tự động

```text
python tools/wheel_test.py --port COM12                   # chỉ discovery, bánh không quay
python tools/wheel_test.py --port COM12 --confirm-lifted  # d rồi l, r, b; chỉ khi đã kê bánh
python tools/wheel_test.py --replay logs/<file>_raw.log   # phân tích lại log đã lưu
```

Chạy bằng Python của venv ESP-IDF (có pyserial). Mỗi lần chạy lưu `logs/wheel_test_*_raw.log` (byte gốc), `*.log` (mốc thời gian, lệnh gửi, kết luận) và `*.json`. Một lượt PASS khi stop reason=time_limit, bánh được lệnh chạy có phản hồi hợp lệ và đổi vị trí ít nhất 2 lần, bánh còn lại đứng yên. Script dừng các lượt sau nếu có fault hoặc mất phản hồi cả hai bánh, và luôn gửi s trước khi đóng cổng.

Dòng log mẫu: `sample key=l t_ms=.. slot=0 active=1 cmd=44 status=ok rx=0C valid=1 position=12 changed=1 errors=0 still_ms=..`. Slot 0 là bánh trái, slot 1 là bánh phải.

## Phạm vi xác minh

Khung lệnh và giải mã xung được kiểm tra bằng mẫu tài liệu trên máy phát triển. Phần driver RMT, điện áp, thứ tự đầu ra, thời điểm mở cửa sổ RX, ngưỡng xung và mã tốc độ cần xác nhận trên board thật. Nếu cả hai slot đều no_reply, kiểm tra chân RX có cùng nút DATA với TX, nguồn và GND, rồi đối chiếu timing với trace khởi động dự án. Khả năng phát hiện trượt khi bánh vẫn quay cần một tín hiệu đo chuyển động thân ở phase sau.
