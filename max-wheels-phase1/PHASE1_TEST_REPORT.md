# MAX Buddy Phase 1 — Báo cáo test hai bánh

Ngày test: 2026-11-25. Firmware cuối: build `logs/build_zerozone_20261125_151548.log`, đã nạp vào board. Test hồi quy sau bản cuối: `logs/wheel_test_20261125_151617.log` (PASS).

## 1. Kết luận

**Phần lõi của Phase 1 đạt trên bánh thật.** ESP32-S3 nhận diện được hai Smart Motor zin, chạy riêng từng bánh, chạy cả hai, dừng đúng lúc theo lệnh và giữ hai bánh đứng yên khi rảnh. Người test đã nhìn trực tiếp và xác nhận đúng bánh, đúng thứ tự, đúng chiều tiến.

**Phase 1 chưa hoàn tất.** Bốn hạng mục trong đặc tả chưa được test (mục 6). Trong đó, mục **mất DATA khi đang chạy** là rủi ro an toàn: ở một lần test trước khi sửa, bánh phải tự chạy nhanh dần khi bus ngừng gửi lệnh. Cho tới khi test xong mục này, **phải luôn có cách ngắt nguồn motor bằng tay** khi chạy bánh.

## 2. Cấu hình bench

| Mục | Giá trị |
|---|---|
| Board | ESP32-S3 DevKitC-1 N16R8 (esptool đọc được: QFN56 rev v0.2, PSRAM 8 MB, flash 16 MB) |
| Cổng | COM12, USB-UART CH343, 115200 baud |
| ESP-IDF | 5.5.2 tại `D:\esp\v5.5.2\esp-idf`, Python 3.11 venv (xem mục 7) |
| Bus motor | GPIO17 TX open-drain + GPIO18 RX cùng vào một chân LV của BSS138, HV vào DATA motor đầu chuỗi |
| Chuỗi motor | slot 0 = bánh **trái** của robot (nối thẳng vào bus), slot 1 = bánh **phải** (nối sau). Trái/phải tính theo robot khi nhìn về hướng tiến |
| Tốc độ thử | `0x44` |
| Nguồn motor | **5 V** (người test xác nhận). Mọi số đo tốc độ trong báo cáo là ở 5 V; pin NiMH gốc của MAX (~6–7 V khi đầy) có thể cho tốc độ và lực khác |

## 3. Kết quả test cuối

Lệnh chạy: `python tools/wheel_test.py --port COM12 --confirm-lifted --keys "R@5,L@5,B@5" --gap 3`
Log: `logs/wheel_test_20261125_145714.log` (kèm `_raw.log`, `.json`). **Kết luận: PASS.**

| Bước | Bánh được lệnh | Bánh còn lại | Thời gian chạy | STOP → sau 300 ms | Rảnh 3 s sau lượt |
|---|---|---|---|---|---|
| Phải 5 s | 49/49 mẫu hợp lệ, đổi vị trí 43 lần | trái đứng yên (76) | 4,95 s | phải 24 → 24 | không bánh nào nhúc nhích |
| Trái 5 s | 50/50, đổi 46 lần | phải đứng yên (24) | 4,95 s | trái 54 → 54 | không bánh nào nhúc nhích |
| Cả hai tiến, đặt 10 s, `s` ở giây 5 | 50/50 và 49/49, đổi 45 lần mỗi bánh | — | 4,95 s | 37 → 37, 48 → 48 | không bánh nào nhúc nhích |

- Firmware báo `stop reason=console_stop` khoảng 16 ms sau khi nhận `s` (đo phía máy tính, gồm cả trễ USB).
- Tốc độ đo từ vị trí ở `0x44`: khoảng 13–15 vòng/phút, hai bánh gần như bằng nhau (lượt 10 s: trái −2,25 vòng, phải +2,20 vòng trong 9,9 s; log `wheel_test_20261125_143902`).
- Người test xác nhận bằng mắt: thứ tự phải → trái → cả hai, dừng đúng khoảng 5 s, lượt cả hai bánh làm robot đi **tiến**.

**Chạy lùi** (`--keys "f,R@5,L@5,B@5,f"`, log `logs/wheel_test_20261125_151129.log`): PASS. Script tự kiểm tra chiều bằng dấu quãng đi của vị trí. Quy tắc lấy từ chiều tiến đã được xác nhận bằng mắt: mã `0x3n` làm vị trí giảm, `0x2n` làm tăng.

| Lượt lùi | Mã hướng | Quãng đi | STOP → 300 ms |
|---|---|---|---|
| Phải 5 s | `34` | −95 mã | 31 → 31 |
| Trái 5 s | `24` | +93 mã | 52 → 52 |
| Cả hai 5 s | `24` / `34` | +96 / −100 mã | 69 → 69, 8 → 8 |

Các lượt test khác: `wheel_test_20261125_144013` (`l r b` 1,5 s, chạy trước khi sửa lệnh STOP); `wheel_test_20261125_143902` (cả hai bánh chạy đủ 10 s).

## 4. Các lỗi đã tìm và sửa

Thứ tự đúng như lúc phát hiện. Mỗi bước được build, nạp và chạy lại trên board.

| # | Triệu chứng | Nguyên nhân | Sửa | Bằng chứng |
|---|---|---|---|---|
| 1 | Mọi lần nhận báo `transport_error` | `signal_range_min_ns = 20000` vượt mức tối đa của bộ lọc nhiễu RMT (~3187 ns) nên driver từ chối | Đặt 3000 ns (xung hợp lệ ngắn nhất ~180 µs) | `bench_20261125_141222`: chuyển sang `no_reply` |
| 2 | Có xung về nhưng vẫn `no_reply` | Motor kéo LOW mở đầu ngay khi TX xong, RX mở muộn nên mất cạnh xuống; bản ghi bắt đầu bằng HIGH | Decoder chấp nhận bản ghi bắt đầu bằng HIGH, vẫn kiểm tra độ rộng từng bit (`protocol.h`) | `bench_20261125_141704`: `FE→FE`, `FC→05` cả hai slot, `ready=1` |
| 3 | Bánh chỉ giật ~1/10 vòng rồi đứng, sau đó không quay | Firmware gửi frame **hướng một lần** rồi lặp frame **tốc độ**. Motor cần frame hướng liên tục | Gửi tốc độ một lần, rồi phát frame hướng liên tục, hỏi phản hồi luân phiên (PDF 01/02, capture diễn đàn, DriveTest) | `wheel_test_20261125_143902`: chạy đủ 10 s |
| 4 | Thiếu bước vào chế độ vận hành | Sau type `05`, MeccaBrain gửi `FF 00 00 FE FE Cn` (trace PDF 02) | Thêm bước này cuối discovery | log `discovery operate` |
| 5 | Bánh phải không dừng sau STOP, tự chạy nhanh dần (~30 rpm, cao hơn mức tối đa 21 rpm), kể cả khi nhận `0x20` liên tục | Dùng `0x20` làm lệnh dừng theo PDF 01, nhưng motor phải không coi đó là dừng. Sau STOP bus im lặng | Dừng bằng `0x00` (như `DIR_STOP` của robot-max-controller và trace MeccaBrain), và lúc rảnh **phát `FF 00 00 FE FE` liên tục** | `wheel_test_20261125_145049` (lỗi), `145714` (PASS) |
| 6 | Lượt "5 s" thực tế chạy ~7,8 s | Script đọc `read(4096)`; driver CH343 chờ đủ 4 KB nên log về trễ ~1,5 s | Đọc đúng số byte đang chờ (`in_waiting`) | `145714`: chạy 4,95 s |
| 7 | `stop_confirmed` báo đúng dù bánh vẫn trôi | Chỉ kiểm tra phản hồi hợp lệ | Chỉ báo `stop_confirmed` khi vị trí lúc STOP bằng vị trí sau 300 ms; nếu khác thì báo `still_moving` | replay `144013` chuyển thành FAIL đúng |
| 9 | Hai bánh dừng lệch nhau (0,2–1,3 s) | Mỗi bánh tự dừng khi đủ mã của riêng nó | Mọi lệnh đi qua một hàm chuyển động chung: bắt đầu cùng frame, **dừng cùng frame `00 00`** khi trung bình quãng hai bánh đủ đích | `wheel_test_20261125_155250` |
| 10 | Thêm "giữ bánh đi trước" để đồng bộ → **bánh giật cục**, chậm ~1/3 | Cơ chế không có trong code tham khảo; đọc vị trí luân phiên tạo lệch giả ~1 mã | **Bỏ hẳn**, chạy tự do như robot-max-controller (người test xác nhận êm) | `154900` (giật), `155250` (êm) |
| 11 | Lượt có đích (1 vòng, xoay) lố: dừng chung theo trung bình → bánh nhanh lố ~5 mã; ở `0x44` bánh phải lố 0–3 mã; ở `0x4F` bánh trái chạm đích ở tốc độ max | Hai bánh lệch tốc độ; mỗi bánh chỉ được đọc ~100 ms/lần; vùng giảm tốc cố định 8 mã bị nhảy qua ở tốc độ cao | Mỗi bánh dừng khi **chính nó** đủ mã (byte của nó trong frame chung thành `00`); còn ≤ max(8 mã, quãng đi trong 0,4 s) thì một frame tốc độ hạ bánh đó về `0x42` (giảm tốc như `rampSpeedTo`); còn ≤ 4 mã thì hỏi vị trí bánh đó mọi frame | `160540` (`0x44`), `160954` (`0x4F`): cả hai bánh lệch 0 mã, người test xác nhận giấy về đúng chỗ |
| 8 | Ở `0x42`, báo `suspected_stall` khi bánh đang quay qua mốc 0 | Motor trả `0` trên ~7–8 mã; ở ~7 rpm mất 600–700 ms, chạm ngưỡng 650 ms | Chỉ khi đang đọc `0`: ngưỡng = max(650 ms, 1,5 × thời gian đi 8 mã ở tốc độ **đo được** của bánh đó), dự phòng 1,5 s nếu chưa đo được, trần 2 s. Log thêm `stall_limit_ms=` | `151617`: `0x42` dùng ngưỡng 995–1125 ms → PASS; `0x44` vẫn 650 ms |

Đã thử và loại trừ: giả thuyết mã `34` hỏng (`wheel_test_20261125_143409`: cả `24` và `34` đều không chạy khi gửi hướng một lần, tức lỗi nằm ở trình tự lệnh).

## 5. Giao thức đã kiểm chứng trên bánh thật

- **Frame host:** `FF C0 C1 C2 C3 CHK`, 2400 baud 8N2, LSB trước. `C0` → slot 0 (trái), `C1` → slot 1 (phải). Checksum: tổng 4 byte, `s += s>>8`, `s += s<<4`, lấy nibble cao, nibble thấp là slot được hỏi. Khớp 10/10 frame mẫu trong `MAX_BUDDY_MOTOR_LOGIC.md` và các capture `FF 45 20 FE FE 93`, `FF 24 00 FE FE 40`.
- **Phản hồi:** LOW mở đầu ~2 ms (RMT thường bỏ lỡ), 8 bit LSB trước. Bit 1 có HIGH ~780–910 µs, bit 0 có HIGH ~260–330 µs.
- **Discovery:** `FE` → `FE`, `FC` → `05` cho từng slot, sau đó `00 00` cho cả hai slot. Mỗi lượt discovery mới thường có 2–3 lần `no_reply` (`pulses=-1`) trước khi motor trả lời. Firmware thử lại tối đa 12 lần nên không ảnh hưởng.
- **Chạy:** frame tốc độ `0x42…0x4F` **một lần** (motor nhớ tốc độ), rồi frame hướng **liên tục**. Tiến: trái `0x34`, phải `0x24`. Bánh không chạy nhận `0x00`.
- **Dừng:** `00 00`, rồi `40 40` để xoá tốc độ đã nhớ, rồi tiếp tục phát `00 00` lúc rảnh. **Không dùng `0x20`.**
- **Tốc độ đo (bánh kê, không tải):** `0x42` ≈ 7–8 rpm, `0x44` ≈ 14–15 rpm, `0x4F` ≈ 30 rpm (~40 mã/s, ~12,6 cm/s), cao hơn mức 21 rpm trong tài liệu. 1 vòng ở `0x4F` mất ~2,7 s kể cả đoạn giảm tốc.
- **Giới hạn của cảm biến khi kiểm tra vị trí:** nếu bánh bắt đầu hoặc dừng trong vùng `0`, cảm biến báo `0` trên ~36° nên không thấy được độ lố (log `160608` báo lệch 0 nhưng mắt thấy lệch nhiều). Bài test chính xác phải đặt bánh ngoài vùng 0 trước.
- **80 mã = đúng 1 vòng bánh (đã kiểm chứng):** phím `o` cho mỗi bánh quay đến khi quãng mã đủ 80 rồi dừng. Trái 20 → 20, phải 16 → 16, mất 8,3 s ở `0x42`. Người test dán giấy lên bánh, xác nhận giấy về đúng vị trí cũ (log `wheel_test_20261125_152910`).
- **Xoay tại chỗ (bench, chưa kiểm chứng trên sàn):** T = 190 − 37 = 153 mm tâm-tâm. Mỗi bánh quay góc/360 × T/D vòng: 90° = 38 mã, 180° = 77 mã. Phím `q`/`e` xoay trái/phải 90°, `Q`/`E` 180°. Xoay trái: trái `24`, phải `24`; xoay phải: `34`, `34`. Bench ở `0x42` (log `wheel_test_20261125_154127`): cả 4 lượt PASS, dừng đúng 38/77 mã (một lần 78). Góc tính ra 89,4° / 182,4° / 181,2°. Hai bánh **không tới đích cùng lúc**: chênh 0,16–0,36 s ở 90°, 0,8–1,3 s ở 180°, vì ở `0x42` bánh trái chậm hơn (~6,8 vs ~7,8 rpm). Trên sàn, khoảng chênh đó làm robot vừa xoay vừa trượt nhẹ.
- **Quãng đường (ước lượng, chưa hiệu chuẩn trên sàn):** đường kính bánh 80 mm (đo bằng thước) → chu vi ≈ 251 mm/vòng. Quãng = (quãng mã mở vòng / 80) × 251 mm. Ở `0x44` ≈ 63 mm/s (5 s ≈ 30–32 cm, 10 s ≈ 55–56 cm); ở `0x42` ≈ 32 mm/s. Dấu của quãng mã là chiều vị trí, không phải chiều robot: khi tiến, trái giảm, phải tăng.
- **Vị trí:** `0…79` (80 mã/vòng, ~4,5°/mã). Khi tiến, trái giảm dần, phải tăng dần. Quanh mốc 0 có **vùng chết**: motor trả `0` liên tục trên một cung khá dài (~400 ms ở 15 rpm). `position=0` là vị trí hợp lệ; mất phản hồi được log riêng là `valid=0 position=none`.

## 6. Chưa test / rủi ro còn lại

| Hạng mục (đặc tả §7) | Trạng thái | Ghi chú |
|---|---|---|
| **Mất DATA khi đang chạy / ESP treo** | **Chưa test, rủi ro an toàn** | Diễn đàn nói motor tự dừng khi không còn nhận lệnh, nhưng trên bench bánh phải tự chạy nhanh dần khi bus im (lúc dùng `0x20`). Chưa biết motor làm gì khi mất bus với firmware hiện tại. Luôn để sẵn cách ngắt nguồn motor |
| Chạy lùi (phím `f`) | **PASS theo log** (`wheel_test_20261125_151129`), chờ xác nhận bằng mắt | Phải `34`: −95 mã, trái `24`: +93 mã, cả hai: +96/−100; dừng ngay, rảnh đứng yên |
| Tốc độ thấp nhất `0x42` | **PASS sau khi sửa** (lỗi: `wheel_test_20261125_151322`; sửa: `151617`) | Trái ~6,8 rpm, phải ~7,8 rpm. Vùng `0` rộng ~7–8 mã, bánh đọc `0` liên tục 600–700 ms ở `0x42` (200–400 ms ở `0x44`) → trước khi sửa báo `suspected_stall` giả. Đã sửa bằng cách bù vùng 0 (mục 4, #8). Ngưỡng 650 ms giữ nguyên ngoài vùng 0 |
| Kẹt thật với tải có thể nhả | Chưa test | Đường phát hiện kẹt đã chạy đúng ở bánh không quay (lỗi #3). Do bù vùng 0, nếu bánh kẹt **đúng ở vị trí 0** khi chạy chậm thì phát hiện sau ~1–1,5 s thay vì 0,65 s; nên thử cả trường hợp này |
| Mất DATA khi đang dừng → discovery lại | Chưa test | |
| Đổi hướng khi đang chạy, ramp tốc độ | Ngoài phạm vi bench hiện tại | |
| Đi thẳng chính xác (hai bánh bằng nhau) | **Chưa đạt, cần đo trên sàn** | Chạy tự do, hai bánh sát nhau ±2 mã, nhưng khi một bánh qua vùng 0 thì bộ điều tốc trong motor xao động, lệch nhảy tới ~8 mã (25 mm, ~9° hướng) trong 1 vòng. Lượt `o` FAIL (`155250`: −85/+77). Xoay tại chỗ không bị ảnh hưởng vì góc phụ thuộc tổng quãng (90,6°, 181,2°). Nếu trên sàn cần sửa: chỉnh mã tốc độ từ từ như code tham khảo, **không giữ bánh** |
| Chiều quay mỗi bánh khi chạy riêng | Chỉ xác nhận gián tiếp | Người test xác nhận lượt cả hai bánh làm robot tiến |

Lưu ý khác:
- `MAX_BUDDY_MOTOR_LOGIC.md` §4 và §7 còn mô tả trình tự cũ ("gửi frame hướng trước rồi lặp frame tốc độ") và chưa có mã dừng `0x00`. Nên cập nhật theo mục 5 ở trên.
- `sdkconfig` đang khai báo flash 2 MB trong khi chip có 16 MB (bootloader cảnh báo). Không ảnh hưởng bench.
- Board đích `max-buddy-s3` (repo datvt-pexdia/max-buddy) dự kiến dùng **GPIO18 cho chân bật loa (`AUDIO_PA_EN`)**, trùng chân RX bus motor của bench. Khi ghép phải chọn lại chân. Repo đó chưa có code motor (`max_wheels`/`max_bus` mới là placeholder).

## 7. Công cụ và cách chạy lại

```powershell
# Build / nạp (tự kích hoạt ESP-IDF 5.5.2 trên ổ D:, ưu tiên Python 3.11)
powershell -ExecutionPolicy Bypass -File scripts\idf.ps1 build
powershell -ExecutionPolicy Bypass -File scripts\idf.ps1 -p COM12 flash

$py = "D:\.espressif\python_env\idf5.5_py3.11_env\Scripts\python.exe"
& $py tools\wheel_test.py --port COM12                                   # chỉ discovery, bánh không quay
& $py tools\wheel_test.py --port COM12 --confirm-lifted --keys lrb       # bài test 1,5 s
& $py tools\wheel_test.py --port COM12 --confirm-lifted --keys "R@5,L@5,B@5" --gap 3
& $py tools\wheel_test.py --replay logs\<file>_raw.log                   # phân tích lại log, không cần board
& $py scripts\bench.py --port COM12 --reset --seconds 10                 # đọc log tự do, giải mã Backtrace
```

Phím console của firmware: `l/r/b` chạy 1,5 s; `L/R/B` chạy 10 s; `f` đảo chiều cho các lượt sau; `<` / `>` giảm/tăng tốc độ cho các lượt sau (`0x42…0x4F`, mặc định `0x44`); `o` cả hai bánh quay đúng 1 vòng rồi tự dừng (giới hạn 15 s); `s` dừng; `d` chạy lại discovery.

Tiêu chí PASS của `wheel_test.py` cho mỗi lượt:
- kết thúc đúng lý do (`time_limit` hoặc `console_stop` khi có `@N`);
- bánh được lệnh có phản hồi hợp lệ và đổi vị trí ít nhất 2 lần;
- bánh còn lại đứng yên;
- cả hai bánh đứng yên sau STOP 300 ms;
- không bánh nào nhúc nhích trong lúc rảnh giữa các lượt.

Script dừng chuỗi khi có fault hoặc mất phản hồi cả hai bánh, và luôn gửi `s` trước khi đóng cổng.

## 8. File đã thay đổi

| File | Thay đổi |
|---|---|
| `main/main.cpp` | Sửa RMT; trình tự chạy và dừng mới; bước `00 00` sau discovery; giữ bus bằng `0x00` lúc rảnh và log `idle`; log `tx=`, `pulses=`, `run begin/end`, `stop_reply`, `still_moving`; phím `L/R/B/f`. Không đổi `runSpeed`, `runUs`, `noMotionUs`, `forwardCcw`, chân GPIO |
| `main/protocol.h` | Decoder chấp nhận bản ghi bắt đầu bằng HIGH |
| `tools/wheel_test.py` | Mới: runner test có timeout, log gốc, phân tích, chế độ replay |
| `scripts/idf.ps1`, `scripts/bench.py` | Mới: wrapper build/nạp; monitor không tương tác |
| `README.md`, `CLAUDE.md` | Cập nhật trình tự lệnh, định dạng log, cách test, quy tắc an toàn |

Bản build trước khi sửa log được lưu ở `logs/baseline_20261125_141906.bin` (build `logs/build_baseline_20261125_141906.log`).

## 9. Đề xuất bước tiếp

1. Test mất DATA: ngắt DATA khi motor đang **dừng** trước; sau đó, nếu có cách ngắt nguồn an toàn, xem motor làm gì khi bus im lúc đang chạy. Kết quả quyết định có cần watchdog hoặc rơ-le cắt nguồn phần cứng hay không.
2. ~~Test lùi~~ (đã PASS theo log, chờ xác nhận bằng mắt).
3. ~~Đo `0x42`~~ và ~~sửa báo kẹt giả ở vùng 0~~ (đã xong, lỗi #8).
4. Cập nhật `MAX_BUDDY_MOTOR_LOGIC.md` theo mục 5.
