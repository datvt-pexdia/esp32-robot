# MAX Buddy — test servo cổ / tay kẹp và mặt LED

Firmware riêng cho các smart module còn lại của Meccano M.A.X.:

| Module | Loại | Trên MAX gốc |
|---|---|---|
| Servo xoay đầu (cổ) | `0x01` | Kênh 2, vị trí 0 |
| Servo kẹp (bàn tay) | `0x01` | Kênh 2, vị trí 1 |
| Mặt LED 8×16 | `0x06` | Kênh 3, một mình |

**Không điều khiển motor**: motor trên chuỗi chỉ nhận `0x00` (dừng). Cảm biến IR có firmware riêng ở `max-ir-test`.

## Đấu nối

Giống bench bánh xe: GPIO17 (TX open-drain) và GPIO18 (RX) chung một chân LV của BSS138, HV nối DATA. Cắm module vào **đúng giắc của chuỗi motor**, cùng nguồn **5 V** và GND chung.

- **Servo:** cắm cổ và tay nối tiếp (cổ trước thành slot 0, tay sau thành slot 1), hoặc cắm từng con một. Servo kéo dòng lớn khi bị giữ, nên nguồn 5 V phải đủ dòng.
- **Mặt:** cắm **một mình**, như trên MAX gốc. Ảnh được gửi bằng xung riêng, có thể làm rối module khác nếu chung chuỗi.

## Giao thức đã dùng

Nguồn: [MrDreamBot/MeccaChannel](https://github.com/MrDreamBot/MeccaChannel), `01-Meccano-MAX-Control-codes.pdf` (tr.5–7), `02-...-starting.pdf` (mục 3–4).

- **Servo:**
  - byte vị trí `0x18…0xE8` (tương ứng khoảng 0–180°); servo trả về vị trí hiện tại;
  - LED `0xF0…0xF7` (bit0 = đỏ, bit1 = xanh lá, bit2 = xanh dương);
  - thả lỏng `0xF9` (PDF 01); lúc khởi động MeccaBrain gửi `0xFA`, đọc vị trí, rồi **giữ đúng vị trí đó**. Firmware làm y như vậy nên khởi động không giật.
- **Mặt:** 4 frame `FF 00 FF 00 FF ..`, rồi ảnh bằng xung:
  - mở đầu: L140, H550, L140 µs;
  - mỗi bit (bit cao gửi trước): bit 1 = H280 + L140, bit 0 = H160 + L260;
  - dữ liệu: 16 byte cột + `0xF5` + checksum (`0xFF − tổng % 255`);
  - kết thúc: H550, rồi L.

  Tổng khoảng 63 ms một ảnh. Thứ tự bit và chiều cột chưa được kiểm chứng; mẫu `corner_first_bit` dùng để xác định.

## Phím console

| Phím | Tác dụng |
|---|---|
| `d` | Dò lại module |
| `n` | Chọn servo kế tiếp |
| `k` | Đổi màu LED servo đang chọn (off → đỏ → xanh lá → vàng → xanh dương → tím → lục lam → trắng) |
| `g` / `a` | Thả lỏng servo bằng `F9` / `FA` (để xoay tay đọc vị trí) |
| `h` | Giữ servo tại vị trí đang đọc |
| `[` `]` | Xoay −8 / +8 bước (khoảng 6°) |
| `{` `}` | Xoay −32 / +32 bước |
| `c` | Về giữa `0x80` |
| `p` | In lại trạng thái servo |
| `f` | Mẫu mặt kế tiếp: tắt hết → sáng hết → bàn cờ → viền → 1 LED góc → nửa trái → mặt mẫu PDF |
| `F` | Bật/tắt gửi lại ảnh mặt mỗi 0,5 s |

## Build / nạp / chạy lệnh

Từ thư mục `max-wheels-phase1`:

```powershell
powershell -ExecutionPolicy Bypass -File scripts\idf.ps1 -C ..\max-modules-test build
powershell -ExecutionPolicy Bypass -File scripts\idf.ps1 -C ..\max-modules-test -p COM12 flash
$py = "D:\.espressif\python_env\idf5.5_py3.11_env\Scripts\python.exe"
& $py ..\max-modules-test\tools\module_cmd.py --port COM12 --reset --seconds 6
& $py ..\max-modules-test\tools\module_cmd.py --port COM12 --keys "k" --seconds 2
```

## Kịch bản test (hỏi đáp: Claude nói làm gì → người test làm → nhắn "xong" → Claude đo)

**An toàn:** tay kẹp có lực, không để ngón tay trong hàm kẹp. Nếu servo đang lắp trên robot, chỉ xoay từng bước nhỏ, vì có giới hạn cơ khí.

### Servo cổ / tay

| # | Bài | Người test | Claude kiểm tra | Đạt khi |
|---|---|---|---|---|
| S1 | Nhận diện | Cắm servo, nhắn "xong" | `module slot=N name=servo` | Đúng số servo, đúng thứ tự |
| S2 | Khởi động êm | Nhìn servo lúc board khởi động | Đọc vị trí rồi `mode=hold` đúng vị trí đó | Servo **không giật** |
| S3 | Màu LED | Nhìn LED sau mỗi lần Claude gửi `k` | Lệnh `F1…F7` | Đúng 7 màu như bảng |
| S4 | Thả lỏng | Claude gửi `g`; người test xoay tay chậm từ đầu này sang đầu kia | `pos` thay đổi theo | Xoay nhẹ, vị trí đọc theo; ghi min/max cơ khí. Nếu `F9` không thả lỏng thì thử `a` (`FA`) |
| S5 | Giữ | Claude gửi `h`; người test thử xoay tay nhẹ | `mode=hold` | Servo cứng lại, giữ vị trí |
| S6 | Bước nhỏ | Claude gửi `]` ×3 rồi `[` ×3; người test báo chiều quay | `pos` bám theo `target` | Chuyển động êm, về đúng chỗ, biết chiều tăng là trái hay phải |
| S7 | Dải | Claude đưa về `c`, rồi `{`/`}` từng bước; người test báo khi chạm giới hạn hoặc nghe rè | `pos` so với `target` | Ghi dải an toàn của cổ và của tay (mở/đóng) |

### Mặt LED

| # | Bài | Người test | Claude kiểm tra | Đạt khi |
|---|---|---|---|---|
| F1 | Nhận diện | Cắm mặt một mình, nhắn "xong" | `module slot=0 name=face` | Nhận diện `06` |
| F2 | Tắt / sáng hết | Báo mặt tối hết hay sáng hết sau mỗi lần `f` | Mẫu `all_off`, `all_on` | Đúng; đếm LED chết nếu có |
| F3 | Bàn cờ, viền | Báo hình nhìn thấy | `checker`, `border` | Đúng hình |
| F4 | Chiều | Báo **LED nào sáng** (góc nào) ở `corner_first_bit`, và **nửa nào sáng** ở `left_half` | | Xác định bit đầu = góc nào, cột 0 = trái hay phải |
| F5 | Mặt mẫu | Báo có ra hình mặt trong PDF không | `pdf_face` | Có hình |
| F6 | Giữ ảnh | Để yên 10 s, báo ảnh còn hay tắt | Không gửi lại | Biết có cần gửi lại định kỳ (`F`) không |
