# Cảm biến IR Meccano M.A.X. (type 0x04): kết quả nghiên cứu

Bench 25–26/11/2026: ESP32-S3, GPIO17/18 qua BSS138, nguồn 5 V. Cảm biến cắm một mình (slot 0). Firmware `max-ir-test`. Log nằm trong `logs/`.

## 1. Đã chắc chắn

| Điều | Bằng chứng |
|---|---|
| Dò module như các module khác: `FE`→`FE`, `FC`→`04` | Mọi lần reset |
| `DF` trả `00`; lần `DD` đầu tiên sau `DF` trả `FF`, bỏ qua | Khoảng 20 lần |
| **`DD` = byte phát hiện**: nửa cao là mắt trái, nửa thấp là mắt phải | Ngón tay trước mắt trái → `0E`, mắt phải → `E0` |
| Mỗi mắt hầu như chỉ ra `0` (thấy) hoặc `E` (trống). Thỉnh thoảng ra giá trị giữa (`B`, `D`, `5`…), khi vật ở mép tầm | Khoảng 1.500 lần đọc ban đầu chỉ có 0/E |
| Tầm ban đầu: bàn tay tới khoảng 30 cm, không thấy ở 44 cm. Bìa trắng hoặc đen 2–14 cm luôn thấy | Bước 4 |
| `FD` = **ERASE**: module mất ID, phải dò lại | Lặp lại được; khớp `ERASE_BYTE 0xFD` của thư viện Meccanoid |
| **`D9`, `DA` = số analog**: khoảng `3C`–`40` trong tối, `5C`–`71` khi bật đèn, nhiễu ±2 | Stream 120 s × 2 mỗi lệnh |
| `E0`…`EF` cho **cùng số analog như `D9`** (n không ảnh hưởng gì) | Stream từng lệnh |
| **`E0`…`EF` làm module tự reset** (mất ID) sau 5 s tới 3,5 phút | E0 reset ở giây 11 và giây 109; EF ở giây 5; xoay vòng có E0 reset 2 lần. D9/DA/DD/A0 chạy 2–5 phút không reset |
| **`A0` = thanh ghi chốt của số analog kênh E**: luôn bằng `E0` vừa đọc (832/832 lần). Không có lệnh đo thì đứng yên mãi | Khớp lời MrDreamBot: "A0 có lúc ra khoảng cách… quên lệnh phải gửi trước… giờ luôn ra một giá trị" |
| `B0` = thanh ghi chốt kênh `DA`. Từng giữ `6F` (mức lúc còn bật đèn) cho tới khi có lệnh đo mới | Thí nghiệm chốt |
| Byte "không biết" (`F8`, `FA`, `41`…) **phát lại câu trả lời trước** của module | Thí nghiệm chốt |
| Hằng số: `F0`–`F7` → `08`, `C0`/`DB`/`DC`/`DE`/`80`… → `00` | Stream |
| Ánh sáng phòng làm số analog thay đổi rất mạnh. Tắt đèn → số ổn định | So sánh lúc có đèn và lúc tối |

## 2. Chưa giải thích được

- **Tầm phát hiện bị thu ngắn sau lần quét toàn bộ byte.** Tường 20 cm từ `00` thành `EE`; bàn tay ở 21 cm không còn thấy, ở 10 cm thì mắt phải chập chờn. Rút hẳn giắc 10 s cũng không trở lại như cũ, và ánh sáng không phải nguyên nhân (trong tối vẫn vậy). Hai giả thuyết:
  1. Lần quét đã ghi một thiết lập vào bộ nhớ không mất khi tắt nguồn.
  2. Cảm biến tự lấy mẫu nền lúc bật nguồn. Các lần bật lại đều khi robot đang nhìn tường, nên tường bị coi là nền.
- Số analog `D9`/`DA` có đổi theo khoảng cách vật không, hay chỉ phản ánh ánh sáng xung quanh? Và `D9`/`DA` có phải là mắt trái/mắt phải không?

## 3. Thí nghiệm cần người (khoảng 10 phút)

Robot nhìn tường 20 cm, đèn giữ cố định. Mỗi vị trí chạy:

```powershell
$py = "D:\.espressif\python_env\idf5.5_py3.11_env\Scripts\python.exe"
& $py ..\max-ir-test\tools\ir_pos.py --port COM12 --label "P2 ngon tay mat trai"
```

| # | Vị trí | Trả lời câu hỏi |
|---|---|---|
| P1 | Không có tay (đã đo đêm: `D9`=3E, `DA`=3D) | Mốc nền |
| P2 / P3 | Ngón tay sát mắt trái / mắt phải | `D9`/`DA` có tách theo mắt không |
| P4–P6 | Bàn tay 5 / 10 / 15 cm | Analog có đổi theo khoảng cách không |
| P7 | Bật đèn, giữ P1 | Ảnh hưởng ánh sáng xung quanh |
| B1 | Xoay robot ra chỗ trống, **rút hẳn giắc 10 s rồi cắm lại**, dò lại, rồi đặt bàn tay ở 21 cm | Giả thuyết lấy mẫu nền lúc bật nguồn |

## 3b. Kết quả sáng 26/11 (đã đo)

- **`D9` là mắt trái, `DA` là mắt phải.** Ngón tay đặt sát một mắt thì chỉ kênh của mắt đó tăng lên khoảng 8A, kênh kia giữ ở mức nền.
- Lòng bàn tay ở 5, 10 và 14 cm cho `D9`/`DA` lần lượt khoảng 82/7F, 51/48 và 42/42.
- Robot chạy trên sàn trước tường (`max-wall-test`, 28 bước, 3 vòng tiến/lùi, không bước nào lỗi). Analog giảm đều khi lùi xa: từ khoảng 81 ở khoảng 8 cm theo bộ đếm xuống khoảng 6C ở khoảng 19 cm, tức khoảng 1,8 đơn vị mỗi cm. Cùng một vị trí, các vòng lặp lại chênh nhau trong khoảng ±2–3 đơn vị, tức độ phân giải khoảng 1,5 cm.
- **`DD` đứng yên ở 93/94** trên cả quãng 0–20 cm, nên không dùng `DD` để đo khoảng cách được.
- Mức tuyệt đối thay đổi theo môi trường. Tường ở 20 cm cho 3E lúc tối, nhưng khoảng 6E khi robot đứng trên sàn vào ban ngày. Vì vậy driver nên so với mức nền đo tại chỗ.
- Log lưu ở `max-wall-test/logs/wall_results.jsonl`.

## 4. Quy tắc cho driver

- Chỉ gửi `DF` (khởi động), `DD` (phát hiện), `D9`/`DA` (analog, nếu thí nghiệm P cho thấy có ích).
- **Không gửi `E0`–`EF`** (module tự reset), không gửi `FD` (xóa ID), không quét byte mù.
- Coi mỗi mắt "thấy" khi nửa byte nhỏ hơn `E` (cần ổn định qua 2–3 lần đọc liên tiếp, vì có lúc chớp ở mép tầm).
- Nếu module mất trả lời thì dò lại (`FE`/`FC`) rồi gửi lại `DF`.

## 5. Nguồn

- Arduino forum "Meccano MAX and Arduino": bài #37 (MrDreamBot, chuyện `A0`), bài #52 (bmd1103, `DF`/`DD`, nửa byte trái/phải)
- [MrDreamBot/MeccaChannel](https://github.com/MrDreamBot/MeccaChannel): `MeccaMaxIRDevice.cpp` (`A0`, "not working yet")
- [alexfrederiksen/MeccanoidForArduino](https://github.com/alexfrederiksen/MeccanoidForArduino): `FD` ERASE, `FB` NIL, `FA` LIM, `FC` REQUEST, `FE` NEWMOD
- `01-Meccano-MAX-Control-codes.pdf` (lệnh `DD`, 0…0xD), `02-…-starting.pdf` (trace dò loại 04)
- Bản PDF giao thức chính thức Meccano 2015 không tải được (403/418/từ chối kết nối).
