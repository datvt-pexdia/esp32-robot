# Ghi chép nghiên cứu & thiết kế robot v2

Tổng hợp những gì đã đo, tìm ra và quyết định khi làm robot Meccano MAX + ESP32-S3.
Phần 1–2 là **số đo thật** trên robot v1 (`max-robot/`). Phần 3 trở đi là **thiết kế v2** (board ESP32-S3-CAM),
chưa lắp, cần kiểm lại khi có phần cứng.

---

## 1. Giao thức Meccano MAX (đã kiểm chứng)

| Mục | Giá trị |
|---|---|
| Bus | 2400 baud, 8N2, mỗi kênh 1 dây data (open-drain, 5 V phía module) |
| Khung lệnh | `FF C0 C1 C2 C3 LAST`, `LAST` = nibble checksum + slot đang hỏi |
| Phản hồi | Mã hoá độ rộng xung → firmware dùng RMT TX (open-drain) + RMT RX |
| Discovery | gửi `FE` → module trả `FE`; gửi `FC` → trả loại module |
| Loại module | `01` servo, `02` LED, `04` IR, `05` motor, `06` mặt LED |
| Nối dây v1 | Ch1 motor (trái slot 0, phải slot 1). Ch2 servo cổ (slot 0) → tay kẹp (slot 1). Ch3 mặt LED (đứng riêng). Ch4 IR |

### Motor
- Chiều: `0x34` / `0x24`. Tốc độ: `0x40` = dừng, `0x42`–`0x4F`.
- Vị trí bánh 0–`0x4F` (80 mã/vòng). **Có khoảng trống quanh 0 đọc ra `00`**.
  - Chuỗi thật: `18,14,12,0E,0A,08,00,00,4E,4A`.
  - Hậu quả: trước đây firmware coi `00` là lỗi encoder, đánh dấu bánh "không tin được" và tắt cân bằng.
  - Cách sửa đã làm: bỏ qua giá trị `00` khi mã trước đó không gần 0, rồi tính tiếp bằng wrapDelta. Chỉ báo lỗi khi `00` kéo dài quá 1 s.
- Tốc độ đo được (bánh kê khỏi sàn):

  | Mã | Mã/giây |
  |---|---|
  | `0x43` | ~15 |
  | `0x45` | ~26 |
  | `0x49` | ~42–43 |
  | `0x4F` | ~44, **bão hoà từ khoảng `0x49`** |

- Hình học: bánh 80 mm, khoảng cách 2 bánh 153 mm → khoảng **3.14 mm/mã**.
- Cân bằng 2 bánh (dither bias + PI, học b0/bsl/bsr lưu NVS): khi kê bánh lệch ±1–2 % (120/120, 208/208).
  - Trên sàn ở `0x4F`: 310/268, bánh phải chậm hơn khi có tải.
  - Nên kiểm tra tóc quấn trục, bánh cọ vỏ, hoặc tráo 2 motor xem lỗi có đi theo motor không.
- Ở `0x4F` bánh trôi quán tính quá 300 ms nên lệnh dừng báo `stop=unconfirmed`. **Tốc độ mặc định nên dùng `0x49`** (nhanh gần bằng mà dừng chắc).
- Bôi trơn (chỉ khi thật cần): **mỡ silicone hoặc PTFE**. Không dùng WD-40 vì làm hỏng nhựa và trôi mỡ gốc.

### Servo (cổ, tay kẹp)
- Vị trí `0x18`–`0xE8`. Màu đèn LED `F0`–`F7`. Thả lỏng (limp) `F9`; lúc khởi động là `FA`.
- **Servo cổ chỉ quay trái/phải**, không gật được.
- **Tay kẹp chỉ có mở/đóng**, không xoay cổ tay. Muốn đổi hướng gắp phải xoay cả thân robot.
- **Vì sao điều khiển gốc kẹp đồ cứng mà không kêu "kẹt kẹt":**
  - Servo có cơ cấu ly hợp cơ khí và tự phát hiện kẹt theo dòng.
  - Tiếng kêu là **ly hợp bị trượt**, vì firmware cứ đòi tới vị trí đích nằm "xuyên qua" đồ vật.
  - Cách làm đúng: đóng từng bước nhỏ và đọc lại vị trí. Khi vị trí không đổi nữa thì **ra lệnh giữ đúng vị trí hiện tại**, thay vì giữ vị trí đích.
- Dải an toàn của cổ và tay kẹp **chưa đo** (bài S7 trong `max-modules-test/README.md`).

### Mặt LED 8×16
Giao thức xung riêng: 16 byte cột + `F5` + checksum. Chi tiết ở `max-modules-test/README.md`.

### Cảm biến IR
- **Byte `DD`**: phát hiện chủ động, mỗi mắt một nibble.
  - `EE` = không thấy gì.
  - Thấy vật xa nhất **khoảng 26 cm**.
- **`D9` / `DA`**: mức analog mắt trái/phải. **Phụ thuộc ánh sáng môi trường và chất liệu vật** nên **không quy ra cm tin cậy được**.
- Số đo mẫu: tường ở 26 cm thì analog tăng khoảng +33 so với nền, ở 16 cm khoảng +60. Vì vậy ngưỡng mặc định `thr=50` (mức tăng so với nền).
- **Trong phòng tối, analog báo nhầm vật từ 50 cm** (nền 3–8, mà `DD`=`EE`).
  - Cách sửa: chỉ coi là có vật khi analog vượt ngưỡng **và** `DD` báo có vật **2 mẫu liên tiếp**.
- Bài chạy trên sàn ở `0x4F`, `thr=50` kết thúc BOXED_IN.
  - Mức tăng gần như không đổi (+100/+46) ở mọi góc quay → nghi do **nền lấy sai lúc khởi động**, không phải vật thật.
  - Hướng sửa (chưa làm): lấy lại nền khi quay hết 90° mà mức tăng không đổi; log `DD` ở mỗi bước quay.

---

## 2. Hành vi wander hiện tại (`max-robot`, lệnh `w`)

- Đi thẳng từng đoạn 8 s.
- Gặp vật (IR, khoảng 16 cm) hoặc bánh kẹt thì **quay tại chỗ từng bước 30°**.
  - Quay về phía mắt IR thấy ít hơn.
  - Sau mỗi bước, đọc lại IR. **Hết vật** (`DD`=`EE` hoặc analog dưới nửa ngưỡng) thì đi tiếp.
- **Không lùi**, vì phía sau chưa có cảm biến.
- Quay 12 bước (360°) mà chưa thoát thì dừng, báo `BOXED_IN`.

---

## 3. Sự cố cháy ESP32-S3 (v1)

- Board cháy khoảng 10 s sau khi kết thúc wander, lúc robot đang đứng yên. Lúc đó ESP được cấp bằng **sạc dự phòng 5 V 2.1 A**.
- **Chưa xác định nguyên nhân.** Nghi vấn chính:
  - dòng motor chạy qua đường USB/5V của board ESP;
  - hoặc hai đường 5 V bị nối chung.
- Pin gốc của MAX là 4 viên nhỏ (nhiều khả năng NiMH, 4.8–5.6 V), nên dòng đỉnh của hệ MAX chỉ khoảng 1–2 A.
- Bài học, áp dụng cho v2:
  1. Hai khối nguồn riêng, **chỉ nối chung GND**.
  2. **Không bao giờ nối 5 V của MAX vào chân 5V của ESP**, không cho dòng motor đi qua board ESP.
  3. Có cầu chì, và đo dòng thật bằng INA219.

---

## 4. Thiết kế v2: phần cứng

### Linh kiện
| Nhóm | Linh kiện |
|---|---|
| Não | ESP32-S3-CAM (N16R8: flash 16 MB, PSRAM 8 MB), camera OV3660 |
| Cảm biến mới | 2× VL53L0X (GY-530, laser ToF), 1× MPU-6050 (GY-521), INA219 |
| MAX có sẵn | 2 motor, IR, servo cổ, tay kẹp, mặt LED 8×16 |
| Âm thanh | Mic INMP441, ampli MAX98357A + loa 8 Ω 3 W |
| Nguồn MAX | 4 cell Li-ion 3.7 V + BMS + mạch hạ áp 5.1 V |
| Nguồn ESP | Sạc dự phòng riêng (Miniso MC-017, 5 V 2.1 A). **Không dùng cho motor** |
| Phụ | Level shifter BSS138 4 kênh, 4 điện trở 330 Ω, cầu chì 3 A, công tắc, tụ 1000 µF |

### Chân GPIO của ESP32-S3-CAM
- Đã bị chiếm:
  - Camera: 4–13, 15–18
  - PSRAM: 35–37
  - UART0 (cổng TTL): 43/44
  - Chân strapping: 0, 3, 45, 46
  - Thẻ SD: 38/39/40
  - USB OTG: 19/20
  - LED trên mạch: 2
  - LED RGB WS2812: 48
- Còn trống hoàn toàn: **1, 14, 21, 41, 42, 47**.
- Dùng được thêm:
  - **38/39/40** nếu không dùng thẻ SD;
  - **19/20** nếu nạp code qua cổng TTL.
- ESP32-S3 có đúng 4 kênh RMT TX + 4 kênh RX, vừa khít 4 kênh MAX.

| Chức năng | GPIO |
|---|---|
| MAX Ch1: 2 motor | 41 |
| MAX Ch2: servo cổ → tay kẹp | 42 |
| MAX Ch3: mặt LED | 47 |
| MAX Ch4: IR | 21 |
| I2C SDA / SCL (ToF ×2, MPU, INA219) | 1 / 14 |
| XSHUT ToF trái | 38 |
| I2S BCLK / WS (mic và loa dùng chung) | 39 / 40 |
| I2S DOUT → MAX98357A DIN | 19 |
| I2S DIN ← INMP441 SD | 20 |

**Cần thử khi board về:** mỗi kênh MAX dùng **1 chân cho cả phát và thu** (RMT TX open-drain + RX trên cùng GPIO).
Nếu không chạy được thì phải dùng 2 chân/kênh như v1 (v1 dùng 17/18 và 15/16), và chia lại chân.

### Sơ đồ nguồn
```
KHỐI MAX
Pin ─ BMS ─ Cầu chì 3A ─ Công tắc ─ INA219 (VIN+ → VIN−) ─ Hạ áp → 5.1V
                                                              ├─ 4 dây MAX (+5V)
                                                              ├─ Level shifter (HV)
                                                              ├─ MAX98357A (VIN)
                                                              └─ Tụ 1000 µF
GND pin ══════════════════════════ GND chung ═══ (1 dây) ═══ GND ESP

KHỐI ESP
Sạc dự phòng ─ USB-C ─ board ESP32-S3-CAM
                         └─ 3V3 → INA219, 2 ToF, MPU, mic, level shifter (LV)
```
- **Ampli loa lấy 5.1 V bên MAX**, vì loa có lúc kéo khoảng 0.7 A. Để sạc dự phòng chỉ nuôi ESP, camera và Wi-Fi, là những thứ dễ reset khi sụt áp.
- Kênh MAX: mỗi dây gồm +5.1V, GND, Data. Data đi: GPIO → 330 Ω → shifter LV → HV → Data.

### I2C
| Module | VCC | Địa chỉ | Ghi chú |
|---|---|---|---|
| INA219 | 3V3 | 0x40 | |
| ToF phải | 3V3 | 0x29, firmware đổi thành 0x30 | XSHUT để trống |
| ToF trái | 3V3 | 0x29 | XSHUT → GPIO 38 |
| MPU-6050 | 3V3 | 0x68 | AD0 → GND |

Lúc khởi động: kéo GPIO 38 xuống để tắt ToF trái → đổi địa chỉ ToF phải thành 0x30 → nhả GPIO 38 để bật ToF trái.

### INA219: nguyên lý và cách đấu
- Có điện trở shunt 0.1 Ω (ghi `R100` trên module). Chip đo độ chênh áp qua shunt rồi tính **I = U/R**.
- Chip cũng đo **điện áp nguồn** (tối đa 26 V) ở chân VIN−, và tính sẵn công suất. Đọc tất cả qua I2C.
- Với shunt 0.1 Ω: tối đa **3.2 A**, phân giải khoảng 0.1 mA. Ở 2 A chỉ sụt khoảng 0.2 V.
- Đặt **trước mạch hạ áp** để đọc được vôn pin, từ đó tính % pin.

```
                      ┌──────────────┐
  3V3 ESP ────────────┤ VCC     VIN+ ├──── từ công tắc (dây + pin)
  GND chung ──────────┤ GND     VIN− ├──── IN+ mạch hạ áp
  GPIO 14 ────────────┤ SCL          │
  GPIO 1  ────────────┤ SDA          │
                      └──────────────┘
Pin − đi thẳng vào IN− mạch hạ áp, không qua INA219.
```
- VIN+ và VIN− dùng dây to (AWG 20–22), vì toàn bộ dòng motor đi qua đây.
- **INA219 chỉ đo, không tự ngắt điện.** Khi quá dòng, firmware ra lệnh dừng motor. Bảo vệ cứng vẫn là cầu chì.
- Dùng để:
  - báo % pin;
  - biết bánh kẹt (dòng tăng vọt);
  - đo dòng đỉnh thật, việc này còn thiếu sau lần cháy.

### Vai trò của IR khi đã có ToF
- ToF đo cm chính xác, xa 1–2 m nhưng góc hẹp (khoảng 25°). IR không đo được cm nhưng góc rộng, có 2 mắt và cảm nhận được ánh sáng.
- Phase 2: **chuyển IR ra phía sau** làm cảm biến lùi (thấy vật trong khoảng 26 cm, đủ lùi chậm 5–10 cm).
  - Robot thoát được góc kẹt.
  - Không cần mua laser thứ ba.
- Phase 3: dùng IR cho
  - **sáng/tối**: tắt đèn thì ngủ, bật đèn thì thức;
  - **chạm/vuốt**: vuốt đuôi thì robot quay lại.

### Thẻ SD: không dùng ở Phase 1–5
- 16 MB flash, sau khi trừ firmware và OTA còn khoảng 10 MB, chứa được 5–10 phút âm thanh (hơn 100 câu ngắn), cộng với cấu hình.
- Log đã gửi về server trên PC. Khi rớt Wi-Fi thì giữ vài trăm dòng log cuối trong RAM, có mạng lại thì gửi.
- Chỉ cần thẻ SD khi muốn quay video hoặc chụp ảnh lúc không có PC, hoặc có thư viện nhạc lớn.
- Nếu dùng SD (chiếm 38/39/40), phải dồn chân:
  - XSHUT → 48 (mất LED RGB);
  - I2S BCLK/WS → 19/20 (bắt buộc nạp qua TTL);
  - DOUT → 2 (LED xanh nháy theo tiếng);
  - DIN → 3.
  - Sẽ **không còn chân dư**; muốn thêm chân thì mua PCF8574 nối vào I2C.

### Ăng-ten
- Board có thể dùng ăng-ten in trên mạch hoặc ăng-ten ngoài cắm cổng IPEX. Thường chọn bằng một **điện trở 0 Ω** gần ăng-ten.
- Khi board về: chụp cận vùng ăng-ten để xem điện trở đang ở vị trí nào trước khi hàn chuyển.

### Thứ tự lắp an toàn
1. Chỉnh mạch hạ áp ra đúng 5.1 V **trước** khi nối bất cứ thứ gì.
2. Đo thông mạch: 5.1 V của MAX và 5V của ESP **không** thông nhau; GND hai bên **có** thông nhau.
3. Chỉ cắm ESP: nạp firmware, quét I2C phải thấy 0x29, 0x30, 0x40, 0x68.
4. Bật nguồn MAX, chưa cắm motor: thử mặt LED, servo, IR.
5. Cắm motor, **kê bánh lên**, chạy thử và xem dòng trên INA219.

---

## 5. Lộ trình phát triển

Nguyên tắc:
- Lúc nào cũng giữ một firmware chạy tốt; mỗi phase xong thì đánh tag git, OTA lỗi thì quay lại bản cũ.
- Làm trước phần rẻ mà làm robot "sống"; phần khó mà ít giá trị để cuối.

**Khó nhất:**
1. Tự chạy hàng giờ trong nhà thật mà không cần người cứu.
2. Tìm đường tới chỗ quen khi không có bản đồ.
3. Tay kẹp gắp chắc chắn.
4. Phần cứng và nguồn bền lâu dài.
5. Cảm giác "có hồn".
6. ESP32 chạy đồng thời camera, âm thanh, 4 kênh MAX và Wi-Fi.

| Phase | Nội dung | Dùng được ngay | Xong khi |
|---|---|---|---|
| 1. Nền móng | Board mới, nguồn an toàn, INA219, motor + IR, OTA | Lái từ xa, đi dạo tránh vật | Đi dạo 10 phút trên sàn không reset; biết dòng thật |
| 2. Đi lại khôn | 2 ToF trước, IR ra sau, MPU-6050 | Tự chơi trong phòng, lùi thoát góc, bị nhấc thì dừng | **30 phút không cần cứu** |
| 3. Biểu cảm + thú cưng bản đầu | Servo cổ, mặt LED, chế độ thú cưng offline trên ESP | Thú cưng không cần PC | Anh thấy "có hồn" |
| 4. Mắt | Camera về dashboard, PC nhận ra người | Thấy người thì lại gần, đi theo một lúc | Nhận ra người ở 2 m, đi theo 1 phút |
| 5. Giọng nói | Mic + loa, nói qua điện thoại, robot nói lại | Chào bằng tiếng, ra lệnh bằng lời | Hiểu đúng 10 lệnh |
| 6. Thú cưng hoàn chỉnh | Nhu cầu, tâm trạng, chỗ quen ArUco, nghi thức, giờ thích, nhận ra từng người | Thú cưng đầy đủ | **Chạy 1 giờ**, tới được ít nhất 3 chỗ quen |
| 7. Tuỳ chọn | Gắp vật, chơi bóng, AI mô tả cảnh | Trò nâng cao | Gắp đúng 7/10 lần |

### Kiến trúc chế độ thú cưng
- **PC "não thú cưng"** (Python, 2–5 Hz):
  - Các biến tâm trạng: tò mò, muốn chơi, năng lượng, chán.
  - Chọn hành vi ngẫu nhiên có trọng số; tham số tính cách chỉnh được.
  - Chỗ quen ArUco lưu trong file JSON. Ví dụ: kệ sách → đi tới, xoay một vòng, nói "đọc sách".
- **ESP** nhận lệnh cơ bản từ PC: đi, quay, quay cổ, mở/đóng kẹp, đổi mặt LED, nói. ESP **tự giữ phản xạ an toàn**: dừng khi gặp vật, khi bị nhấc lên, khi quá dòng.
- Mất kết nối PC thì ESP tự chạy chế độ thú cưng offline.

---

## 6. Mẹo công cụ
- `max-wheels-phase1/scripts/idf.ps1` đọc thẳng biến môi trường từ registry User, nên VS Code đang mở vẫn build được sau khi chạy `setx`.
- **Wrapper làm mất tham số `-p COMx`.** Hãy đặt cổng bằng `$env:ESPPORT='COMxx'` trước khi `flash`, để không nạp nhầm vào board khác đang cắm.
- Cổng UDP: IR 47800, log 47801, lệnh 47802. HTTP 8080 phục vụ dashboard và `/fw/<project>/<file>.bin` cho OTA.
