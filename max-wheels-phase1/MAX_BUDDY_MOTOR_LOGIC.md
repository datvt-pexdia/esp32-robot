# Meccano M.A.X. — Đặc tả điều khiển hai Smart Motor

Dành cho Claude Code triển khai Phase 1 trên ESP32-S3 với ESP-IDF. Đọc cùng `max-wheels-phase1/main/main.cpp`, `main/protocol.h` và trace khởi động trong dự án. Các mục “cần kiểm chứng” là hành vi chưa đo trên bánh thật.

## 1. Phân vai

ESP32-S3 gửi lệnh và đọc vị trí bánh. Mỗi cụm Smart Motor zin chứa mạch điều khiển riêng. Hai motor dùng chung một kênh DATA theo chuỗi **trái slot 0 → phải slot 1**, trái/phải tính theo hướng robot tiến. BSS138 chuyển mức DATA. Trong firmware bench, GPIO17 phát open-drain và GPIO18 nghe, cùng nối vào LV1. HV1 đi vào DATA motor đầu chuỗi. Hai dây GPIO là hai đầu chức năng của cùng một bus.

Phần mềm nên có ba lớp trách nhiệm: giao dịch bus và giải mã phản hồi, quản lý mục tiêu trái/phải và kiểm tra kẹt, giao diện test hoặc caller. Chỉ một nơi sở hữu bus. Mỗi lần giao dịch chỉ có một frame TX và tối đa một phản hồi. STOP phải được chuyển đến lớp bus kể cả khi lệnh điều khiển thông thường đang chờ.

## 2. Frame TX và phản hồi RX

Host phát **2400 baud, 8N2, LSB trước**. Một frame sáu byte chiếm khoảng **27,5 ms** chưa tính RX. Hai byte lệnh đầu dành cho hai motor, hai vị trí trống dùng `FE` theo trace. Byte cuối có checksum ở nibble cao và slot được mời trả lời ở nibble thấp.

```text
FF C0 C1 C2 C3 LAST
sum = C0 + C1 + C2 + C3
sum += sum >> 8
sum += sum << 4
LAST = (sum & 0xF0) | (replySlot & 0x03)
```

Một frame có thể tác động cả hai bánh. Đổi slot hỏi chỉ đổi nibble thấp, không hoán đổi byte lệnh trái/phải.

| Mục đích | Frame ví dụ |
|---|---|
| Tìm slot trái | `FF FE FE FE FE A0` |
| Hỏi loại slot trái | `FF FC FE FE FE 80` |
| Hỏi loại slot phải trong trace gốc | `FF FC FC FE FE 61` |
| Hướng tiến theo tài liệu, hỏi trái | `FF 34 24 FE FE B0` |
| Hướng lùi theo tài liệu, hỏi phải | `FF 24 34 FE FE B1` |
| Tốc độ thử cả hai, hỏi trái | `FF 44 44 FE FE E0` |
| Chỉ chạy trái, hỏi phải | `FF 44 40 FE FE A1` |
| Chỉ chạy phải, hỏi trái | `FF 40 44 FE FE A0` |
| Dừng cả hai, hỏi trái/phải | `FF 40 40 FE FE 50` / `FF 40 40 FE FE 51` |

Các frame trên là vector checksum từ thuật toán, không phải toàn bộ trình tự cần để motor bắt đầu quay.

Sau TX, host nhả DATA. RX **không phải UART 2400**. Tài liệu ghi LOW mở đầu khoảng 2 ms, rồi tám bit LSB trước. Bit 0 có HIGH khoảng 300 µs và LOW khoảng 800 µs. Bit 1 có HIGH khoảng 800 µs và LOW khoảng 300 µs. Không có checksum phản hồi hoặc stop bit. Ngưỡng HIGH khoảng 400 µs là dấu phân loại trong tài liệu. Bộ giải mã bench dùng dải chấp nhận hẹp hơn và xét LOW giữa các bit để nhận ra xung lỗi. Có thể bỏ yêu cầu LOW cuối nếu phần cứng RX kết thúc ở idle.

Trả về riêng `status`, `value`, slot hỏi và thời điểm đo. **`ok, 00` là vị trí hợp lệ**. Mất xung, xung sai, thiếu bit và lỗi driver cần có mã lỗi riêng. Với raw capture, lưu số xung, độ rộng HIGH/LOW và khoảng từ cuối TX tới phản hồi để sửa timing. Nếu tất cả lượt đều thiếu phản hồi, kiểm tra DATA, mức điện áp, chân RX và thời điểm arm trước khi thay ngưỡng decode. Firmware bench mở RX sau TX, cần đo xem có bỏ mất đầu xung hay không.

## 3. Discovery và điều kiện cho phép chạy

1. Sau boot, thiết bị ở trạng thái chưa sẵn sàng. Poll từng slot và lưu trạng thái riêng. Prefix là `FF`, byte slot dò là `FE`.
2. Khi slot trả `FE` hợp lệ, thay byte của slot đó thành `FC` để hỏi module type. Smart Motor phải trả `05`.
3. Sau khi có type, đưa slot vào trạng thái vận hành. Trace có các lượt chuyển sang byte `00`, rồi cả hai slot nhận `00`. Khi kết thúc discovery, gửi STOP và xác nhận đủ hai slot trước khi nhận lệnh chạy.
4. Nếu thiếu module, sai type hoặc timeout, không chạy. Log slot, pha và dữ liệu nhận. Giới hạn số lượt retry. Khi thử lại, theo dõi liệu cần poll vòng các slot như MeccaBrain; ZIP hiện dò lần lượt hai slot, chưa có log xác nhận cách này chạy ổn trên bánh thật.
5. Nếu đã báo lỗi giữa lúc chạy, ưu tiên STOP và giữ lỗi cho tới khi xác nhận bus và lệnh mới. Không tự hồi phục bằng cách chạy lại mục tiêu cũ.

## 4. Từ mục tiêu trái/phải đến lệnh trên bus

- Hai mục tiêu độc lập theo quy ước `-100…100`. Dấu chọn hướng, trị tuyệt đối chọn nấc tốc độ, 0 chọn dừng. Giữ lệnh số 0 của từng bánh ngay cả khi bánh bên kia đang chạy. Mức 0 không chọn tốc độ nhỏ nhất.
- Mã dừng là `0x40`, mã tốc độ có ích trong tài liệu là `0x42…0x4F`. Cấu hình ban đầu thử `0x44`. Đo tốc độ khởi động thật của từng bánh trước khi chốt mapping và mức nhỏ nhất khi chịu tải. Tài liệu cộng đồng ghi khoảng 6 rpm ở đầu dải, 21 rpm ở cuối dải.
- Nhóm hướng `0x2n` là CW, `0x3n` là CCW khi nhìn từ ngoài bánh. Bánh trái/phải lắp đối xứng. Tài liệu ghi tiến trái `34`, phải `24`; DriveTest cũ gọi cặp ngược là FORWARD. Dùng bài test từng bánh để chốt mapping và xác nhận thứ tự chuỗi. Tách cấu hình hướng vật lý khỏi phép chuyển phần trăm.
- Hướng và tốc độ là **hai loại byte riêng cho cùng slot**, nên một bánh cần nhiều frame để đổi cả hai. ZIP hiện gửi frame hướng trước rồi lặp frame tốc độ. Khi kiểm thử, log frame thực tế theo thứ tự. Nếu đổi hướng mà bị giật, đo baseline trước. Có thể thử chuỗi giảm tốc → STOP → xác nhận bánh chậm/dừng → đặt hướng mới → chạy chậm, rồi so log. Việc motor công nhận byte hướng/tốc độ và nhu cầu gửi lặp vẫn cần kiểm chứng trên bánh thật.
- Lệnh đổi khi xe đang chạy được áp dụng tại ranh giới giao dịch kế tiếp. Giữ deadline nhận lệnh điều khiển liên tục độc lập với deadline của lệnh chạy có thời hạn. Bánh được yêu cầu chạy 1.500 ms theo lệnh hữu hạn không nên bị cắt chỉ vì áp watchdog 400 ms của chế độ giữ joystick. Khi nhả joystick, STOP hủy mục tiêu và mọi frame hướng/tốc độ cũ đang chờ.
- Nếu cần ramp, áp ramp cho **setpoint thường**, STOP đi theo đường ưu tiên. Tốc độ đổi nấc cần dựa trên log tải thật. Điều chỉnh theo thời gian đã trôi, vì nhịp bus có thể thay đổi khi thiếu phản hồi.

## 5. Lập lịch bus và xác nhận vị trí

Khi chạy, phát lệnh cho cả hai slot trong từng frame và hỏi phản hồi trái/phải luân phiên. Dùng deadline cho RX để lỗi một bánh không khóa vòng. Mỗi frame tối thiểu 27,5 ms, cộng khoảng 2 ms mở đầu và xấp xỉ 8–9 ms bit phản hồi, cùng khoảng chờ driver. **30 Hz của scheduler cũ không tương đương 30 mẫu/giây cho mỗi bánh.** Đo request/s thực tế, tần số mẫu mỗi slot, jitter và thời gian từ yêu cầu STOP đến TX STOP. Log chậm hoặc ghi file ở phía máy tính để việc in Serial không làm chậm dừng.

Giá trị vị trí trong dải `00…4F`, danh nghĩa 80 mã mỗi vòng. Trace bánh quay cho thấy `18 14 12 0E 0A 08 00 00 4E 4A`. Hai mẫu `00` liên tiếp ở điểm qua vòng có thể xảy ra khi đang quay. Mẫu đầu tiên chỉ đặt mốc. Khi cần ước lượng chiều/tốc độ, xử lý wrap theo chu kỳ danh nghĩa rồi kiểm tra tính hợp lý qua nhiều mẫu. Đừng lấy chênh lệch một mẫu làm tốc độ thật vì mã vị trí không đều quanh 0. Bản đầu chỉ cần bằng chứng vị trí đổi đáng tin qua thời gian.

## 6. Phát hiện kẹt và dừng

Lưu riêng cho mỗi bánh: mục tiêu, nấc đang gửi, mốc bắt đầu chạy, lần phản hồi hợp lệ cuối, vị trí cuối, lần cuối có chuyển động, số mẫu hợp lệ đứng yên và số lỗi liên tiếp. Reset cửa sổ quan sát khi bắt đầu lệnh mới, đổi hướng hoặc dừng. Giữ thời gian chờ khởi động và đo riêng ở từng nấc tốc độ.

| Dữ kiện | Kết luận và xử lý |
|---|---|
| Bánh được yêu cầu dừng và vị trí ổn định | Dừng theo lệnh. Không tính vào bộ đếm kẹt. |
| Bánh được yêu cầu chạy, phản hồi hợp lệ, vị trí đổi theo nhiều mẫu | Đã có bằng chứng bánh quay. |
| Bánh được yêu cầu chạy, hết thời gian khởi động, phản hồi mới và hợp lệ nhưng không đổi qua cửa sổ quan sát | Báo `suspected_stall` với bánh liên quan. Hủy mục tiêu và dừng cả hai. |
| Thiếu xung, khung lỗi, byte ngoài dải vị trí hay phản hồi quá cũ | Báo `feedback_lost` khi vượt điều kiện lỗi. Dừng cả hai. Không điền vị trí giả. |
| Bánh quay nhưng robot không di chuyển như lệnh | Có thể trượt hoặc thân bị vướng. Phản hồi bánh không đủ phân loại. Khi tích hợp IMU, dùng gyro để kiểm tra cú rẽ. |

Bench hiện chọn ngưỡng thử **650 ms** và hai lượt RX lỗi liên tiếp trên bánh đang được lệnh. Đo trên bàn trước khi chọn ngưỡng sử dụng. Một mẫu hợp lệ xen giữa lỗi chưa đủ để chứng minh dữ liệu liên tục. Đo độ trễ STOP riêng với thời gian phát hiện. STOP cần được gửi ở cơ hội bus kế tiếp, dọn lệnh cũ và sau đó hỏi vị trí cả hai bánh trong một cửa sổ xác nhận. Phân biệt `stop_sent`, `stop_confirmed` và `stop_unconfirmed`. Với mất đường DATA, phần mềm có thể không truyền được STOP và khả năng tự ngắt của motor zin chưa được xác nhận. Khi bench để nguồn motor trong tầm tay.

## 7. Bench Phase 1 và tiêu chí đạt

Bản ZIP hiện có `d` discovery, `l` trái, `r` phải, `b` cả hai và `s` dừng qua USB-UART 115200. Tốc độ thử `44`, thời gian mỗi lượt tối đa 1,5 giây. Bản hiện tại chỉ test chiều tiến, dùng bất kỳ lệnh console hợp lệ nào nhận giữa lượt để kết thúc lượt, và chưa xác nhận vị trí sau STOP. Hai đường lỗi in `fault`, đường kết thúc thường in `stop reason`. Khi viết runner COM cần đọc cả hai.

1. **Boot/Discovery:** hai slot trả `05`. Xác nhận mỗi thiết bị cắm đúng thứ tự.
2. **Chạy riêng từng bánh:** kê bánh, chạy `l` và `r`. Chứng minh bánh được lệnh đổi vị trí, bánh kia giữ dừng. Xác nhận chiều bằng mắt. Ghi raw frame nếu slot hoặc hướng sai.
3. **Chạy đồng thời và STOP:** chạy `b`, gửi `s` ở giữa lượt. Đo từ khi nhận STOP đến frame STOP, sau đó đo đến khi vị trí cả hai ổn định. Thử timeout tự nhiên riêng.
4. **Đảo chiều:** sau khi có lệnh test lùi, kiểm tra từng bánh và cả hai bánh. So log chuyển hướng với chuyển tốc độ để tìm nguyên nhân giật.
5. **Kẹt và mất phản hồi:** tái hiện riêng. Dùng tải kiểm soát có thể nhả trong bài kẹt. Thử mất DATA ở trạng thái dừng để kiểm tra mất discovery, và mô phỏng phản hồi lỗi để kiểm tra đường dừng của firmware. Phân biệt `ok 00` với `no_reply`. Tránh dùng thao tác rút DATA khi bánh đang chạy để chứng minh dừng.
6. **Nấc thấp và lặp lại:** thử nấc thấp nhất chạy ổn theo từng bánh, kiểm tra qua mốc 0 và xác định ngưỡng báo kẹt không báo giả. Ghi kết quả theo cấu hình GPIO, nguồn, phiên bản firmware và tốc độ.

Log đề xuất gồm timestamp monotonic, slot, sáu byte TX, kết quả RX, giá trị hợp lệ, vị trí, tuổi mẫu, thời gian đứng yên, lý do chuyển trạng thái và dấu mốc STOP. Runner pyserial mở COM với timeout, đợi discovery mới, thử tuần tự, lưu log và gửi `s` khi kết thúc. Kiểm tra checksum và bộ giải mã mô phỏng đã qua. Build ESP-IDF, handshake, thứ tự lệnh, chân GPIO, timing RMT và hành vi dừng thực vẫn cần log từ board.

## Nguồn đối chiếu

- `Meccano MAX Control codes.pdf` và `Meccano MAX command codes - starting.pdf` trong tài liệu dự án.
- [MAX_BUDDY_PHASE1_WHEELS.zip](https://chatgpt.com/library?file_id=libfile_02586f817f9081919980916ac03668cd&account_id=personal)
- [MeccaChannel.cpp](https://github.com/MrDreamBot/MeccaChannel/blob/master/MeccaChannel.cpp) · [DriveTest.ino](https://github.com/datvt-pexdia/robot-max-controller/blob/main/firmware/example/DriveTest.ino) · [WheelsDevice.cpp](https://github.com/datvt-pexdia/robot-max-controller/blob/main/firmware/main/Devices/WheelsDevice.cpp)
