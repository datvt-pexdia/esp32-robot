# Cài công cụ build trên máy Windows mới

Hướng dẫn dựng lại môi trường trên một máy Windows 10/11 khác: cài ESP-IDF 5.5.2, build và nạp
firmware cho ESP32-S3, chạy server và dashboard.
**Mọi thứ cài vào ổ D:**, không cài vào ổ C. Nếu máy không có ổ D, thay `D:` bằng ổ khác ở mọi bước.

## Tóm tắt các bước trên máy mới

1. Đặt biến môi trường trỏ sang ổ D (bước 0).
2. Cài ESP-IDF 5.5.2 vào ổ D (bước 1), rồi kiểm tra (bước 2).
3. Clone repo và build `max-robot` (bước 3).
4. Nạp firmware qua USB và lưu Wi-Fi cho robot (bước 4). Nếu robot đã có firmware này và dùng lại
   hotspot cũ thì bỏ qua bước 4, xem phần "Dùng lại robot đã cài sẵn".
5. Mở tường lửa, bật hotspot, chạy server, mở dashboard (bước 5).

Sau khi cài, thư mục sẽ như sau:

| Thư mục | Nội dung |
|---|---|
| `D:\esp\v5.5.2\esp-idf` | Mã nguồn ESP-IDF 5.5.2 (`IDF_PATH`) |
| `D:\.espressif` | Compiler, CMake, Ninja, Python và Git đi kèm, venv Python của IDF (`IDF_TOOLS_PATH`) |
| `D:\.espressif\pip-cache`, `D:\.espressif\ccache` | Cache của pip và ccache. Nếu không đặt, chúng mặc định nằm trên ổ C |
| `D:\work\esp32-robot` | Repo này (gợi ý) |

Cần khoảng **12 GB trống** trên ổ D. Bản cài đầy đủ chiếm khoảng 3 GB cho ESP-IDF và 8,5 GB cho tools.
Sau khi cài xong có thể xoá `D:\.espressif\dist` (các file đã tải về, khoảng 1,6 GB).

> Đường dẫn chỉ nên chứa chữ không dấu, số, `-`, `_`, `.`. Không dùng dấu cách hay tiếng Việt có dấu, vì ESP-IDF sẽ build lỗi.

---

## Bước 0. Đặt biến môi trường trỏ sang ổ D (làm trước khi cài)

Mở PowerShell **thường** (không cần Administrator) rồi chạy:

```powershell
setx IDF_TOOLS_PATH D:\.espressif
setx PIP_CACHE_DIR  D:\.espressif\pip-cache
setx CCACHE_DIR     D:\.espressif\ccache
```

**Đóng PowerShell và mở cửa sổ mới** thì các biến mới có hiệu lực. Kiểm tra lại:

```powershell
$env:IDF_TOOLS_PATH   # phải in ra D:\.espressif
```

## Bước 1. Cài ESP-IDF

Chọn **một** trong hai cách. Cách A dễ hơn.

### Cách A: bộ cài Windows của Espressif

1. Tải **ESP-IDF Windows Installer, bản Offline 5.5.2** từ <https://dl.espressif.com/dl/esp-idf/>.
   Bản Offline đã chứa sẵn mọi thứ nên không cần mạng khi cài.
2. Chạy bộ cài. Ở các trang chọn thư mục, **đổi hết sang ổ D**:
   - ESP-IDF directory: `D:\esp\v5.5.2\esp-idf`
   - Tools directory (`IDF_TOOLS_PATH`): `D:\.espressif`
3. Ở trang chọn chip, chỉ cần tick **ESP32-S3** để đỡ tốn dung lượng.
4. Ở trang chọn driver, tick driver USB nếu board của anh/chị dùng chip USB-UART (CH340, CP210x, FTDI).
5. Bộ cài tự cài Python 3.11 và Git riêng vào `D:\.espressif\tools\idf-python` và `idf-git`.
   Việc này không đụng vào Python hay Git đang có trên máy.

### Cách B: cài thủ công bằng git

1. Cài **Python 3.11** từ <https://www.python.org/downloads/windows/>. Chọn *Customize installation*
   và đặt thư mục cài là `D:\Python311`. **Bỏ tick** "Add python.exe to PATH" để không ảnh hưởng
   Python khác trên máy.
   ESP-IDF 5.5 chưa chạy với Python 3.14. Nếu máy đã có Python 3.14 thì vẫn giữ, chỉ cần làm đúng bước 3 bên dưới.
2. Cài **Git for Windows** từ <https://git-scm.com/download/win>, đổi thư mục cài thành `D:\Git`.
3. Mở PowerShell mới rồi chạy:

```powershell
$env:PATH = "D:\Python311;D:\Python311\Scripts;$env:PATH"   # ưu tiên Python 3.11 trong cửa sổ này
python --version                                              # phải là 3.11.x

New-Item -ItemType Directory -Force D:\esp\v5.5.2 | Out-Null
git clone -b v5.5.2 --recursive --depth 1 --shallow-submodules https://github.com/espressif/esp-idf.git D:\esp\v5.5.2\esp-idf

Set-Location D:\esp\v5.5.2\esp-idf
Set-ExecutionPolicy -Scope Process Bypass -Force
.\install.ps1 esp32s3
```

4. Để script build của repo dùng đúng Python 3.11:

```powershell
setx MAX_IDF_PYTHON D:\Python311
```

## Bước 2. Kiểm tra bản cài

```powershell
$env:IDF_TOOLS_PATH = "D:\.espressif"
Set-ExecutionPolicy -Scope Process Bypass -Force
. D:\esp\v5.5.2\esp-idf\export.ps1
idf.py --version          # ESP-IDF v5.5.2
```

Nếu `export.ps1` báo không tìm thấy `idf5.5_py3.14_env` (hoặc một phiên bản Python khác 3.11), tức là
PowerShell đang lấy nhầm Python của hệ thống. Thêm Python 3.11 lên đầu PATH rồi chạy lại:

```powershell
$env:PATH = "D:\.espressif\tools\idf-python\3.11.2;$env:PATH"   # cách A
$env:PATH = "D:\Python311;$env:PATH"                            # cách B
```

Script `max-wheels-phase1\scripts\idf.ps1` đã làm sẵn việc này. Hằng ngày không cần chạy `export.ps1` bằng tay.

## Bước 3. Lấy code và build

```powershell
git clone https://github.com/datvt-pexdia/esp32-robot.git D:\work\esp32-robot
Set-Location D:\work\esp32-robot\max-wheels-phase1

# build firmware chính (target esp32s3 đã đặt sẵn trong sdkconfig.defaults)
powershell -ExecutionPolicy Bypass -File scripts\idf.ps1 -C ..\max-robot build
```

Luôn truyền `-C ..\<project>` để chọn project. Nếu không có `-C`, script build `max-wheels-phase1`.
Lần build đầu mất vài phút, các lần sau nhanh hơn nhờ ccache.

Nếu cài ESP-IDF ở chỗ khác `D:\esp\v5.5.2\esp-idf` và `D:\.espressif`, báo cho script:

```powershell
setx MAX_IDF_PATH  E:\esp\v5.5.2\esp-idf
setx MAX_IDF_TOOLS E:\.espressif
```

## Bước 4. Nạp firmware lần đầu qua USB

1. Cắm ESP32-S3 vào máy, mở **Device Manager → Ports (COM & LPT)** để xem số cổng COM.
   Board dùng USB gốc của ESP32-S3 hiện là "USB Serial Device (COMx)" và không cần driver.
   Board dùng chip CH340/CP210x cần cài driver của chip đó.
2. Nạp firmware:

```powershell
powershell -ExecutionPolicy Bypass -File scripts\idf.ps1 -C ..\max-robot -p COM5 flash   # thay COM5 bằng cổng của board
```

Nếu không vào được chế độ nạp, giữ nút **BOOT**, bấm **RST**, thả **BOOT**, rồi nạp lại.

3. Lưu Wi-Fi vào robot. Chỉ làm một lần, Wi-Fi vẫn còn sau các lần nạp firmware.
   Tạo file `max-ir-stream\hotspot_credentials.txt` gồm hai dòng `ssid=...` và `password=...`.
   File này đã được git bỏ qua, không bao giờ commit nó. Sau đó chạy:

```powershell
$py = "D:\.espressif\python_env\idf5.5_py3.11_env\Scripts\python.exe"
& $py ..\max-ir-stream\tools\set_wifi.py --port COM5 --from-file ..\max-ir-stream\hotspot_credentials.txt
```

Từ lần sau có thể cập nhật firmware qua Wi-Fi (OTA) bằng nút trên dashboard, không cần cắm USB.

### Dùng lại robot đã cài sẵn

Robot lưu Wi-Fi trong bộ nhớ riêng (NVS). Nếu máy mới phát hotspot **cùng tên và cùng mật khẩu**
với máy cũ, robot sẽ tự kết nối mà không cần cắm USB hay nạp lại firmware. Cách làm: chép file
`hotspot_credentials.txt` từ máy cũ sang `max-ir-stream\` của máy mới (chép tay, vì file này không có
trên GitHub), rồi bật hotspot ở bước 5.

## Bước 5. Chạy server và dashboard trên PC

**Mở tường lửa (làm một lần).** Mở PowerShell bằng **Run as Administrator**:

```powershell
New-NetFirewallRule -DisplayName "MAX robot UDP (IR, log)" -Direction Inbound -Protocol UDP -LocalPort 47800-47801 -RemoteAddress LocalSubnet,192.168.137.0/24 -Action Allow
New-NetFirewallRule -DisplayName "MAX robot web 8080" -Direction Inbound -Protocol TCP -LocalPort 8080 -RemoteAddress LocalSubnet,192.168.137.0/24 -Action Allow
```

**Bật hotspot và chạy server** (PowerShell thường). Server chỉ dùng thư viện chuẩn của Python,
nên dùng Python của venv IDF cũng được:

```powershell
Set-Location D:\work\esp32-robot\max-wheels-phase1
$py = "D:\.espressif\python_env\idf5.5_py3.11_env\Scripts\python.exe"

# phát Wi-Fi từ PC cho robot bắt (Windows Mobile Hotspot, 2.4 GHz, đọc hotspot_credentials.txt)
powershell -ExecutionPolicy Bypass -File ..\max-ir-stream\tools\hotspot.ps1

& $py -u ..\max-ir-stream\server\ir_server.py
```

Máy cần có card Wi-Fi hỗ trợ Mobile Hotspot, hoặc một USB Wi-Fi. Windows tự tắt hotspot khi không có
thiết bị nào kết nối một lúc. Nếu robot mất kết nối, chạy lại `hotspot.ps1`.
Nếu robot và PC đã cùng một mạng Wi-Fi nhà (2.4 GHz) thì không cần hotspot. Khi đó lưu Wi-Fi nhà vào
robot bằng `set_wifi.py`, chạy không có `--from-file` thì script sẽ hỏi tên và mật khẩu.

Mở <http://localhost:8080/> trên PC. Trên điện thoại cùng mạng, mở `http://<IP của PC>:8080/`;
khi dùng hotspot của PC thì địa chỉ là `http://192.168.137.1:8080/`.
Nếu điện thoại không vào được, kiểm tra lại hai luật tường lửa ở trên.

## Đọc log qua USB (không cần terminal tương tác)

```powershell
& $py scripts\bench.py --list
& $py scripts\bench.py --reset --until "ready=\d" --seconds 15
```

Log được lưu trong `logs\`. Nếu firmware bị crash, backtrace được giải mã tự động từ file `.elf` trong `build\`.

## Lỗi hay gặp

| Triệu chứng | Cách xử lý |
|---|---|
| `export.ps1` tìm `idf5.5_py3.14_env` | Python 3.14 của hệ thống đang đứng trước trong PATH. Làm như bước 2, hoặc dùng `scripts\idf.ps1` |
| `internal compiler error` trong `esp_lcd_panel_rgb.c` | `max-robot/CMakeLists.txt` đã có `set(COMPONENTS main)`. Project mới cũng thêm dòng này |
| `'idf.py' is not recognized` | Chưa chạy `export.ps1` trong cửa sổ đó. Dùng `scripts\idf.ps1` |
| Lỗi đường dẫn khi build | Repo hoặc ESP-IDF nằm ở đường dẫn có dấu cách hoặc dấu tiếng Việt. Chuyển sang đường dẫn khác, ví dụ `D:\work\esp32-robot` |
| Ổ C vẫn bị chiếm dung lượng | Kiểm tra `IDF_TOOLS_PATH`, `PIP_CACHE_DIR`, `CCACHE_DIR` (bước 0). Xoá `C:\Users\<tên>\.espressif` nếu thư mục này đã lỡ tạo trước đó |

## An toàn motor

Các lệnh `f`, `b`, `w`, `q`, `e` (và các nút chạy trên dashboard) làm bánh quay.
Chỉ chạy khi robot đã kê bánh khỏi sàn, hoặc sàn xung quanh trống, có người đứng cạnh và ngắt được nguồn motor.
Nên dùng hai nguồn riêng: ESP32 lấy nguồn từ sạc dự phòng qua USB, motor dùng pin, và **nối chung GND** giữa hai nguồn.
Nếu dùng chung một nguồn, ESP32 dễ bị sụt áp (`reset=9`) khi motor khởi động hoặc quay.
