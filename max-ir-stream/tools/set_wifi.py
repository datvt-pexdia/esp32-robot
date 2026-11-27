"""Nhập Wi-Fi cho firmware max-ir-stream qua cổng serial. Mật khẩu gõ ẩn, chỉ lưu trong NVS của ESP32.

  python tools/set_wifi.py --port COM12                 # hỏi tên mạng và mật khẩu
  python tools/set_wifi.py --port COM12 --server 192.168.1.10   # thêm IP server (nếu router chặn broadcast)
  python tools/set_wifi.py --port COM12 --forget

Chỉ hỗ trợ Wi-Fi 2.4 GHz (ESP32-S3 không bắt được 5 GHz).
"""
import argparse
import getpass
import sys
import time


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", required=True)
    ap.add_argument("--server", help="IP máy chạy server (tuỳ chọn)")
    ap.add_argument("--forget", action="store_true")
    ap.add_argument("--from-file", help="đọc ssid=/password= từ file (vd. hotspot_credentials.txt), không hỏi")
    args = ap.parse_args()
    creds = None
    if args.from_file:
        kv = dict(line.strip().split("=", 1) for line in open(args.from_file, encoding="utf-8-sig")
                  if "=" in line and not line.startswith("#"))
        creds = (kv.get("ssid", ""), kv.get("password", ""))
    import serial
    ser = serial.Serial()
    ser.port, ser.baudrate, ser.timeout = args.port, 115200, 0.1
    ser.dtr = ser.rts = False
    ser.open()
    if args.forget:
        ser.write(b"forget\n")
    elif args.server is not None:
        ser.write(f"server:{args.server}\n".encode())
    else:
        if creds:
            ssid, pw = creds
        else:
            ssid = input("Tên Wi-Fi (2.4 GHz): ").strip()
            pw = getpass.getpass("Mật khẩu (gõ ẩn, Enter nếu mạng mở): ")
        if not ssid or "\x1f" in ssid + pw or len(ssid) > 32 or len(pw) > 64:
            print("tên hoặc mật khẩu không hợp lệ")
            return 1
        ser.write(f"wifi:{ssid}\x1f{pw}\n".encode())
    end, buf = time.monotonic() + 12, b""
    while time.monotonic() < end:
        buf += ser.read(256)
        for marker in (b"wifi connected", b"server set", b"wifi forgotten"):
            if marker in buf:
                line = buf[buf.index(marker):].split(b"\n")[0].decode("utf-8", "replace").strip()
                print(line)
                ser.close()
                return 0
    reasons = sorted({l.strip().decode("utf-8", "replace") for l in buf.split(b"\n") if b"wifi disconnected" in l})
    print("chưa thấy 'wifi connected' sau 12 s - kiểm tra tên/mật khẩu, mạng 2.4 GHz", *reasons, sep="\n  ")
    ser.close()
    return 1


if __name__ == "__main__":
    sys.exit(main())
