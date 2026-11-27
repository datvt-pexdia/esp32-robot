"""Gửi phím cho firmware max-modules-test, đọc log vài giây và in các dòng liên quan.

  python tools/module_cmd.py --port COM12 --reset --seconds 6              # khởi động + dò module
  python tools/module_cmd.py --port COM12 --keys "k" --seconds 2            # đổi màu LED servo
  python tools/module_cmd.py --port COM12 --keys "]]]" --gap 0.6 --seconds 3
  python tools/module_cmd.py --port COM12 --keys "f" --seconds 1            # mẫu mặt kế tiếp

Mỗi lần chạy lưu log gốc vào logs/cmd_<thời gian>_raw.log. Không reset board trừ khi có --reset.
"""
import argparse
import os
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SHOW = ("discovery", "module ", "ready", "servo", "face", "E (", "Backtrace", "MAX modules")


def main():
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", required=True)
    ap.add_argument("--keys", default="", help="các phím gửi lần lượt, ví dụ 'k' hoặc ']]]'")
    ap.add_argument("--gap", type=float, default=0.4, help="giây giữa hai phím")
    ap.add_argument("--seconds", type=float, default=3.0, help="tổng thời gian đọc")
    ap.add_argument("--reset", action="store_true")
    ap.add_argument("--all", action="store_true", help="in mọi dòng, kể cả discovery round")
    args = ap.parse_args()

    import serial
    os.makedirs(os.path.join(ROOT, "logs"), exist_ok=True)
    raw_path = os.path.join(ROOT, "logs", time.strftime("cmd_%Y%m%d_%H%M%S_raw.log"))
    ser = serial.Serial()
    ser.port, ser.baudrate, ser.timeout = args.port, 115200, 0.05
    ser.dtr = ser.rts = False
    try:
        ser.open()
    except serial.SerialException as e:
        print(f"không mở được {args.port}: {e}")
        sys.exit(2)
    start = time.monotonic()
    pending = [(i * args.gap + (2.5 if args.reset else 0.2), k) for i, k in enumerate(args.keys)]
    buf = b""
    try:
        if args.reset:
            ser.rts = True
            time.sleep(0.1)
            ser.rts = False
        else:
            ser.reset_input_buffer()
        with open(raw_path, "wb") as raw:
            while time.monotonic() - start < args.seconds + (pending[-1][0] if pending else 0):
                now = time.monotonic() - start
                while pending and pending[0][0] <= now:
                    _, k = pending.pop(0)
                    ser.write(k.encode())
                    print(f"[{now:6.2f}] >>> {k}")
                    raw.write(f"\n>>> {k}\n".encode())
                waiting = ser.in_waiting
                data = ser.read(waiting if waiting else 1)
                if not data:
                    continue
                raw.write(data)
                buf += data
                *done, buf = buf.split(b"\n")
                for d in done:
                    line = d.decode("utf-8", "replace").strip()
                    if not line:
                        continue
                    if args.all or line.startswith(SHOW):
                        if not args.all and line.startswith("discovery round"):
                            continue
                        print(f"[{time.monotonic() - start:6.2f}] {line}")
    finally:
        ser.close()
    print(f"log: {raw_path}")


if __name__ == "__main__":
    main()
