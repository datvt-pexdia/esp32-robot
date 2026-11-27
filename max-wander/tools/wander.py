"""Chạy firmware max-wander: robot đi dạo, tránh vật cản, tự dừng sau --seconds.

  python tools/wander.py --port COM12 --measure                         # chỉ đo IR, không chạy bánh
  python tools/wander.py --port COM12 --seconds 30 --allow-motion       # đi dạo 30 s
  python tools/wander.py --port COM12 --seconds 30 --allow-motion -v    # in cả từng lần đọc IR

Ctrl+C hoặc hết --seconds: gửi 's' (firmware dừng ngay trong bước đang chạy). Log: logs/wander_*_raw.log.
"""
import argparse
import os
import re
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LOGS = os.path.join(ROOT, "logs")
SHOW = ("move end", "avoid", "turn ", "stall", "position_glitch", "wander", "ir baseline", "ir measure",
        "not ready", "calibrate")


def main():
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", required=True)
    ap.add_argument("--seconds", type=float, default=30)
    ap.add_argument("--measure", action="store_true")
    ap.add_argument("--allow-motion", action="store_true")
    ap.add_argument("-v", "--verbose", action="store_true")
    args = ap.parse_args()
    if not args.measure and not args.allow_motion:
        ap.error("đi dạo làm bánh quay: cần --allow-motion (robot trên sàn, sẵn ngắt nguồn)")
    import serial
    os.makedirs(LOGS, exist_ok=True)
    raw_path = os.path.join(LOGS, time.strftime("wander_%Y%m%d_%H%M%S_raw.log"))
    ser = serial.Serial()
    ser.port, ser.baudrate, ser.timeout = args.port, 115200, 0.05
    ser.dtr = ser.rts = False
    ser.open()
    buf, stats = b"", {"ir_obstacle": 0, "stall": 0, "glitch": 0}
    t0 = time.monotonic()

    def pump(until=None, seconds=1.0):
        nonlocal buf
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            data = ser.read(ser.in_waiting or 1)
            if not data:
                continue
            raw.write(data)
            buf += data
            *done, buf = buf.split(b"\n")
            for d in done:
                line = d.decode("utf-8", "replace").strip()
                if "reason=ir_obstacle" in line and line.startswith("move end"):
                    stats["ir_obstacle"] += 1
                if line.startswith("stall"):
                    stats["stall"] += 1
                if line.startswith("position_glitch"):
                    stats["glitch"] += 1
                if line.startswith(SHOW) or (args.verbose and line.startswith("ir t_ms")):
                    print(f"[{time.monotonic() - t0:6.1f}] {line}")
                if until and re.search(until, line):
                    return True
        return False

    with open(raw_path, "wb") as raw:
        try:
            pump(seconds=0.3)
            if args.measure:
                ser.write(b"m")
                pump(r"^ir measure|calibrate fail", 4)
            else:
                ser.write(b"w")
                if pump(r"^wander end", args.seconds):
                    pass
                else:
                    ser.write(b"s")
                    pump(r"^wander end", 8)
        except KeyboardInterrupt:
            ser.write(b"s")
            pump(r"^wander end", 8)
        finally:
            ser.write(b"s")
            pump(seconds=0.5)
            ser.close()
    if not args.measure:
        print(f"tóm tắt: IR thấy vật {stats['ir_obstacle']} lần, kẹt bánh {stats['stall']} lần, "
              f"vị trí lỗi {stats['glitch']} lần")
    print(f"log: {raw_path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
