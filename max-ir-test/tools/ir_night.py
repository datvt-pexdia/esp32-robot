"""Ghi cảm biến IR suốt đêm: cứ --every phút đọc các byte analog (E0, D9, DA, A0) và DD, ghi một dòng JSON.

Dùng để xem số analog có đi theo ánh sáng phòng (trời sáng dần) và cảm biến có trôi theo thời gian không.

  python tools/ir_night.py --port COM12 --hours 7 --every 5

Kết quả: logs/night_<thời gian>.jsonl. Tự mở lại cổng và dò lại module nếu mất kết nối.
"""
import argparse
import json
import os
import re
import statistics
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LOGS = os.path.join(ROOT, "logs")
READ = re.compile(r"ir t_ms=(\d+) .*?cmd=([0-9A-F]{2}) rx=([0-9A-F]{2})")
ANALOG = ["E0", "D9", "DA", "A0"]


def read_lines(ser, seconds):
    lines, buf, end = [], b"", time.monotonic() + seconds
    while time.monotonic() < end:
        data = ser.read(ser.in_waiting or 1)
        if data:
            buf += data
            *done, buf = buf.split(b"\n")
            lines += [d.decode("utf-8", "replace").strip() for d in done]
    return lines


def values(lines, cmd):
    return [int(m.group(3), 16) for m in (READ.search(l) for l in lines) if m and m.group(2) == cmd]


def cycle(ser):
    row = {"time": time.strftime("%Y-%m-%d %H:%M:%S")}
    for b in ANALOG:
        ser.write(f"c{b}".encode())
        read_lines(ser, 0.3)
        v = values(read_lines(ser, 2.0), b)
        row[b] = {"median": statistics.median(v), "min": min(v), "max": max(v), "n": len(v)} if v else None
    ser.write(b"c00")
    read_lines(ser, 0.3)
    dd = values(read_lines(ser, 3.0), "DD")
    h = {}
    for x in dd:
        h[f"{x:02X}"] = h.get(f"{x:02X}", 0) + 1
    row["DD"] = dict(sorted(h.items(), key=lambda kv: -kv[1]))
    return row


def main():
    sys.stdout.reconfigure(encoding="utf-8", errors="replace", line_buffering=True)
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", required=True)
    ap.add_argument("--hours", type=float, default=7)
    ap.add_argument("--every", type=float, default=5, help="phút giữa hai lần đo")
    args = ap.parse_args()
    import serial
    os.makedirs(LOGS, exist_ok=True)
    path = os.path.join(LOGS, time.strftime("night_%Y%m%d_%H%M%S.jsonl"))
    end = time.monotonic() + args.hours * 3600
    print(f"ghi vào {path}")
    while time.monotonic() < end:
        start = time.monotonic()
        try:
            ser = serial.Serial()
            ser.port, ser.baudrate, ser.timeout = args.port, 115200, 0.05
            ser.dtr = ser.rts = False
            ser.open()
            try:
                ser.reset_input_buffer()
                row = cycle(ser)
                if not row["DD"]:  # mất module: dò lại rồi đo lần nữa
                    ser.write(b"d")
                    read_lines(ser, 4.0)
                    row = cycle(ser)
                    row["rediscovered"] = True
            finally:
                ser.close()
        except Exception as e:  # cổng mất (USB rớt, máy ngủ...): ghi lỗi, thử lại lần sau
            row = {"time": time.strftime("%Y-%m-%d %H:%M:%S"), "error": str(e)}
        with open(path, "a", encoding="utf-8") as f:
            f.write(json.dumps(row, ensure_ascii=False) + "\n")
        brief = " ".join(f"{b}={row[b]['median']:g}" for b in ANALOG if row.get(b)) if "error" not in row else row["error"]
        print(f"{row['time']} {brief} DD={row.get('DD')}")
        time.sleep(max(0.0, args.every * 60 - (time.monotonic() - start)))
    print("xong")


if __name__ == "__main__":
    main()
