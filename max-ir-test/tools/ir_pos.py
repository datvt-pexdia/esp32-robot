"""Đo một vị trí vật / tay: bật xoay vòng DD/D9/DA (phím r) trong --seconds giây, in phân bố DD và số analog.

  python tools/ir_pos.py --port COM12 --label "P2 ngon tay mat trai"
  python tools/ir_pos.py --summary            # bảng mọi vị trí đã đo

Mục đích: xem số analog D9 / DA có đổi theo khoảng cách và theo mắt (trái/phải) không.
Không dùng E0..EF (làm module tự reset). Kết quả nối vào logs/pos_results.jsonl.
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
RESULTS = os.path.join(LOGS, "pos_results.jsonl")
READ = re.compile(r"cmd=([0-9A-F]{2}) rx=([0-9A-F]{2})")


def lines_for(ser, raw, seconds):
    lines, buf, end = [], b"", time.monotonic() + seconds
    while time.monotonic() < end:
        data = ser.read(ser.in_waiting or 1)
        if data:
            raw.write(data)
            buf += data
            *done, buf = buf.split(b"\n")
            lines += [d.decode("utf-8", "replace").strip() for d in done]
    return lines


def set_rotate(ser, raw, on):
    for _ in range(2):
        ser.write(b"r")
        for line in lines_for(ser, raw, 0.5):
            m = re.match(r"rotate=(\d)", line)
            if m and (m.group(1) == "1") == on:
                return True
    return False


def show(r):
    dd = " ".join(f"{k}:{v}%" for k, v in list(r["dd"].items())[:4])
    a = " ".join(f"{c}={int(r[c]['median']):02X}({r[c]['min']:02X}-{r[c]['max']:02X})" for c in ("D9", "DA") if r.get(c))
    print(f"[{r['label']}] DD {dd} | {a} | {r['reads']} lần đọc, lỗi {r['errors']}")


def main():
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port")
    ap.add_argument("--label", default="")
    ap.add_argument("--seconds", type=float, default=3.0)
    ap.add_argument("--summary", action="store_true")
    args = ap.parse_args()
    if args.summary:
        if os.path.exists(RESULTS):
            for line in open(RESULTS, encoding="utf-8"):
                show(json.loads(line))
        return 0
    if not args.port or not args.label:
        ap.error("cần --port và --label")
    import serial
    os.makedirs(LOGS, exist_ok=True)
    raw_path = os.path.join(LOGS, time.strftime("pos_%Y%m%d_%H%M%S_raw.log"))
    ser = serial.Serial()
    ser.port, ser.baudrate, ser.timeout = args.port, 115200, 0.05
    ser.dtr = ser.rts = False
    ser.open()
    try:
        with open(raw_path, "wb") as raw:
            ser.reset_input_buffer()
            if not set_rotate(ser, raw, True):
                print("không bật được xoay vòng (firmware max-ir-test có phím r?)")
            lines = lines_for(ser, raw, args.seconds)
            set_rotate(ser, raw, False)
    finally:
        ser.close()
    vals = {}
    for line in lines:
        m = READ.search(line)
        if m and line.startswith("ir "):
            vals.setdefault(m.group(1), []).append(int(m.group(2), 16))
    errors = sum(1 for l in lines if "status=" in l)
    dd = {}
    for v in vals.get("DD", []):
        dd[f"{v:02X}"] = dd.get(f"{v:02X}", 0) + 1
    total = sum(dd.values()) or 1
    r = {"label": args.label, "time": time.strftime("%Y-%m-%d %H:%M:%S"), "raw_log": os.path.relpath(raw_path, ROOT),
         "dd": {k: round(100 * v / total) for k, v in sorted(dd.items(), key=lambda kv: -kv[1])},
         "reads": sum(len(v) for v in vals.values()), "errors": errors}
    for c in ("D9", "DA"):
        v = vals.get(c, [])
        if v:
            r[c] = {"median": statistics.median(v), "min": min(v), "max": max(v)}
    with open(RESULTS, "a", encoding="utf-8") as f:
        f.write(json.dumps(r, ensure_ascii=False) + "\n")
    show(r)
    return 0 if r["reads"] else 1


if __name__ == "__main__":
    sys.exit(main())
