"""Quét mọi byte lệnh lên cảm biến IR (phím S của firmware) và so sánh hai lần quét.

  python tools/ir_scan.py --port COM12 --label tuong20      # robot cố định, tường cách 20 cm
  python tools/ir_scan.py --port COM12 --label trong        # không có gì phía trước
  python tools/ir_scan.py --diff tuong20 trong              # byte nào trả lời khác nhau

Kết quả lưu logs/scan_<label>.json và log gốc logs/scan_<label>_<thời gian>_raw.log.
"""
import argparse
import json
import os
import re
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LOGS = os.path.join(ROOT, "logs")
LINE = re.compile(r"scan cmd=([0-9A-F]{2}) err=(\d+) values=(\S+) check=(\S+)")


def parse_values(text):
    return {} if text == "-" else {k: int(v) for k, v in (p.split(":") for p in text.split(","))}


def run(args):
    import serial
    os.makedirs(LOGS, exist_ok=True)
    raw_path = os.path.join(LOGS, time.strftime(f"scan_{args.label}_%Y%m%d_%H%M%S_raw.log"))
    ser = serial.Serial()
    ser.port, ser.baudrate, ser.timeout = args.port, 115200, 0.1
    ser.dtr = ser.rts = False
    try:
        ser.open()
    except serial.SerialException as e:
        print(f"không mở được {args.port}: {e}")
        return 2
    result, buf, status = {}, b"", "timeout"
    try:
        ser.reset_input_buffer()
        ser.write(b"S")
        end = time.monotonic() + args.timeout
        with open(raw_path, "wb") as raw:
            while time.monotonic() < end:
                data = ser.read(ser.in_waiting or 1)
                if not data:
                    continue
                raw.write(data)
                buf += data
                *done, buf = buf.split(b"\n")
                for d in done:
                    line = d.decode("utf-8", "replace").strip()
                    m = LINE.match(line)
                    if m:
                        cmd, err, values, check = m.groups()
                        result[cmd] = {"err": int(err), "values": parse_values(values), "check": check}
                        if len(result) % 32 == 0 or check == "lost":
                            print(f"  ... {cmd}  {line}")
                    elif line.startswith(("scan done", "scan abort")):
                        status = line
                        end = 0
                    elif line.startswith("module slot="):
                        print(f"  {line}")
    finally:
        ser.close()
    out = os.path.join(LOGS, f"scan_{args.label}.json")
    with open(out, "w", encoding="utf-8") as f:
        json.dump({"label": args.label, "status": status, "raw_log": os.path.relpath(raw_path, ROOT),
                   "result": result}, f, ensure_ascii=False, indent=1)
    print(f"{status} | {len(result)} byte đã thử")
    groups = {}
    for cmd, r in result.items():
        key = ",".join(sorted(r["values"])) or f"no_reply(err={r['err']})"
        groups.setdefault(key, []).append(cmd)
    print("Nhóm theo giá trị trả về:")
    for key, cmds in sorted(groups.items(), key=lambda kv: -len(kv[1])):
        print(f"  {key:24} {len(cmds):3} byte: {' '.join(cmds[:24])}{' …' if len(cmds) > 24 else ''}")
    lost = [c for c, r in result.items() if r["check"] == "lost"]
    odd = [f"{c}->{r['check']}" for c, r in result.items() if r["check"] not in ("lost",) and r["check"] != args.expect]
    if lost:
        print(f"Sau các byte này DD mất trả lời: {' '.join(lost)}")
    if args.expect and odd:
        print(f"DD sau byte khác {args.expect}: {' '.join(odd[:40])}")
    print(f"json: {out}\nlog: {raw_path}")
    return 0 if status.startswith("scan done") else 1


def diff(a, b):
    load = lambda n: json.load(open(os.path.join(LOGS, f"scan_{n}.json"), encoding="utf-8"))["result"]
    ra, rb = load(a), load(b)
    print(f"{'cmd':4} {a:>28} | {b}")
    n = 0
    for cmd in sorted(set(ra) | set(rb)):
        va = ",".join(sorted(ra.get(cmd, {}).get("values", {}))) or "-"
        vb = ",".join(sorted(rb.get(cmd, {}).get("values", {}))) or "-"
        if va != vb:
            n += 1
            print(f"{cmd:4} {va:>28} | {vb}")
    print(f"{n} byte trả lời khác nhau giữa '{a}' và '{b}'")
    return 0


def main():
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port")
    ap.add_argument("--label")
    ap.add_argument("--timeout", type=float, default=420)
    ap.add_argument("--expect", default="", help="giá trị DD mong đợi khi kiểm tra, ví dụ 00 ở tường")
    ap.add_argument("--diff", nargs=2, metavar=("A", "B"))
    args = ap.parse_args()
    if args.diff:
        sys.exit(diff(*args.diff))
    if not args.port or not args.label:
        ap.error("cần --port và --label (hoặc --diff A B)")
    sys.exit(run(args))


if __name__ == "__main__":
    main()
