"""Dò lệnh cấu hình cảm biến IR: gửi từng byte (lệnh x của firmware), rồi đọc DD một lúc và ghi phân bố.

Robot đặt cố định trước một mục tiêu (ví dụ tường 20 cm), ánh sáng giữ ổn định. Không cần người thao tác.

  python tools/ir_probe.py --port COM12 --label tuong20                 # thứ tự mặc định: các vùng đã thấy phản ứng trước
  python tools/ir_probe.py --port COM12 --label tuong20 --bytes E0-EF,D9,DA
  python tools/ir_probe.py --port COM12 --label tuong20 --target 00     # dừng khi DD về 00 >= 90%

Cứ mỗi --baseline-every byte lại đọc DD không gửi gì để phát hiện ánh sáng/mục tiêu thay đổi.
Kết quả: logs/probe_<label>_<thời gian>.jsonl (một dòng mỗi byte) và log gốc _raw.log.
"""
import argparse
import json
import os
import re
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LOGS = os.path.join(ROOT, "logs")
SKIP = {0xFC, 0xFE, 0xFF}  # byte dò / đầu frame
DEFAULT_ORDER = "E0-EF,D9,DA,DB,F0-FB,40-7F,A0-BF,80-9F,C0-D8,DC-DF,00-3F,FD"


def parse_bytes(spec):
    out = []
    for part in spec.split(","):
        part = part.strip()
        if not part:
            continue
        if "-" in part:
            a, b = (int(x, 16) for x in part.split("-"))
            out += list(range(a, b + 1))
        else:
            out.append(int(part, 16))
    seen, res = set(), []
    for b in out:
        if b not in seen and b not in SKIP:
            seen.add(b)
            res.append(b)
    return res


class Port:
    def __init__(self, ser, raw):
        self.ser, self.raw, self.buf = ser, raw, b""

    def lines_for(self, seconds):
        lines, end = [], time.monotonic() + seconds
        while time.monotonic() < end:
            data = self.ser.read(self.ser.in_waiting or 1)
            if not data:
                continue
            self.raw.write(data)
            self.buf += data
            *done, self.buf = self.buf.split(b"\n")
            lines += [d.decode("utf-8", "replace").strip() for d in done]
        return lines

    def send(self, text):
        self.ser.write(text.encode())
        self.raw.write(f"\n>>> {text}\n".encode())


def dd_hist(lines):
    hist = {}
    for line in lines:
        m = re.search(r"cmd=DD rx=([0-9A-F]{2})", line)
        if m:
            hist[m.group(1)] = hist.get(m.group(1), 0) + 1
    return hist


def fmt(hist):
    total = sum(hist.values()) or 1
    return " ".join(f"{k}:{round(100 * v / total)}%" for k, v in sorted(hist.items(), key=lambda kv: -kv[1])[:5])


def main():
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", required=True)
    ap.add_argument("--label", required=True)
    ap.add_argument("--bytes", default=DEFAULT_ORDER)
    ap.add_argument("--read", type=float, default=1.5, help="giây đọc DD sau mỗi byte")
    ap.add_argument("--target", default="", help="giá trị DD cần tìm, ví dụ 00; dừng khi đạt >= 90%%")
    ap.add_argument("--baseline-every", type=int, default=16)
    args = ap.parse_args()

    import serial
    os.makedirs(LOGS, exist_ok=True)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    out_path = os.path.join(LOGS, f"probe_{args.label}_{stamp}.jsonl")
    raw_path = os.path.join(LOGS, f"probe_{args.label}_{stamp}_raw.log")
    ser = serial.Serial()
    ser.port, ser.baudrate, ser.timeout = args.port, 115200, 0.05
    ser.dtr = ser.rts = False
    ser.open()
    found = None
    try:
        with open(raw_path, "wb") as raw, open(out_path, "w", encoding="utf-8") as out:
            port = Port(ser, raw)
            ser.reset_input_buffer()

            def baseline(tag):
                h = dd_hist(port.lines_for(args.read))
                print(f"[nền {tag}] DD {fmt(h)}")
                out.write(json.dumps({"baseline": tag, "dd": h}) + "\n")
                return h

            baseline("đầu")
            for i, b in enumerate(parse_bytes(args.bytes)):
                if i and i % args.baseline_every == 0:
                    baseline(f"trước {b:02X}")
                port.send(f"x{b:02X}")
                lines = port.lines_for(0.8 + args.read)
                reply = next((l for l in lines if l.startswith("send cmd=")), "")
                after = [l for l in lines if "cmd=DD" in l]
                h = dd_hist(after)
                rx = reply.split("rx=", 1)[1].strip() if "rx=" in reply else "?"
                print(f"{b:02X} trả: {rx[:30]:30} | DD sau: {fmt(h)}")
                out.write(json.dumps({"cmd": f"{b:02X}", "reply": rx, "dd": h}) + "\n")
                out.flush()
                if args.target and h and h.get(args.target, 0) >= 0.9 * sum(h.values()):
                    found = f"{b:02X}"
                    print(f"DD về {args.target} sau byte {found}; dừng dò")
                    break
            baseline("cuối")
    finally:
        ser.close()
    print(f"kết quả: {out_path}\nlog: {raw_path}")
    return 0 if (found or not args.target) else 1


if __name__ == "__main__":
    sys.exit(main())
