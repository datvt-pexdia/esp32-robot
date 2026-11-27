"""Điều khiển firmware max-wall-test: lùi/tiến từng bước trước tường, ghi IR sau mỗi bước.

  python tools/wall_test.py --port COM12 --measure                      # chỉ đo, không chạy bánh
  python tools/wall_test.py --port COM12 --back 3 --allow-motion        # lùi 3 bước (~2 cm/bước)
  python tools/wall_test.py --port COM12 --forward 2 --allow-motion     # tiến 2 bước về phía tường
  python tools/wall_test.py --port COM12 --set-back-mm 170 --measure  # đặt quãng đã lùi theo thước
  python tools/wall_test.py --summary                                   # bảng mọi lần đo

Bánh chỉ quay khi có --allow-motion. Dừng ngay khi một bước không sạch (fault, mất phản hồi,
không xác nhận dừng) hoặc firmware từ chối (quá 20 cm / quá gần tường). Kết quả: logs/wall_results.jsonl.
"""
import argparse
import json
import os
import re
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LOGS = os.path.join(ROOT, "logs")
RESULTS = os.path.join(LOGS, "wall_results.jsonl")
WALL = re.compile(r"wall (\S+) step=(\d+) back_codes=(-?\d+) back_mm=(-?\d+) DD=(\w\w)\((\d+)/(\d+)\) "
                  r"D9=(\w\w)\((\w\w)-(\w\w)\) DA=(\w\w)\((\w\w)-(\w\w)\) ir_err=(\d+)")


class Board:
    def __init__(self, port, raw):
        import serial
        self.ser = serial.Serial()
        self.ser.port, self.ser.baudrate, self.ser.timeout = port, 115200, 0.05
        self.ser.dtr = self.ser.rts = False
        self.ser.open()
        self.raw, self.buf = raw, b""

    def lines(self, seconds, until=None):
        out, end = [], time.monotonic() + seconds
        while time.monotonic() < end:
            data = self.ser.read(self.ser.in_waiting or 1)
            if not data:
                continue
            self.raw.write(data)
            self.buf += data
            *done, self.buf = self.buf.split(b"\n")
            for d in done:
                line = d.decode("utf-8", "replace").strip()
                out.append(line)
                if until and re.search(until, line):
                    return out
        return out

    def send(self, key, until, seconds):
        self.ser.write(key.encode())
        return self.lines(seconds, until)


def parse(line):
    m = WALL.search(line)
    if not m:
        return None
    g = m.groups()
    return {"label": g[0], "step": int(g[1]), "back_codes": int(g[2]), "back_mm": int(g[3]),
            "dd": g[4], "dd_share": f"{g[5]}/{g[6]}", "d9": int(g[7], 16), "d9_range": f"{g[8]}-{g[9]}",
            "da": int(g[10], 16), "da_range": f"{g[11]}-{g[12]}", "ir_err": int(g[13])}


def show(r):
    print(f"bước {r['step']:2d} {r['label']:<13} lùi {r['back_mm']:4d} mm | DD={r['dd']} ({r['dd_share']}) "
          f"| D9={r['d9']:02X} ({r['d9_range']}) DA={r['da']:02X} ({r['da_range']}) | {r.get('reason', '')}")


def main():
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port")
    ap.add_argument("--back", type=int, default=0)
    ap.add_argument("--forward", type=int, default=0)
    ap.add_argument("--measure", action="store_true")
    ap.add_argument("--set-back-mm", type=int, help="đặt lại quãng đã lùi theo thước, 0..999 mm")
    ap.add_argument("--allow-motion", action="store_true")
    ap.add_argument("--summary", action="store_true")
    args = ap.parse_args()
    if args.summary:
        if os.path.exists(RESULTS):
            for line in open(RESULTS, encoding="utf-8"):
                show(json.loads(line))
        return 0
    if not args.port:
        ap.error("cần --port")
    if (args.back or args.forward) and not args.allow_motion:
        ap.error("--back/--forward làm bánh quay: cần --allow-motion (robot trên sàn, sẵn ngắt nguồn)")
    os.makedirs(LOGS, exist_ok=True)
    raw_path = os.path.join(LOGS, time.strftime("wall_%Y%m%d_%H%M%S_raw.log"))
    plan = [("m", "measure")] if args.measure else []
    plan += [("k", "back")] * args.back + [("j", "forward")] * args.forward
    code = 0
    with open(raw_path, "wb") as raw:
        b = Board(args.port, raw)
        try:
            b.lines(0.3)
            if args.set_back_mm is not None:
                got = b.send(f"p{args.set_back_mm:03d}", r"^set back_mm", 3)
                print("  " + (got[-1] if got else "không có phản hồi pNNN"))
            for key, what in plan:
                lines = b.send(key, r"^wall |^refuse|^not ready", 12)
                for line in lines:
                    if line.startswith(("step begin", "step end", "fault", "refuse", "step not clean",
                                        "not ready", "ir ")):
                        print("  " + line)
                end = next((l for l in lines if l.startswith("step end")), "")
                if any(l.startswith(("refuse", "not ready")) for l in lines):
                    code = 2
                    break
                r = next((parse(l) for l in lines if parse(l)), None)
                if not r:
                    print("không thấy dòng kết quả 'wall' - dừng")
                    code = 1
                    break
                m = re.search(r"reason=(\S+) travel=(\S+) untrusted=(\S+) stop=(\S+)", end)
                if m:
                    r.update(reason=m.group(1), travel=m.group(2), untrusted=m.group(3), stop=m.group(4))
                r["time"] = time.strftime("%Y-%m-%d %H:%M:%S")
                with open(RESULTS, "a", encoding="utf-8") as f:
                    f.write(json.dumps(r, ensure_ascii=False) + "\n")
                show(r)
                more = b.lines(0.3)
                if any(l.startswith("step not clean") for l in lines + more):
                    print("bước không sạch - dừng chuỗi, kiểm tra robot")
                    code = 1
                    break
        except KeyboardInterrupt:
            code = 130
        finally:
            b.ser.write(b"s")
            b.lines(0.5)
            b.ser.close()
    print(f"log: {raw_path}")
    return code


if __name__ == "__main__":
    sys.exit(main())
