"""Đo cảm biến IR MAX trong N giây cho từng cách đọc, tóm tắt và ghi kết quả theo nhãn bước test.

  python tools/ir_capture.py --port COM12 --reset --label "1-2 nhan dien + nen" --seconds 5
  python tools/ir_capture.py --port COM12 --label "4.3 trang 10cm"          # cả 3 chế độ, mỗi chế độ 3 s
  python tools/ir_capture.py --port COM12 --label "x" --mode forum           # chỉ một chế độ
  python tools/ir_capture.py --summary                                       # bảng tất cả bước đã đo

Chế độ (firmware phím 1/2/3):
  forum  DF rồi DD, byte = nửa trái/phải   (Arduino forum)
  pdf    chỉ DD, byte = nửa trái/phải      (01-Meccano-MAX-Control-codes.pdf)
  mc     A0, cả byte, mm ~ 962 - 6.75*byte (MrDreamBot/MeccaChannel, tác giả ghi chưa chạy)

Mỗi lần đo lưu log gốc vào logs/ir_<thời gian>_raw.log và nối một dòng JSON cho mỗi chế độ vào
logs/ir_results.jsonl. Cổng mở không reset board trừ khi có --reset.
Mã thoát: 0 có chế độ đọc được, 1 không chế độ nào có lần đọc hợp lệ, 2 lỗi cổng.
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
RESULTS = os.path.join(LOGS, "ir_results.jsonl")
MM_PER_STEP = 12.5  # ước lượng từ diễn đàn, chỉ để tham khảo
MODES = {"forum": "1", "pdf": "2", "mc": "3"}
SETTLE_S = 0.6  # bỏ các dòng ngay sau khi đổi chế độ (DF khởi động, dòng cũ còn trong bộ đệm)


def kv(line):
    return dict(re.findall(r"(\w+)=(\S+)", line))


def stats(vals):
    return {"median": statistics.median(vals), "min": min(vals), "max": max(vals),
            "spread": max(vals) - min(vals)} if vals else None


def summarize(lines, seconds, mode):
    reads, errors, modules, ready = [], {}, {}, None
    for line in lines:
        if line.startswith("module slot="):
            f = kv(line)
            modules[int(f["slot"])] = f.get("name")
        elif line.startswith("ready="):
            ready = kv(line)
        elif line.startswith("ir ") and "status=" in line:
            f = kv(line)
            if f.get("mode", mode) == mode and f.get("cmd") != "DF":
                errors[f["status"]] = errors.get(f["status"], 0) + 1
        elif line.startswith("ir ") and "rx=" in line:
            f = kv(line)
            if f.get("mode", mode) == mode and f.get("cmd") != "DF":
                reads.append(f)
    res = {"mode": mode, "reads": len(reads), "errors": errors, "rate_hz": round(len(reads) / seconds, 1),
           "modules": modules, "ready": ready}
    total = len(reads) + sum(errors.values())
    res["ok_pct"] = round(100 * len(reads) / total, 1) if total else 0.0
    res["value"] = stats([int(r["value"]) for r in reads if "value" in r])
    res["left"] = stats([int(r["left"]) for r in reads])
    res["right"] = stats([int(r["right"]) for r in reads])
    res["mc_mm"] = stats([int(962 - 6.75 * int(r["value"])) for r in reads if "value" in r]) if mode == "mc" else None
    if reads:
        raws = [r["rx"] for r in reads]
        res["raw_top"] = max(set(raws), key=raws.count)
        res["raw_distinct"] = len(set(raws))
    return res


def show(label, r):
    mode = r.get("mode", "forum")
    if r["reads"] == 0:
        detail = "không có lần đọc hợp lệ"
    elif mode == "mc":
        v, mm = r.get("value"), r.get("mc_mm")
        detail = f"byte={v['median']:g} (min {v['min']}, max {v['max']}) ~{mm['median']:g} mm"
    else:
        eyes = []
        for eye, name in (("left", "trái"), ("right", "phải")):
            e = r.get(eye)
            eyes.append(f"{name}={e['median']:g} (min {e['min']}, max {e['max']}, ~{e['median'] * MM_PER_STEP:.0f} mm)")
        detail = "; ".join(eyes)
    mods = ", ".join(f"slot{k}={v}" for k, v in sorted(r.get("modules", {}).items())) if r.get("modules") else ""
    print(f"[{label}] {mode:5} | {detail} | raw hay gặp {r.get('raw_top', '—')}"
          f" ({r.get('raw_distinct', 0)} giá trị khác nhau) | {r['reads']} lần đọc, {r['rate_hz']}/s, OK {r['ok_pct']}%"
          + (f", lỗi {r['errors']}" if r["errors"] else "") + (f" | {mods}" if mods else ""))


class Port:
    def __init__(self, ser, raw):
        self.ser, self.raw, self.buf = ser, raw, b""

    def read_for(self, seconds, until=None):
        lines, end = [], time.monotonic() + seconds
        while time.monotonic() < end:
            waiting = self.ser.in_waiting
            data = self.ser.read(waiting if waiting else 1)
            if not data:
                continue
            self.raw.write(data)
            self.buf += data
            *done, self.buf = self.buf.split(b"\n")
            for d in done:
                line = d.decode("utf-8", "replace").strip()
                lines.append(line)
                if until and line.startswith(until):
                    return lines
        return lines

    def send(self, key):
        self.ser.write(key.encode())
        self.raw.write(f"\n>>> {key}\n".encode())


def capture(args):
    import serial
    os.makedirs(LOGS, exist_ok=True)
    raw_path = os.path.join(LOGS, time.strftime("ir_%Y%m%d_%H%M%S_raw.log"))
    ser = serial.Serial()
    ser.port, ser.baudrate, ser.timeout = args.port, 115200, 0.1
    ser.dtr = ser.rts = False
    try:
        ser.open()
    except serial.SerialException as e:
        print(f"không mở được {args.port}: {e}")
        return 2
    modes = list(MODES) if args.mode == "all" else [args.mode]
    # --mode none: không gửi phím chế độ (không gửi lại DF), chỉ gửi --keys rồi đo
    summarize_mode = "forum"
    results = []
    try:
        with open(raw_path, "wb") as raw:
            port = Port(ser, raw)
            boot = []
            if args.reset:
                ser.rts = True
                time.sleep(0.1)
                ser.rts = False
                boot = port.read_for(10, until="ready=")  # discovery khoảng 2-3 s
                if not any(l.startswith("ready=") for l in boot):
                    print("không thấy dòng ready= sau reset (board có chạy firmware max-ir-test không?)")
            else:
                ser.reset_input_buffer()
            for mode in modes:
                if mode in MODES:
                    port.send(MODES[mode])
                for k in args.keys:
                    port.send(k)
                    time.sleep(0.02)
                for line in port.read_for(SETTLE_S + (0.8 if args.keys else 0)):
                    if line.startswith(("send cmd=", "read cmd=", "x cần", "c cần")):
                        print(f"  {line}")
                lines = port.read_for(args.seconds)
                r = summarize(boot + lines, args.seconds, mode if mode in MODES else summarize_mode)
                r["keys"] = args.keys
                boot = []  # module/ready chỉ gắn vào chế độ đầu tiên
                r.update({"label": args.label, "time": time.strftime("%Y-%m-%d %H:%M:%S"),
                          "seconds": args.seconds, "raw_log": os.path.relpath(raw_path, ROOT)})
                results.append(r)
            if args.mode == "all":
                port.send(MODES["forum"])  # trả firmware về chế độ mặc định
                port.read_for(0.2)
    finally:
        ser.close()
    with open(RESULTS, "a", encoding="utf-8") as f:
        for r in results:
            f.write(json.dumps(r, ensure_ascii=False) + "\n")
    for r in results:
        show(args.label, r)
    print(f"log: {raw_path}")
    return 0 if any(r["reads"] for r in results) else 1


def summary():
    if not os.path.exists(RESULTS):
        print("chưa có kết quả")
        return 0
    with open(RESULTS, encoding="utf-8") as f:
        for line in f:
            r = json.loads(line)
            r.setdefault("value", None)
            show(f"{r['time'][11:]} {r['label']}", r)
    return 0


def main():
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port")
    ap.add_argument("--label", default="")
    ap.add_argument("--seconds", type=float, default=3.0, help="thời gian đo cho mỗi chế độ")
    ap.add_argument("--mode", choices=["all", "none", *MODES], default="all",
                    help="none = không gửi phím chế độ (giữ trạng thái cảm biến)")
    ap.add_argument("--keys", default="", help="phím gửi trước khi đo, ví dụ xE5 hoặc cE5")
    ap.add_argument("--reset", action="store_true", help="reset board trước khi đo (để thấy discovery)")
    ap.add_argument("--summary", action="store_true")
    args = ap.parse_args()
    if args.summary:
        sys.exit(summary())
    if not args.port or not args.label:
        ap.error("cần --port và --label (hoặc --summary)")
    sys.exit(capture(args))


if __name__ == "__main__":
    main()
