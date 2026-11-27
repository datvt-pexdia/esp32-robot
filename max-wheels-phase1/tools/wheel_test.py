"""Bài test hai bánh MAX Buddy Phase 1 qua console UART của ESP32-S3.

Trình tự: gửi d, đợi ready=1 của lượt discovery mới, rồi chạy l, r, b tuần tự.
Với mỗi lượt kiểm tra valid, position, bánh nào đổi vị trí, stop reason và fault.
Luôn gửi s khi kết thúc và đóng cổng COM.

  python tools/wheel_test.py --port COM12                    # chỉ discovery, bánh không quay
  python tools/wheel_test.py --port COM12 --confirm-lifted   # chạy l, r, b - chỉ khi đã kê bánh
  python tools/wheel_test.py --replay logs/wheel_test_X_raw.log   # phân tích lại log đã lưu

Log ghi vào logs/: *_raw.log (byte gốc từ cổng), *.log (có mốc thời gian, lệnh gửi, kết luận)
và *.json (kết quả máy đọc được). Mã thoát: 0 PASS, 1 FAIL, 2 lỗi cổng/thiết lập.
"""
import argparse
import json
import math
import os
import re
import sys
import time
from collections import Counter

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BAUD = 115200
ACTIVE_BY_KEY = {"l": (True, False), "r": (False, True), "b": (True, True),
                 "L": (True, False), "R": (False, True), "B": (True, True),  # viết hoa = 10 s
                 "o": (True, True),  # o = cả hai bánh quay đúng 1 vòng rồi tự dừng
                 "q": (True, True), "e": (True, True),   # xoay tại chỗ trái/phải 90°
                 "Q": (True, True), "E": (True, True)}   # xoay tại chỗ trái/phải 180°
TARGET_KEYS = set("oqeQE")  # lượt có đích số mã, kết thúc bằng target_reached
TRACK_WIDTH_MM = 153.0      # tâm-tâm hai bánh: 190 mm mép ngoài - 37 mm bề rộng lốp
REV_TOLERANCE = 4  # mã (~18°) cho phép lệch khi kiểm tra quay đúng 1 vòng
SYNC_TOLERANCE = 3  # mã: hai bánh chạy cùng lúc không được lệch quãng hơn mức này
SIDE = {0: "trái", 1: "phải"}
MIN_MOVES = 2  # số lần đổi vị trí tối thiểu để coi bánh được lệnh chạy là có quay
CODES_PER_REV = 80
WHEEL_DIAMETER_MM = 80.0  # đo bằng thước 2026-11-25; chưa hiệu chuẩn bằng chạy trên sàn
CONFIG_KEYS = {"f": "direction=", "<": "speed=", ">": "speed="}  # phím cấu hình -> dòng xác nhận

BUS_CHECKLIST = [
    "GPIO17 (TX open-drain) và GPIO18 (RX) cùng vào một nút DATA phía LV của BSS138",
    "LV của BSS138 nối 3V3, HV nối mức cao của bus, HV-DATA nối dây DATA motor",
    "Nguồn motor đang bật, GND motor chung với GND ESP32-S3",
    "Timing: pulses=-1 nghĩa là đường DATA im hoàn toàn trong 40 ms sau lệnh; "
    "pulses>0 mà vẫn no_reply/bad_pulse là lệch timing hoặc ngưỡng xung trong protocol.h",
]


def kv(line):
    return dict(re.findall(r"(\w+)=(\S+)", line))


def pos(value):
    """position=none (mất phản hồi) -> None; position=0 là vị trí hợp lệ."""
    if value is None or value in ("none", "-1"):
        return None
    return int(value)


# ---------------------------------------------------------------- phân tích

def analyze_discovery(lines):
    slots = {}
    ready = None
    for line in lines:
        if line.startswith("discovery ") and "attempt=" in line or line.startswith("discovery wheel="):
            f = kv(line)
            slot = int(f.get("slot", f.get("wheel", -1)))
            s = slots.setdefault(slot, {"attempts": 0, "status": Counter(), "rx": [], "pulses": [],
                                        "result": None})
            s["attempts"] += 1
            s["status"][f.get("status")] += 1
            s["rx"].append(f.get("rx"))
            if "pulses" in f:
                s["pulses"].append(int(f["pulses"]))
        elif line.startswith("discovery slot=") and "result=" in line:
            f = kv(line)
            slots.setdefault(int(f["slot"]), {"attempts": 0, "status": Counter(), "rx": [],
                                              "pulses": []})["result"] = f["result"]
        elif line.startswith("ready="):
            ready = int(kv(line)["ready"])
    any_ok = any(s["status"].get("ok") for s in slots.values())
    all_silent = bool(slots) and all(s["pulses"] and max(s["pulses"]) < 0 for s in slots.values())
    return {
        "ready": ready,
        "slots": {k: {**v, "status": dict(v["status"])} for k, v in sorted(slots.items())},
        "no_feedback": not any_ok,
        "line_silent": all_silent,
    }


def parse_steps(spec):
    """'lrb' -> từng ký tự; 'R@5,L@5,B@5' -> (phím, gửi s sau N giây kể từ run begin)."""
    if "," not in spec and "@" not in spec:
        return [(k, None) for k in spec]
    steps = []
    for token in spec.split(","):
        key, _, after = token.strip().partition("@")
        steps.append((key, float(after) if after else None))
    return steps


def analyze_run(key, lines, expect_reason="time_limit"):
    active = ACTIVE_BY_KEY[key]
    res = {"key": key, "complete": False, "reason": None, "fault": None, "before": None,
           "slots": {}, "stop": {}, "settle": {}, "checks": [], "warnings": []}
    samples = {0: [], 1: []}
    for line in lines:
        f = kv(line)
        if line.startswith("run begin"):
            res["direction"], res["dir_cmd"] = f.get("direction"), f.get("dir_cmd")
            res["target_codes"] = int(f.get("target_codes", 0))
            res["sync"] = f.get("sync") == "1"
            a = f.get("active", "")
            if re.fullmatch(r"[01],[01]", a):
                active = tuple(x == "1" for x in a.split(","))
        elif line.startswith("sample "):
            samples[int(f["slot"])].append({"t": int(f["t_ms"]), "status": f["status"],
                                            "valid": f.get("valid") == "1", "position": pos(f.get("position"))})
        elif line.startswith("target_reached "):
            res.setdefault("targets", {})[int(f["slot"])] = {
                "travel": int(f["travel"]), "start": pos(f["start"]), "position": pos(f["position"]),
                "t_ms": int(f["t_ms"])}
        elif line.startswith("fault "):
            res["fault"] = {"slot": int(f["slot"]), "reason": f["reason"]}
        elif line.startswith("stop reason="):
            res["reason"] = f["reason"]
            res["before"] = [pos(x) for x in f.get("before", "none,none").split(",")]
            if "travel" in f:
                res["travel"] = [int(x) for x in f["travel"].split(",")]
                res["holds"] = [int(x) for x in f.get("holds", "0,0").split(",")]
        elif line.startswith("stop_reply"):
            phase = f.get("phase")
            if phase in ("stop", "settle"):
                res[phase][int(f["slot"])] = {"status": f["status"], "valid": f.get("valid") == "1",
                                              "position": pos(f.get("position"))}
        elif line.startswith("run end"):
            res["complete"] = True
            res["stop_state"] = f.get("stop")

    for slot in (0, 1):
        ss = samples[slot]
        positions = [s["position"] for s in ss if s["valid"]]
        moves = sum(1 for a, b in zip(positions, positions[1:]) if a != b)
        res["slots"][slot] = {
            "active": active[slot], "samples": len(ss), "valid": len(positions),
            "invalid_status": dict(Counter(s["status"] for s in ss if not s["valid"])),
            "first": positions[0] if positions else None, "last": positions[-1] if positions else None,
            "distinct": len(set(positions)), "moves": moves,
        }
        stop, settle = res["stop"].get(slot), res["settle"].get(slot)
        if stop and settle and stop["valid"] and settle["valid"]:
            res["slots"][slot]["after_stop"] = [stop["position"], settle["position"]]

    def check(ok, text):
        res["checks"].append({"ok": bool(ok), "text": text})

    check(res["complete"], "nhận đủ run begin ... run end trong thời gian chờ")
    last_t = max((s["t"] for ss in samples.values() for s in ss), default=None)
    res["run_ms"] = last_t
    check(res["reason"] == expect_reason,
          f"stop reason={expect_reason} (thực tế: {res['reason']}, mẫu cuối t={last_t} ms"
          + (f", fault slot={res['fault']['slot']} {res['fault']['reason']}" if res["fault"] else "") + ")")
    dir_codes = (res.get("dir_cmd") or "").split(",")
    for slot in (0, 1):
        s = res["slots"][slot]
        name = f"slot {slot} ({SIDE[slot]})"
        positions = [x["position"] for x in samples[slot] if x["valid"]]
        # Quãng đi có dấu, mở vòng theo chu kỳ 80 mã (bước ngắn nhất).
        s["net"] = sum((b - a + 40) % 80 - 40 for a, b in zip(positions, positions[1:]))
        # Thời gian dài nhất liên tục đọc position=0 (vùng chết quanh mốc 0) trong lúc chạy.
        zero_ms, run_start = 0, None
        for x in samples[slot]:
            if x["valid"] and x["position"] == 0:
                run_start = x["t"] if run_start is None else run_start
                zero_ms = max(zero_ms, x["t"] - run_start)
            else:
                run_start = None
        s["zero_ms"] = zero_ms
        code = dir_codes[slot] if slot < len(dir_codes) else ""
        if s["active"] and code[:1] in ("2", "3") and len(positions) >= 10:
            # Đã xác nhận bằng mắt ở chiều tiến (2026-11-25): 0x3n làm vị trí giảm, 0x2n làm tăng.
            want = -1 if code[0] == "3" else 1
            check(s["net"] * want >= 10,
                  f"{name} quay đúng chiều của mã {code}: vị trí {'giảm' if want < 0 else 'tăng'} "
                  f"(thực tế {s['net']:+d} mã)")
        tc = res.get("target_codes") or 0
        if tc:
            tgt = res.get("targets", {}).get(slot)
            settle = res["settle"].get(slot)
            if not tgt:
                check(False, f"{name} báo target_reached (đủ {tc} mã)")
            else:
                # Dừng chung khi TRUNG BÌNH đủ đích, nên từng bánh có thể thiếu/thừa vài mã.
                check(tc - REV_TOLERANCE <= abs(tgt["travel"]) <= tc + REV_TOLERANCE,
                      f"{name} đi {tgt['travel']:+d} mã lúc dừng (đích {tc}, cho phép ±{REV_TOLERANCE})")
                if key == "o" and settle and settle["valid"] and tgt["start"] is not None:
                    d = ((settle["position"] - tgt["start"] + 40) % 80 + 80) % 80 - 40
                    s["rev_error"] = d
                    check(abs(d) <= REV_TOLERANCE,
                          f"{name} về đúng chỗ cũ: bắt đầu {tgt['start']}, dừng hẳn ở {settle['position']} "
                          f"(lệch {d:+d} mã ≈ {d * 360 / 80:+.1f}°)")
        if s["active"]:
            check(s["valid"] > 0, f"{name} được lệnh chạy có phản hồi hợp lệ ({s['valid']}/{s['samples']} mẫu)")
            check(s["moves"] >= MIN_MOVES, f"{name} được lệnh chạy đổi vị trí >= {MIN_MOVES} lần (thực tế {s['moves']})")
        else:
            check(s["moves"] == 0, f"{name} không được lệnh chạy thì đứng yên (đổi vị trí {s['moves']} lần)")
        stop, settle = res["stop"].get(slot), res["settle"].get(slot)
        if stop and settle and stop["valid"] and settle["valid"]:
            check(stop["position"] == settle["position"],
                  f"{name} đứng yên sau STOP (vị trí {stop['position']} -> {settle['position']} sau 300 ms)")
        else:
            check(False, f"{name} có phản hồi hợp lệ khi STOP và settle")
        if not stop or not stop["valid"]:
            res["warnings"].append(f"{name}: phản hồi STOP không hợp lệ ({stop['status'] if stop else 'không có'})")
        if s["invalid_status"]:
            res["warnings"].append(f"{name}: mẫu lỗi {s['invalid_status']}")
    if active[0] and active[1] and res.get("travel"):
        # Thông tin, không phải tiêu chí: hai bánh chạy tự do (không giữ bánh), chỉ dừng chung frame.
        gap = abs(abs(res["travel"][0]) - abs(res["travel"][1]))
        res["sync_gap"] = gap
        res["warnings"].append(f"quãng hai bánh lúc dừng {res['travel'][0]:+d} / {res['travel'][1]:+d} mã, "
                               f"lệch {gap} mã (~{gap * math.pi * WHEEL_DIAMETER_MM / CODES_PER_REV:.0f} mm)")
    tg = res.get("targets", {})
    if key in "qeQE" and 0 in tg and 1 in tg:
        # Góc robot xoay tại chỗ = trung bình quãng hai bánh / (T/2), tính từ quãng mã lúc dừng.
        mean_codes = (abs(tg[0]["travel"]) + abs(tg[1]["travel"])) / 2
        res["turn_deg"] = mean_codes / CODES_PER_REV * WHEEL_DIAMETER_MM / TRACK_WIDTH_MM * 360
    res["pass"] = all(c["ok"] for c in res["checks"])
    res["no_feedback_both"] = all(res["slots"][s]["valid"] == 0 for s in (0, 1))
    return res


def split_runs(lines):
    """Tách log thành [(key, các dòng của lượt)] theo dấu run begin/run end."""
    runs, current = [], None
    for line in lines:
        if line.startswith("run begin"):
            current = (kv(line)["key"], [line])
            runs.append(current)
        elif current:
            current[1].append(line)
            if line.startswith("run end"):
                current = None
    return runs


# ---------------------------------------------------------------- báo cáo

def report_discovery(d, out):
    out(f"DISCOVERY: ready={d['ready']}")
    for slot, s in d["slots"].items():
        out(f"  slot {slot} ({SIDE.get(slot, '?')}): {s['attempts']} lần, status={s['status']}, "
            f"rx={'/'.join(x for x in s['rx'] if x)}, kết quả={s.get('result')}")
    if d["no_feedback"]:
        out("  KHÔNG có phản hồi hợp lệ từ bánh nào - dừng thử. Cần kiểm tra:"
            + (" (đường DATA im hoàn toàn)" if d["line_silent"] else ""))
        for item in BUS_CHECKLIST:
            out(f"   - {item}")


def report_run(r, out):
    out(f"RUN {r['key']}: {'PASS' if r['pass'] else 'FAIL'}  direction={r.get('direction')} "
        f"dir_cmd={r.get('dir_cmd')}  reason={r['reason']}  before={r['before']}  {r.get('stop_state') or ''}"
        + (f"  => robot xoay ≈ {r['turn_deg']:.1f}° (tính từ vị trí bánh)" if r.get("turn_deg") else ""))
    for slot, s in r["slots"].items():
        after = s.get("after_stop")
        out(f"  slot {slot} ({SIDE[slot]}) active={int(s['active'])}: valid {s['valid']}/{s['samples']}, "
            f"position {s['first']} -> {s['last']}, đổi {s['moves']} lần, quãng {s.get('net', 0):+d} mã, "
            f"đứng ở 0 lâu nhất {s.get('zero_ms', 0)} ms"
            + (f", ≈{s['net'] / CODES_PER_REV:+.2f} vòng = {s['net'] / CODES_PER_REV * math.pi * WHEEL_DIAMETER_MM / 10:+.1f} cm"
               if s.get("net") else "")
            + (f", STOP {after[0]} -> settle {after[1]}" if after else ""))
    for c in r["checks"]:
        out(f"  [{'OK ' if c['ok'] else 'XX '}] {c['text']}")
    for w in r["warnings"]:
        out(f"  [!!] {w}")


# ---------------------------------------------------------------- chạy thật

class Link:
    def __init__(self, port, raw_path, log_path, echo=True):
        import serial  # import muộn để --replay không cần pyserial
        self.serial_mod = serial
        self.ser = serial.Serial()
        self.ser.port, self.ser.baudrate = port, BAUD
        self.ser.timeout, self.ser.write_timeout = 0.1, 1.0
        self.ser.dtr = self.ser.rts = False  # mở cổng không reset board / không vào download mode
        self.raw = open(raw_path, "wb")
        self.log = open(log_path, "w", encoding="utf-8")
        self.start = time.monotonic()
        self.buf = b""
        self.lines = []
        self.times = []  # thời điểm (monotonic) nhận từng dòng, để đo độ trễ STOP
        self.echo = echo

    def note(self, text):
        stamped = f"[{time.monotonic() - self.start:8.3f}] {text}"
        self.log.write(stamped + "\n")
        self.log.flush()
        if self.echo:
            print(stamped, flush=True)

    def open(self):
        self.ser.open()
        time.sleep(0.2)
        self.ser.reset_input_buffer()

    def send(self, key):
        self.ser.write(key.encode())
        self.ser.flush()
        self.note(f">>> gửi '{key}'")
        return len(self.lines)

    def pump(self):
        # Đọc đúng số byte đang chờ; read(4096) trên driver CH343 chờ đủ 4 KB -> trễ ~1,5 s.
        waiting = self.ser.in_waiting
        data = self.ser.read(waiting if waiting else 1)
        if not data:
            return
        self.raw.write(data)
        self.raw.flush()
        self.buf += data
        *done, self.buf = self.buf.split(b"\n")
        for raw in done:
            line = raw.decode("utf-8", "replace").strip("\r").strip()
            self.lines.append(line)
            self.times.append(time.monotonic())
            self.note(line)

    def wait(self, since, done, timeout):
        """Đọc tới khi done(các dòng từ chỉ số since) đúng hoặc hết timeout. Trả về True/False."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.pump()
            if done(self.lines[since:]):
                return True
        return False

    def close(self):
        try:
            if self.ser.is_open:
                try:
                    since = self.send("s")
                    self.wait(since, lambda ls: sum(l.startswith("stop_reply phase=manual") for l in ls) >= 2, 2.0)
                finally:
                    self.ser.close()
        finally:
            self.raw.close()
            self.log.close()


def discovery_done(lines):
    """ready= của lượt discovery mới: phải đến sau 'discovery begin' cuối cùng (firmware mới)
    hoặc ít nhất sau một dòng discovery (firmware cũ chưa có dấu begin)."""
    begins = [i for i, l in enumerate(lines) if l == "discovery begin"]
    after = lines[begins[-1]:] if begins else lines
    return any(l.startswith("discovery ") for l in after) and any(l.startswith("ready=") for l in after)


def run_live(args, base):
    out_lines = []
    link = Link(args.port, base + "_raw.log", base + ".log")

    def out(text):
        out_lines.append(text)
        link.note("# " + text)

    result = {"port": args.port, "baud": BAUD, "discovery": None, "runs": [], "aborted": None}
    try:
        try:
            link.open()
        except link.serial_mod.SerialException as e:
            link.note(f"# không mở được {args.port}: {e}")
            result["aborted"] = f"không mở được cổng: {e}"
            return result, 2, out_lines
        link.note(f"# port={args.port} baud={BAUD} keys={args.keys if args.confirm_lifted else '(chỉ discovery)'}")

        since = link.send("d")
        if not link.wait(since, discovery_done, args.discovery_timeout):
            out(f"Hết {args.discovery_timeout}s mà không thấy ready= của lượt discovery mới")
        disc_lines = link.lines[since:]
        begins = [i for i, l in enumerate(disc_lines) if l == "discovery begin"]
        d = analyze_discovery(disc_lines[begins[-1]:] if begins else disc_lines)
        result["discovery"] = d
        report_discovery(d, out)
        if d["ready"] != 1:
            result["aborted"] = "discovery không đạt ready=1"
            return result, 1, out_lines
        if not args.confirm_lifted:
            out("Bỏ qua l/r/b: chưa có --confirm-lifted (bánh chưa được xác nhận kê khỏi sàn)")
            result["aborted"] = "chỉ discovery"
            return result, 0, out_lines

        steps = parse_steps(args.keys)
        for key, stop_after in steps:
            if key in CONFIG_KEYS:  # f đảo chiều, < > đổi tốc độ cho các lượt sau; không làm bánh quay
                since = link.send(key)
                ack = CONFIG_KEYS[key]
                if not link.wait(since, lambda ls, a=ack: any(l.startswith(a) for l in ls), 3.0):
                    out(f"Không thấy firmware xác nhận {ack} sau phím {key}")
                    result["aborted"] = f"phím {key} không được xác nhận"
                    return result, 1, out_lines
                continue
            since = link.send(key)
            timeout = args.long_run_timeout if key.isupper() or key in TARGET_KEYS else args.run_timeout
            stop_latency = None
            if stop_after is not None:
                # Gửi s sau stop_after giây kể từ run begin để thử STOP giữa lượt.
                if link.wait(since, lambda ls, k=key: any(l.startswith(f"run begin key={k}") for l in ls), 3.0):
                    begin_at = link.times[next(i for i in range(since, len(link.lines))
                                               if link.lines[i].startswith(f"run begin key={key}"))]
                    link.wait(len(link.lines), lambda ls: False, max(0.0, begin_at + stop_after - time.monotonic()))
                    stop_idx = link.send("s")
                    stop_sent = time.monotonic()
                    if link.wait(stop_idx, lambda ls: any(l.startswith("stop reason=") for l in ls), 2.0):
                        i = next(i for i in range(stop_idx, len(link.lines))
                                 if link.lines[i].startswith("stop reason="))
                        stop_latency = round((link.times[i] - stop_sent) * 1000)
            ok = link.wait(since, lambda ls, k=key: any(l.startswith(f"run end key={k}") for l in ls),
                           timeout)
            runs = split_runs(link.lines[since:])
            r = analyze_run(key, runs[0][1] if runs else [],
                            "console_stop" if stop_after is not None
                            else "target_reached" if key in TARGET_KEYS else "time_limit")
            r["stop_after_s"], r["stop_latency_ms"] = stop_after, stop_latency
            if stop_after is not None:
                out(f"STOP gửi lúc {stop_after}s, firmware báo stop reason sau ~{stop_latency} ms "
                    f"(gồm trễ USB/in log), mẫu cuối t={r.get('run_ms')} ms")
            if not ok:
                r["checks"].insert(0, {"ok": False, "text": f"hết {timeout}s chờ run end"})
                r["pass"] = False
            result["runs"].append(r)
            report_run(r, out)
            if r["no_feedback_both"]:
                out("Mất phản hồi cả hai bánh - dừng thử. Cần kiểm tra:")
                for item in BUS_CHECKLIST:
                    out(f"   - {item}")
                result["aborted"] = f"mất phản hồi cả hai bánh ở lượt {key}"
                break
            if not ok or (r["fault"] and not args.continue_on_fault):
                result["aborted"] = f"dừng sau lượt {key}: {r['fault'] or 'timeout'}"
                out(f"Dừng các lượt còn lại vì {result['aborted']}")
                break
            # Nghỉ giữa các lượt nhưng vẫn đọc: firmware in "idle slot=.." khi vị trí đổi lúc rảnh.
            link.wait(len(link.lines), lambda ls: False, args.gap)
            after_end = link.lines[since:]
            end_idx = next((i for i, l in enumerate(after_end) if l.startswith("run end")), len(after_end))
            idle = [kv(l) for l in after_end[end_idx:] if l.startswith("idle slot=")]
            for slot in (0, 1):
                n = sum(1 for f in idle if f.get("slot") == str(slot))
                moved = max(0, n - 1)  # dòng đầu là mốc
                r["checks"].append({"ok": moved == 0,
                                    "text": f"slot {slot} ({SIDE[slot]}) đứng yên khi rảnh {args.gap:g}s "
                                            f"sau lượt (đổi vị trí {moved} lần)"})
            r["pass"] = all(c["ok"] for c in r["checks"])
            out(f"RUN {key} sau khi rảnh: {'PASS' if r['pass'] else 'FAIL'} "
                + "; ".join(c["text"] for c in r["checks"][-2:]))
        passed = (len(result["runs"]) == sum(k not in CONFIG_KEYS for k, _ in steps)
                  and all(r["pass"] for r in result["runs"]))
        return result, 0 if passed else 1, out_lines
    finally:
        link.close()  # luôn gửi s và giải phóng COM


def run_replay(path):
    with open(path, "rb") as f:
        text = f.read().decode("utf-8", "replace")
    lines = []
    for raw in text.splitlines():
        line = re.sub(r"^\[\s*[\d.]+\]\s?", "", raw.strip("\r")).strip()
        if line and not line.startswith((">>>", "#")):
            lines.append(line)
    out_lines = []
    out = lambda t: (out_lines.append(t), print(t))
    first_run = next((i for i, l in enumerate(lines) if l.startswith("run begin")), len(lines))
    disc = lines[:first_run]
    begins = [i for i, l in enumerate(disc) if l == "discovery begin"]
    d = analyze_discovery(disc[begins[-1]:] if begins else disc)
    report_discovery(d, out)
    result = {"replay": path, "discovery": d, "runs": []}
    for key, run_lines in split_runs(lines):
        stopped = any(l.startswith("stop reason=console_stop") for l in run_lines)
        r = analyze_run(key, run_lines, "console_stop" if stopped
                        else "target_reached" if key in TARGET_KEYS else "time_limit")
        result["runs"].append(r)
        report_run(r, out)
    ok = d["ready"] == 1 and result["runs"] and all(r["pass"] for r in result["runs"])
    return result, 0 if ok else 1, out_lines


def main():
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="cổng COM của USB-UART, ví dụ COM12")
    ap.add_argument("--confirm-lifted", action="store_true",
                    help="xác nhận hai bánh đã kê khỏi sàn và có cách ngắt nguồn; thiếu cờ này chỉ chạy discovery")
    ap.add_argument("--keys", default="lrb", help="các lượt chạy, mặc định lrb")
    ap.add_argument("--discovery-timeout", type=float, default=15.0)
    ap.add_argument("--run-timeout", type=float, default=8.0)
    ap.add_argument("--long-run-timeout", type=float, default=16.0, help="cho lượt L/R/B 10 s")
    ap.add_argument("--gap", type=float, default=1.0, help="nghỉ giữa các lượt (giây)")
    ap.add_argument("--continue-on-fault", action="store_true",
                    help="chạy tiếp lượt sau khi một lượt báo fault (firmware đã STOP); dùng cho chẩn đoán")
    ap.add_argument("--replay", metavar="LOG", help="phân tích lại log đã lưu, không mở cổng")
    args = ap.parse_args()

    if args.replay:
        result, code, _ = run_replay(args.replay)
        print("KẾT LUẬN:", "PASS" if code == 0 else "FAIL")
        sys.exit(code)
    if not args.port:
        ap.error("cần --port (hoặc --replay)")
    try:
        steps = parse_steps(args.keys)
    except ValueError:
        ap.error("--keys dạng 'lrb' hoặc 'R@5,L@5,B@5' (gửi s sau N giây)")
    if not any(k not in CONFIG_KEYS for k, _ in steps) or {k for k, _ in steps} - set(ACTIVE_BY_KEY) - set(CONFIG_KEYS):
        ap.error("--keys chỉ gồm l, r, b, L, R, B, f, <, >; thêm @N để gửi s sau N giây, ví dụ R@5,L@5,B@5")

    os.makedirs(os.path.join(ROOT, "logs"), exist_ok=True)
    base = os.path.join(ROOT, "logs", time.strftime("wheel_test_%Y%m%d_%H%M%S"))
    result, code, out_lines = run_live(args, base)
    verdict = {0: "PASS", 1: "FAIL", 2: "LỖI CỔNG"}[code]
    if result.get("aborted") == "chỉ discovery" and code == 0:
        verdict = "DISCOVERY PASS (chưa chạy bánh)"
    result["verdict"] = verdict
    with open(base + ".json", "w", encoding="utf-8") as f:
        json.dump(result, f, ensure_ascii=False, indent=2)
    with open(base + ".log", "a", encoding="utf-8") as f:
        f.write(f"# KẾT LUẬN: {verdict}\n")
    print(f"KẾT LUẬN: {verdict}")
    print(f"log: {base}.log\nraw: {base}_raw.log\njson: {base}.json")
    sys.exit(code)


if __name__ == "__main__":
    main()
