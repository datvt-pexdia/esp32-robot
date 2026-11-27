"""Thí nghiệm có hệ thống để hiểu cách cảm biến IR MAX hoạt động (robot cố định, mục tiêu cố định).

Các thí nghiệm (chọn bằng --exp, nhiều cái cách nhau dấu phẩy):
  decay    Gửi một byte (xHH) rồi theo dõi DD trong --watch giây: tác dụng tạm thời hay giữ lâu?
  stream   Đọc liên tục bằng chính byte đó (cHH) trong --watch giây: byte trả về số analog hay cố định?
  pairs    Gửi byte A rồi byte B, đọc DD: tác dụng cộng dồn / ghi đè?
  repeat   Gửi cùng một byte nhiều lần với khoảng nghỉ: kết quả có lặp lại không?

  python tools/ir_explore.py --port COM12 --label toi20 --exp decay --bytes E0,E5,EA,EF --watch 8
  python tools/ir_explore.py --port COM12 --label toi20 --exp stream --bytes E0,E8,EF,D9,DA,DB,A0,B0,F0,F8,FA,FB
  python tools/ir_explore.py --port COM12 --label toi20 --exp pairs --bytes EF,E0
  python tools/ir_explore.py --port COM12 --label toi20 --exp repeat --bytes E5 --times 5

Kết quả: logs/explore_<label>_<exp>_<thời gian>.jsonl (+ _raw.log). Mỗi dòng có chuỗi thời gian (t_ms, rx).
"""
import argparse
import json
import os
import re
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LOGS = os.path.join(ROOT, "logs")
READ = re.compile(r"ir t_ms=(\d+) .*?cmd=([0-9A-F]{2}) rx=([0-9A-F]{2})")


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

    def reads(self, seconds, cmd=None):
        out = []
        for line in self.lines_for(seconds):
            m = READ.search(line)
            if m and (cmd is None or m.group(2) == cmd):
                out.append((int(m.group(1)), m.group(3)))
        return out

    def send_x(self, b):
        self.send(f"x{b}")
        for line in self.lines_for(0.8):
            if line.startswith("send cmd="):
                return line.split("rx=", 1)[1].split()
        return []


def hist(series):
    h = {}
    for _, v in series:
        h[v] = h.get(v, 0) + 1
    return dict(sorted(h.items(), key=lambda kv: -kv[1]))


def windows(series, step_ms=1000):
    """Phân bố theo từng cửa sổ 1 s, để thấy tác dụng thay đổi theo thời gian."""
    if not series:
        return []
    t0, out, cur, start = series[0][0], [], {}, series[0][0]
    for t, v in series:
        if t - start >= step_ms:
            out.append({"t_s": round((start - t0) / 1000), "dd": dict(sorted(cur.items(), key=lambda kv: -kv[1])[:4])})
            cur, start = {}, t
        cur[v] = cur.get(v, 0) + 1
    out.append({"t_s": round((start - t0) / 1000), "dd": dict(sorted(cur.items(), key=lambda kv: -kv[1])[:4])})
    return out


def nibble_stats(series):
    vals = [int(v, 16) for _, v in series]
    if not vals:
        return {}
    import statistics
    return {"n": len(vals), "min": f"{min(vals):02X}", "max": f"{max(vals):02X}",
            "median": f"{int(statistics.median(vals)):02X}", "distinct": len(set(vals)),
            "left": sorted({v >> 4 for v in vals}), "right": sorted({v & 15 for v in vals})}


def main():
    sys.stdout.reconfigure(encoding="utf-8", errors="replace", line_buffering=True)
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", required=True)
    ap.add_argument("--label", required=True)
    ap.add_argument("--exp", required=True)
    ap.add_argument("--bytes", required=True, help="danh sách hex, ví dụ E0,E5,EF")
    ap.add_argument("--watch", type=float, default=6.0)
    ap.add_argument("--times", type=int, default=3)
    ap.add_argument("--rest", type=float, default=3.0, help="giây nghỉ (chỉ đọc DD) giữa các lần")
    ap.add_argument("--probe", default="A0,B0,DB,F0,F8,FA,C0", help="latch: các lệnh Q dùng để hỏi sau P")
    args = ap.parse_args()
    bytes_ = [b.strip().upper() for b in args.bytes.split(",") if b.strip()]

    import serial
    os.makedirs(LOGS, exist_ok=True)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    base = os.path.join(LOGS, f"explore_{args.label}_{args.exp.replace(',', '+')}_{stamp}")
    ser = serial.Serial()
    ser.port, ser.baudrate, ser.timeout = args.port, 115200, 0.05
    ser.dtr = ser.rts = False
    ser.open()
    try:
        with open(base + "_raw.log", "wb") as raw, open(base + ".jsonl", "w", encoding="utf-8") as out:
            port = Port(ser, raw)
            ser.reset_input_buffer()
            port.send("c00")  # đọc bằng DD
            port.lines_for(0.3)

            def record(obj):
                out.write(json.dumps(obj, ensure_ascii=False) + "\n")
                out.flush()

            nen = port.reads(2.0, "DD")
            print(f"[nền] DD {hist(nen)}")
            record({"exp": "baseline", "dd": hist(nen)})
            for exp in args.exp.split(","):
                if exp == "decay":
                    for b in bytes_:
                        reply = port.send_x(b)
                        s = port.reads(args.watch, "DD")
                        w = windows(s)
                        print(f"[decay {b}] trả {' '.join(reply)} | DD theo giây: "
                              + " | ".join(f"{x['t_s']}s {','.join(f'{k}:{v}' for k, v in x['dd'].items())}" for x in w))
                        record({"exp": "decay", "cmd": b, "reply": reply, "windows": w, "series": s})
                elif exp == "stream":
                    for b in bytes_:
                        port.send(f"c{b}")
                        port.lines_for(0.3)
                        s = port.reads(args.watch, b)
                        st = nibble_stats(s)
                        print(f"[stream {b}] {st} | hay gặp {list(hist(s).items())[:5]}")
                        record({"exp": "stream", "cmd": b, "stats": st, "hist": hist(s), "series": s})
                        port.send("c00")
                        after = port.reads(args.rest, "DD")
                        print(f"           DD sau đó: {hist(after)}")
                        record({"exp": "stream_after", "cmd": b, "dd": hist(after)})
                elif exp == "pairs":
                    for i in range(0, len(bytes_) - 1, 2):
                        a, b = bytes_[i], bytes_[i + 1]
                        ra = port.send_x(a)
                        sa = port.reads(1.5, "DD")
                        rb = port.send_x(b)
                        sb = port.reads(args.watch, "DD")
                        print(f"[pair {a}->{b}] sau {a}: {hist(sa)} | sau {b}: {hist(sb)}")
                        record({"exp": "pairs", "a": a, "b": b, "reply_a": ra, "dd_a": hist(sa),
                                "reply_b": rb, "dd_b": hist(sb)})
                elif exp == "repeat":
                    for b in bytes_:
                        for k in range(args.times):
                            reply = port.send_x(b)
                            s = port.reads(1.5, "DD")
                            print(f"[repeat {b} #{k + 1}] trả {' '.join(reply)} | DD {hist(s)}")
                            record({"exp": "repeat", "cmd": b, "k": k, "reply": reply, "dd": hist(s)})
                            rest = port.reads(args.rest, "DD")
                            record({"exp": "repeat_rest", "cmd": b, "k": k, "dd": hist(rest)})
                elif exp == "reinit":
                    # DF (khởi động theo diễn đàn) và FD (có vẻ là reset) có đổi số analog / DD không?
                    def snap(tag):
                        res = {}
                        for b in bytes_:
                            port.send(f"c{b}")
                            port.lines_for(0.3)
                            s = port.reads(2.0, b)
                            res[b] = nibble_stats(s)
                        port.send("c00")
                        port.lines_for(0.3)
                        dd = hist(port.reads(2.0, "DD"))
                        print(f"[reinit {tag}] " + " ".join(f"{b}:{v.get('median', '-')}({v.get('min', '-')}-{v.get('max', '-')})"
                                                           for b, v in res.items()) + f" | DD {dd}")
                        record({"exp": "reinit", "tag": tag, "stream": res, "dd": dd})

                    snap("truoc")
                    port.send_x("DF")
                    snap("sau DF x10")
                    port.send_x("FD")
                    port.send("d")
                    port.lines_for(4.0)  # discovery khoảng 3 s
                    snap("sau FD + do lai")
                    port.send("1")  # chế độ forum: DF x5 rồi DD
                    port.lines_for(1.0)
                    snap("sau che do forum (DF x5)")
                elif exp == "latch":
                    # Lệnh P (đọc liên tục) rồi lệnh Q (10 frame): Q trả giá trị P vừa đo (chốt) hay giá trị riêng?
                    probes = [q.strip().upper() for q in args.probe.split(",") if q.strip()]
                    for p in bytes_:
                        for q in probes:
                            port.send(f"c{p}")
                            p_reads = port.reads(1.2, p)
                            if not p_reads:  # module mất ID (tự reset): dò lại, ghi nhận, thử lại
                                print(f"[latch {p}->{q}] mất trả lời, dò lại")
                                record({"exp": "latch_lost", "p": p, "q": q, "time": time.strftime("%H:%M:%S")})
                                port.send("d")
                                port.lines_for(4.0)
                                port.send(f"c{p}")
                                p_reads = port.reads(1.2, p)
                            reply = port.send_x(q)
                            p_last = [v for _, v in p_reads[-3:]]
                            same = bool(reply) and reply[0] in p_last
                            print(f"[latch {p}->{q}] {p} cuối: {' '.join(p_last)} | {q} trả: {' '.join(reply)}"
                                  + ("  <= giống P" if same else ""))
                            record({"exp": "latch", "p": p, "q": q, "p_last": p_last, "q_reply": reply})
                    port.send("c00")
                    port.lines_for(0.3)
                else:
                    print(f"không biết thí nghiệm {exp}")
            port.send("c00")
            port.lines_for(0.2)
    finally:
        ser.close()
    print(f"kết quả: {base}.jsonl")


if __name__ == "__main__":
    main()
