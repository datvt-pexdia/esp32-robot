"""Chạy bài đo chạy thẳng qua server (Wi-Fi), không cần cáp USB.

  python tools/remote_test.py --set "base=0x44 tl=1 tr=0 bal=0 ms=3000" --pairs 3
  python tools/remote_test.py --summary-since 00:53:00

Mỗi cặp = tiến rồi lùi. Dừng cả chuỗi khi một lượt kết thúc bất thường (không phải time_limit, hoặc
không xác nhận dừng) hoặc không thấy "run end" sau 8 s; luôn gửi 's' ở cuối.
"""
import argparse
import json
import re
import sys
import time
import urllib.request

SERVER = "http://localhost:8080"


def post(line):
    urllib.request.urlopen(urllib.request.Request(f"{SERVER}/api/cmd", data=line.encode(), method="POST"), timeout=5).read()


def logs():
    return json.load(urllib.request.urlopen(f"{SERVER}/api/logs", timeout=5))["lines"]


def kv(line):
    return dict(re.findall(r"(\w+)=(\S+)", line))


def wait_run_end(t0, timeout=8.0):
    end = time.time() + timeout
    while time.time() < end:
        time.sleep(0.3)
        for ev in reversed(logs()):
            if ev["rx"] >= t0 and ev["line"].startswith("run end "):
                return kv(ev["line"])
    return None


def show(r):
    tl, tr = map(int, r["travel"].split(","))
    rl, rr = map(float, r["rate"].split(","))
    print(f"  {r['dir']:<8} code={r['final_code']:<6} bal={r['bal']} travel L{tl:3d} R{tr:3d} diff={tl - tr:+3d}  "
          f"rate {rl:5.1f}/{rr:5.1f}  {r['reason']} {r['stop']}")
    return tl, tr


def main():
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--set", default="", help='vd. "base=0x44 tl=1 tr=0 bal=0 ms=3000"')
    ap.add_argument("--pairs", type=int, default=3)
    args = ap.parse_args()
    hb = json.load(urllib.request.urlopen(f"{SERVER}/api/logs", timeout=5))["robot"]
    if time.time() - (hb.get("last_rx") or 0) > 5:
        print("robot không gửi nhịp tim trong 5 s - dừng")
        return 2
    if "ready=1" not in (hb.get("hb") or ""):
        print(f"robot chưa sẵn sàng: {hb.get('hb')}")
        return 2
    if args.set:
        post("set " + args.set)
        time.sleep(0.5)
    diffs, code = [], 0
    last_up = int(kv(hb.get("hb") or "").get("up_s", "0"))
    try:
        for _ in range(args.pairs):
            for k in ("f", "b"):
                t0 = time.time()
                post(k)
                r = wait_run_end(t0)
                if not r:
                    print("  không thấy run end sau 8 s - dừng")
                    return 1
                tl, tr = show(r)
                time.sleep(0.6)
                now_hb = json.load(urllib.request.urlopen(f"{SERVER}/api/logs", timeout=5))["robot"].get("hb") or ""
                up = int(kv(now_hb).get("up_s", "0"))
                if up < last_up:
                    print(f"  ROBOT VỪA KHỞI ĐỘNG LẠI (hb: {now_hb}) - dừng")
                    return 1
                last_up = up
                diffs.append(tl - tr)
                if r["reason"] != "time_limit" or r["stop"] != "ok":
                    print("  lượt bất thường - dừng chuỗi")
                    return 1
                time.sleep(0.8)
    finally:
        post("s")
        if diffs:
            print(f"lệch trung bình (trái - phải) = {sum(diffs) / len(diffs):+.1f} mã/lượt, n={len(diffs)}")
    return code


if __name__ == "__main__":
    sys.exit(main())
