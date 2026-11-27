"""Monitor không tương tác cho bench MAX wheels (thay idf.py monitor khi chạy tự động).

Mở cổng USB-UART, tùy chọn reset board, gửi phím theo lịch, ghi log có mốc thời gian
và giải mã Backtrace bằng addr2line từ build/max_wheels_phase1.elf.

Ví dụ:
  python scripts/bench.py --list
  python scripts/bench.py --reset --until "ready=\\d" --seconds 15
  python scripts/bench.py --send 1:d --send 6:s --seconds 8
  python scripts/bench.py --allow-motion --send 0.5:l --seconds 4   # bánh QUAY - chỉ khi đã kê bánh

Các phím l/r/b làm motor quay nên bị chặn nếu không có --allow-motion.
"""
import argparse
import glob
import os
import re
import shutil
import subprocess
import sys
import time

import serial
import serial.tools.list_ports

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ELF = os.path.join(ROOT, "build", "max_wheels_phase1.elf")
MOTION_KEYS = set("lrb")
VALID_KEYS = set("lrbsdv")  # v: bật/tắt in mọi lần đọc ở firmware max-ir-test
# VID của Espressif, CP210x, CH34x, FTDI, PL2303
USB_UART_VIDS = {0x303A, 0x10C4, 0x1A86, 0x0403, 0x067B}


def find_port():
    ports = [p for p in serial.tools.list_ports.comports() if p.vid in USB_UART_VIDS]
    if len(ports) == 1:
        return ports[0].device
    if not ports:
        sys.exit("Không thấy board USB-UART. Cổng hiện có: "
                 + ", ".join(f"{p.device} ({p.description})" for p in serial.tools.list_ports.comports()))
    sys.exit("Có nhiều cổng, chọn bằng --port: " + ", ".join(f"{p.device} ({p.description})" for p in ports))


def find_addr2line():
    tool = shutil.which("xtensa-esp32s3-elf-addr2line")
    if tool:
        return tool
    hits = glob.glob(r"D:\.espressif\tools\xtensa-esp-elf\*\xtensa-esp-elf\bin\xtensa-esp32s3-elf-addr2line.exe")
    return hits[-1] if hits else None


def decode_backtrace(line, addr2line):
    addrs = re.findall(r"(0x[0-9a-fA-F]{8}):0x[0-9a-fA-F]{8}", line)
    if not addrs or not addr2line or not os.path.exists(ELF):
        return []
    out = subprocess.run([addr2line, "-pfiaC", "-e", ELF, *addrs], capture_output=True, text=True)
    return ["    -> " + l for l in out.stdout.splitlines() if l.strip()]


def parse_steps(items, allow_motion):
    steps = []
    for item in items:
        t, _, keys = item.partition(":")
        if not keys or set(keys) - VALID_KEYS:
            sys.exit(f"--send sai '{item}', dạng đúng: GIÂY:PHÍM với phím trong {''.join(sorted(VALID_KEYS))}")
        if set(keys) & MOTION_KEYS and not allow_motion:
            sys.exit(f"'{item}' làm bánh quay. Kê bánh khỏi sàn, sẵn sàng ngắt nguồn, rồi thêm --allow-motion.")
        steps.append((float(t), keys))
    return sorted(steps)


def main():
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")  # console Windows mặc định cp1252
    ap =argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--list", action="store_true", help="liệt kê cổng COM rồi thoát")
    ap.add_argument("--reset", action="store_true", help="reset board qua RTS/DTR trước khi đọc")
    ap.add_argument("--send", action="append", default=[], metavar="GIÂY:PHÍM")
    ap.add_argument("--seconds", type=float, default=10.0, help="tổng thời gian đọc")
    ap.add_argument("--until", help="regex: dừng sớm khi gặp (sau khi đã gửi hết lịch)")
    ap.add_argument("--allow-motion", action="store_true", help="cho phép gửi l/r/b")
    ap.add_argument("--log", default=os.path.join(ROOT, "logs", time.strftime("bench_%Y%m%d_%H%M%S.log")))
    args = ap.parse_args()

    if args.list:
        for p in serial.tools.list_ports.comports():
            vid = f"{p.vid:04X}" if p.vid else "----"
            print(f"{p.device}\tVID={vid}\t{p.description}")
        return

    steps = parse_steps(args.send, args.allow_motion)
    port = args.port or find_port()
    until = re.compile(args.until) if args.until else None
    addr2line = find_addr2line()
    os.makedirs(os.path.dirname(args.log), exist_ok=True)

    ser = serial.Serial()
    ser.port, ser.baudrate, ser.timeout = port, args.baud, 0.05
    ser.dtr = False  # tránh kéo IO0 xuống (vào chế độ download) khi mở cổng
    ser.rts = False
    ser.open()
    sent_motion = False
    try:
        if args.reset:
            ser.rts = True   # EN thấp
            time.sleep(0.1)
            ser.rts = False  # chạy lại firmware
        start = time.monotonic()
        buf = b""
        with open(args.log, "w", encoding="utf-8") as log:
            def emit(text):
                stamped = f"[{time.monotonic() - start:7.3f}] {text}"
                print(stamped, flush=True)
                log.write(stamped + "\n")

            emit(f"# port={port} baud={args.baud} reset={args.reset} steps={steps}")
            pending = list(steps)
            while time.monotonic() - start < args.seconds:
                now = time.monotonic() - start
                while pending and pending[0][0] <= now:
                    _, keys = pending.pop(0)
                    ser.write(keys.encode())
                    sent_motion |= bool(set(keys) & MOTION_KEYS)
                    emit(f">>> gửi '{keys}'")
                buf += ser.read(4096)
                *lines, buf = buf.split(b"\n")
                for raw in lines:
                    line = raw.decode("utf-8", "replace").rstrip("\r")
                    emit(line)
                    if "Backtrace:" in line:
                        for d in decode_backtrace(line, addr2line):
                            emit(d)
                    if until and not pending and until.search(line):
                        emit("# gặp --until, dừng")
                        return
    finally:
        if sent_motion and ser.is_open:
            ser.write(b"s")  # luôn dừng bánh trước khi đóng cổng
        ser.close()
        print(f"# log: {args.log}")


if __name__ == "__main__":
    main()
