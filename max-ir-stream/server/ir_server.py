"""Server cho robot MAX: dữ liệu IR, log và điều khiển từ xa qua Wi-Fi.

  python server/ir_server.py                     # Wi-Fi: IR UDP 47800, log UDP 47801, lệnh -> robot UDP 47802
  python server/ir_server.py --serial COM12      # qua cáp USB (khi chưa cấu hình Wi-Fi)

Trang web: http://localhost:8080 (cảm biến IR, radar), http://localhost:8080/robot.html (điều khiển + log).
Log của robot ghi vào logs/robot_<thời gian>.log.

Chỉ dùng thư viện chuẩn Python (riêng --serial cần pyserial). Mở trang web từ điện thoại cùng mạng
bằng địa chỉ IP in ra lúc khởi động. Mỗi mẫu được ghi vào logs/ir_stream_<thời gian>.csv.
Windows có thể hỏi quyền tường lửa cho Python lần đầu: chọn cho phép trên mạng riêng (Private).
"""
import argparse
import collections
import csv
import json
import os
import queue
import re
import socket
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HERE = os.path.dirname(os.path.abspath(__file__))
LOGS = os.path.join(os.path.dirname(HERE), "logs")
PROJECTS = os.path.dirname(os.path.dirname(HERE))  # E:\download\MAX_BUDDY_PHASE1_WHEELS

history = collections.deque(maxlen=6000)  # ~14 phút ở ~7 mẫu/s
subscribers = []
lock = threading.Lock()
status = {"source": None, "last_rx": 0.0, "count": 0}
csv_writer = None
csv_file = None
robot = {"addr": None, "last_rx": 0.0}   # IP robot học từ gói log gần nhất
log_lines = collections.deque(maxlen=3000)
log_file = None
serial_port = None                        # cổng serial đang mở (--serial), dùng để gửi lệnh qua USB
CMD_PORT = 47802


def publish_event(event):
    with lock:
        subs = list(subscribers)
    for q in subs:
        try:
            q.put_nowait(event)
        except queue.Full:
            pass


def publish_log(line, source):
    ev = {"type": "log", "line": line, "src": source, "rx": round(time.time(), 3)}
    with lock:
        log_lines.append(ev)
        if log_file:
            log_file.write(f"{time.strftime('%H:%M:%S')} {source} {line}\n")
            log_file.flush()
    publish_event(ev)


def log_loop(port):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("0.0.0.0", port))
    while True:
        data, addr = sock.recvfrom(2048)
        text = data.decode("utf-8", "replace")
        if text.startswith("HB "):
            robot.update(addr=addr[0], last_rx=time.time(), hb=text[3:].strip())
            publish_event({"type": "hb", "line": text[3:].strip(), "src": f"wifi {addr[0]}", "rx": round(time.time(), 3)})
        elif text.startswith("LOG "):
            robot.update(addr=addr[0], last_rx=time.time())
            publish_log(text[4:].rstrip(), f"wifi {addr[0]}")


def send_command(line):
    """Gửi một dòng lệnh tới robot: qua Wi-Fi (IP đã biết, chưa biết thì broadcast) và qua USB nếu đang mở."""
    sent = []
    data = (line.strip() + "\n").encode()
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    target = robot["addr"] or "255.255.255.255"
    sock.sendto(data, (target, CMD_PORT))
    sock.close()
    sent.append(f"wifi {target}")
    if serial_port is not None:
        serial_port.write(data)
        sent.append("serial")
    publish_log(f">>> {line.strip()}  ({', '.join(sent)})", "server")
    return sent


def publish(sample, source):
    sample["rx"] = round(time.time(), 3)
    sample["src"] = source
    with lock:
        history.append(sample)
        status.update(source=source, last_rx=time.time(), count=status["count"] + 1)
        subs = list(subscribers)
        if csv_writer:
            csv_writer.writerow([sample["rx"], source, sample.get("seq"), sample.get("t"), sample.get("dd"),
                                 sample.get("d9"), sample.get("da"), sample.get("err"), sample.get("rssi")])
            if status["count"] % 20 == 0:
                csv_file.flush()
    for q in subs:
        try:
            q.put_nowait(sample)
        except queue.Full:
            pass


def parse(text):
    try:
        s = json.loads(text)
    except ValueError:
        return None
    return s if isinstance(s, dict) and s.get("id") == "max-ir" else None


def udp_loop(port):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("0.0.0.0", port))
    while True:
        data, addr = sock.recvfrom(2048)
        s = parse(data.decode("utf-8", "replace"))
        if s:
            publish(s, f"wifi {addr[0]}")


def serial_loop(port):
    global serial_port
    import serial
    ser = serial.Serial()
    ser.port, ser.baudrate, ser.timeout = port, 115200, 0.2
    ser.dtr = ser.rts = False
    ser.open()
    serial_port = ser
    buf = b""
    while True:
        buf += ser.read(ser.in_waiting or 1)
        *lines, buf = buf.split(b"\n")
        for line in lines:
            line = line.decode("utf-8", "replace").strip()
            if line.startswith("irs "):
                s = parse(line[4:])
                if s:
                    publish(s, f"serial {port}")
            elif line:
                publish_log(line, f"serial {port}")


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def send_body(self, body, ctype):
        self.send_response(200)
        self.send_header("Content-Type", ctype)
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        path = self.path.split("?")[0]
        if path in ("/", "/index.html", "/robot.html"):
            name = "robot.html" if path == "/robot.html" else "index.html"
            with open(os.path.join(HERE, name), "rb") as f:
                self.send_body(f.read(), "text/html; charset=utf-8")
        elif path.startswith("/fw/"):
            # firmware cho OTA: /fw/<thư mục project>/<file>.bin -> E:\...\<project>\build\<file>.bin
            m = re.fullmatch(r"/fw/(max-[a-z0-9-]+)/([a-z0-9_]+\.bin)", path)
            fw = os.path.join(PROJECTS, m.group(1), "build", m.group(2)) if m else None
            if not fw or not os.path.isfile(fw):
                self.send_error(404)
                return
            with open(fw, "rb") as f:
                body = f.read()
            publish_log(f"ota: robot {self.client_address[0]} tải {m.group(1)}/{m.group(2)} ({len(body)} byte)", "server")
            self.send_body(body, "application/octet-stream")
        elif path == "/api/logs":
            with lock:
                body = json.dumps({"lines": list(log_lines)[-400:], "robot": robot}).encode()
            self.send_body(body, "application/json")
        elif path == "/api/recent":
            with lock:
                body = json.dumps({"samples": list(history)[-300:], "status": status}).encode()
            self.send_body(body, "application/json")
        elif path == "/events":
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            q = queue.Queue(maxsize=200)
            with lock:
                subscribers.append(q)
            try:
                while True:
                    try:
                        s = q.get(timeout=2)
                        self.wfile.write(f"data: {json.dumps(s)}\n\n".encode())
                    except queue.Empty:
                        self.wfile.write(b": ping\n\n")
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                pass
            finally:
                with lock:
                    subscribers.remove(q)
        else:
            self.send_error(404)

    def do_POST(self):
        if self.path.split("?")[0] != "/api/cmd":
            self.send_error(404)
            return
        n = int(self.headers.get("Content-Length") or 0)
        line = self.rfile.read(min(n, 512)).decode("utf-8", "replace").strip()
        if not line or "\n" in line:
            self.send_error(400, "one command line")
            return
        sent = send_command(line)
        self.send_body(json.dumps({"sent": sent, "robot": robot}).encode(), "application/json")


def lan_addresses():
    ips = set()
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("10.255.255.255", 1))  # không gửi gì, chỉ để hỏi card mạng mặc định
        ips.add(s.getsockname()[0])
        s.close()
    except OSError:
        pass
    try:
        ips.update(a for a in socket.gethostbyname_ex(socket.gethostname())[2] if not a.startswith("127."))
    except OSError:
        pass
    return sorted(ips)


def main():
    global csv_writer, csv_file
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--http-port", type=int, default=8080)
    ap.add_argument("--udp-port", type=int, default=47800)
    ap.add_argument("--serial", help="đọc qua cổng serial thay vì (hoặc cùng với) Wi-Fi")
    ap.add_argument("--no-udp", action="store_true")
    ap.add_argument("--log-port", type=int, default=47801)
    args = ap.parse_args()
    os.makedirs(LOGS, exist_ok=True)
    csv_path = os.path.join(LOGS, time.strftime("ir_stream_%Y%m%d_%H%M%S.csv"))
    csv_file = open(csv_path, "w", newline="", encoding="utf-8")
    csv_writer = csv.writer(csv_file)
    csv_writer.writerow(["rx_time", "source", "seq", "esp_ms", "dd", "d9_left", "da_right", "err", "rssi"])
    global log_file
    log_file = open(os.path.join(LOGS, time.strftime("robot_%Y%m%d_%H%M%S.log")), "w", encoding="utf-8")
    if not args.no_udp:
        threading.Thread(target=udp_loop, args=(args.udp_port,), daemon=True).start()
        threading.Thread(target=log_loop, args=(args.log_port,), daemon=True).start()
        print(f"nhận UDP: IR cổng {args.udp_port}, log cổng {args.log_port}; lệnh gửi tới robot cổng {CMD_PORT}")
    if args.serial:
        threading.Thread(target=serial_loop, args=(args.serial,), daemon=True).start()
        print(f"đọc serial {args.serial}")
    httpd = ThreadingHTTPServer(("0.0.0.0", args.http_port), Handler)
    httpd.daemon_threads = True
    print(f"giao diện: http://localhost:{args.http_port}   điều khiển: http://localhost:{args.http_port}/robot.html")
    for ip in lan_addresses():
        print(f"           http://{ip}:{args.http_port}   (điện thoại cùng mạng)")
    print(f"ghi log: {csv_path}")
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        csv_file.close()


if __name__ == "__main__":
    main()
