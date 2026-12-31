"""GUI 창: 카메라, 지도, 대화, 출발/긴급 정지. 화면은 http://localhost:8003"""
import base64
import glob
import html
import json
import math
import os
import re
import shutil
import subprocess
import threading
import time
import webbrowser
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from rclpy.node import Node
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Empty, Int16MultiArray, String

from self_drive.common import LATCHED, LATEST, PORT, listen_json, run, send, send_json
from self_drive.page import PAGE


def make_handler(gui):
    class Handler(BaseHTTPRequestHandler):
        def reply(self, code, body, kind):
            body = body.encode()
            self.send_response(code)
            self.send_header("Content-Type", kind + "; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            try:
                if self.path == "/":
                    self.reply(200, PAGE, "text/html")
                elif self.path.startswith("/state?"):
                    q = [int(n) for n in re.findall(r"=(-?\d+)", self.path)]
                    if len(q) != 3:
                        return self.reply(400, "잘못된 요청", "text/plain")
                    self.reply(200, json.dumps(gui.snapshot(max(q[0], 0), q[1], q[2])), "application/json")
                elif self.path == "/past":       # 최근 주행 장면 모아 보기
                    self.reply(200, "<meta charset=utf-8><style>div{display:inline-block;width:320px;font:11px sans-serif}"
                                    "img{width:320px}</style>" + "".join(
                                        "<div><img src='data:image/jpeg;base64,%s'><br>%s</div>" % (
                                            base64.b64encode(j).decode(), html.escape(t)) for j, t in list(gui.past)),
                               "text/html")
                elif self.path == "/stream":
                    self.stream()
                else:
                    self.reply(404, "없는 주소", "text/plain")
            except (BrokenPipeError, ConnectionResetError):
                pass
            except ValueError as e:
                self.reply(503, str(e), "text/plain")

        def stream(self):
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=f")
            self.end_headers()
            no = 0
            while not gui.quit.is_set():
                with gui.cond:
                    gui.cond.wait_for(lambda: gui.jpeg_no != no, 1)
                    if gui.jpeg_no == no:
                        continue
                    jpeg, no = gui.jpeg, gui.jpeg_no
                self.wfile.write(b"--f\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(jpeg)
                                 + jpeg + b"\r\n")

        def do_POST(self):
            if self.path != "/cmd" or self.headers.get("X-Mission") != "1":
                return self.reply(403, "거부됨", "text/plain")
            try:
                size = min(int(self.headers.get("Content-Length", 0)), 4000)
                self.reply(200, self.act(json.loads(self.rfile.read(size))) or "ok", "text/plain")
            except (ValueError, KeyError, TypeError, AttributeError) as e:
                self.reply(400, "잘못된 값: %s" % e, "text/plain")

        def act(self, d):
            if d["a"] == "say":
                send(gui.text_pub, String(data=str(d["t"])))
            else:
                send_json(gui.command_pub, d)

        def log_message(self, *args):
            pass

    return Handler


def open_gui(ctrl):
    """GUI 창 띄우기. 원격 데스크탑 터미널이면 그 화면에, VS Code 터미널이면 PC 브라우저에 뜸.
    화면이 실제로 연결될 때까지 확인하고, 안 뜨면 다른 브라우저로 다시 시도"""
    url = "http://localhost:%d" % PORT
    env = dict(os.environ)

    def opened(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end and not ctrl.quit.is_set():
            if ctrl.page:
                return True
            time.sleep(0.2)
        return bool(ctrl.page)

    try:
        if not env.get("DISPLAY") and env.get("BROWSER"):
            if webbrowser.open(url) and opened(15):
                return
        if not env.get("DISPLAY"):           # 원격 데스크탑(xrdp) 화면 번호 찾기
            found = [p for p in glob.glob("/tmp/.X11-unix/X[0-9]*") if os.stat(p).st_uid == os.getuid()]
            if found:
                env["DISPLAY"] = ":" + os.path.basename(max(found, key=os.path.getmtime))[1:]
        if env.get("DISPLAY"):
            for name in ("chromium-browser", "chromium", "google-chrome", "firefox",
                         "epiphany-browser", "epiphany", "xdg-open"):
                if ctrl.quit.is_set() or not shutil.which(name):
                    continue
                chrome = "chrom" in name
                args = ["--app=" + url, "--window-size=1300,1000"] if chrome else [url]
                print("GUI 창을 여는 중: %s" % name)
                p = subprocess.Popen([name] + args, env=env, stdout=subprocess.DEVNULL,
                                     stderr=subprocess.DEVNULL, start_new_session=True)
                end = time.monotonic() + 25      # 처음 켤 때는 오래 걸릴 수 있음
                while time.monotonic() < end:
                    if opened(1):
                        print("GUI 창이 열렸습니다")
                        return
                    if ctrl.quit.is_set() or p.poll() not in (None, 0):
                        break
                print("%s 로는 열리지 않았습니다" % name)
    except Exception as e:
        print("GUI 창을 띄우지 못함:", repr(e))
    if not ctrl.quit.is_set():
        print("GUI 창을 자동으로 띄울 수 없습니다. 젯슨에 브라우저가 있는지 확인하거나 %s 를 직접 여세요." % url)


class GuiNode(Node):
    def __init__(self):
        super().__init__("gui_node")
        self.quit, self.page = threading.Event(), 0.0
        self.lock, self.cond = threading.Lock(), threading.Condition()
        self.jpeg, self.jpeg_no = None, 0
        self.past, self.past_time, self.busy_time = deque(maxlen=150), 0.0, 0.0   # 최근 주행 장면 (문제 확인용)
        self.state, self.state_time = None, 0.0
        self.path, self.log = [[0.0, 0.0]], []
        self.server = ThreadingHTTPServer(("127.0.0.1", PORT), make_handler(self))
        self.server.daemon_threads = True
        self.text_pub = self.create_publisher(String, "/user_text", 10)
        self.command_pub = self.create_publisher(String, "/command", 10)
        self.alive_pub = self.create_publisher(Empty, "/gui/alive", LATEST)
        listen_json(self, "/mission/state", self.state_callback, LATEST)
        listen_json(self, "/chat", self.chat_callback, LATCHED)
        self.power = []
        self.create_subscription(Int16MultiArray, "/motor/power", lambda m: setattr(self, "power", list(m.data)), LATEST)
        self.create_subscription(CompressedImage, "/lane/debug_image/compressed", self.image_callback, LATEST)
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        self.get_logger().info("화면 주소: http://localhost:%d" % PORT)
        if self.declare_parameter("open_window", True).value:
            threading.Thread(target=open_gui, args=(self,), daemon=True).start()

    def state_callback(self, d):
        with self.lock:
            if self.state is None or d["path_id"] != self.state["path_id"]:
                self.path = [[0.0, 0.0]]
            elif math.hypot(d["x"] - self.path[-1][0], d["y"] - self.path[-1][1]) > 1:
                self.path.append([d["x"], d["y"]])
            self.state, self.state_time = d, time.monotonic()
            if d["busy"]:
                self.busy_time = self.state_time

    def chat_callback(self, d):
        with self.lock:
            self.log.append([(self.log[-1][0] if self.log else 0) + 1] + d)
            self.log = self.log[-80:]

    def image_callback(self, msg):
        with self.cond:
            self.jpeg, self.jpeg_no = bytes(msg.data), self.jpeg_no + 1
            self.cond.notify_all()
        now = time.monotonic()
        if now - self.busy_time < 1.5 and now - self.past_time > 0.2 and self.state:
            self.past_time = now
            s = self.state
            self.past.append((self.jpeg, "%s %s | %s | %s 힘%s 중앙에서 %s | x%.0f y%.0f h%.0f | %s" % (
                time.strftime("%H:%M:%S"), s["state"] + (" 직선" if s.get("straight") else ""), s["source"], s["wheels"], self.power, s["offset"], s["x"], s["y"], s["h"], s["message"])))

    def snapshot(self, since_path, path_id, since_log):
        self.page = time.monotonic()
        send(self.alive_pub, Empty())
        with self.lock:
            if self.state is None:
                raise ValueError("mission_node 를 기다리는 중")
            d = dict(self.state)
            if time.monotonic() - self.state_time > 1:
                d["state"] = "mission_node 응답 없음"
            start = since_path if path_id == d["path_id"] else 0
            d.update(path_from=start, path=self.path[start:], log=[m for m in self.log if m[0] > since_log])
        return d

    def close(self):
        self.quit.set()
        self.server.shutdown()


def main(args=None):
    run(GuiNode, args)
