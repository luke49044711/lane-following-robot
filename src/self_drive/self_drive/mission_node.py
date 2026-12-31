"""모든 정보를 모아 어떻게 움직일지 판단하고 /wheel_cmd 를 보냄"""
import re
import time

from rclpy.node import Node
from std_msgs.msg import Empty, Float64MultiArray, Int16MultiArray, Int32, String

from self_drive.common import (H, LATCHED, LATEST, LIMITS, cfg, clamp, listen_json, load, places, run, save, send,
                               send_json)
from self_drive.controller import Controller
from self_drive.language import LABEL


class Eyes:
    """/lane/state, /detections, /tag 의 최근 값"""

    def __init__(self, reset):
        self.lane, self.reset = self, reset
        self.data = {"angle": None, "rate": 0.0, "source": "선 없음", "cross": None, "cross_n": 0, "tee": None}
        self.time = self.sign_time = self.tag_time = 0.0
        self.sign, self.tag = {"sign": 0.0, "n": 0}, {"tag": None, "n": 0}

    ref = property(None, lambda self, value: self.reset())

    @property
    def out(self):
        now = time.monotonic()
        sign = self.sign if now - self.sign_time < 0.5 else {"sign": 0.0, "n": 0}
        tag = self.tag if now - self.tag_time < 0.5 else {"tag": None, "n": 0}
        return dict(self.data, points=len(self.data.get("ground") or []), stamp=self.time, sign_y=(sign["box"][1] + sign["box"][3]) / H if sign.get("box") else 0.0,
                    sign=sign["sign"], sign_n=sign["n"], tag=tag["tag"], tag_n=tag["n"])


class Body:
    """/pose 의 최근 값과 바퀴 명령"""

    def __init__(self, node):
        self.x = self.y = self.heading = self.moved = self.spin = 0.0
        self.imu, self.id, self.time = None, 0, 0.0
        self.sent, self.pair = (0, 0), self
        self.wheel_pub = node.create_publisher(Int16MultiArray, "/wheel_cmd", LATEST)
        self.reset_pub = node.create_publisher(Int32, "/odom/reset", 10)

    def update(self):
        pass                                 # 위치는 odom_node 가 계산

    def take(self, msg):
        x, y, heading, moved, spin, imu, number = msg.data
        self.time = time.monotonic()
        if int(number) == self.id:
            self.x, self.y, self.heading, self.moved, self.spin = x, y, heading, moved, spin
            self.imu = True if imu else None
        else:
            self.reset_pub.publish(Int32(data=self.id))

    def drive(self, left, right):
        self.sent = tuple(int(round(clamp(v, -100, 100))) for v in (left, right))
        send(self.wheel_pub, Int16MultiArray(data=list(self.sent)))

    def stop(self):
        self.drive(0, 0)


class Mission(Controller):
    def __init__(self, eyes, body, node):
        self.node, self.stop_time = node, 0.0
        super().__init__(eyes, body)

    def say(self, text, who="로봇"):
        super().say(text, who)
        self.node.chat(who, text)

    def stop(self, why="정지했습니다"):
        self.stop_time = time.time()
        super().stop(why)

    def reset_map(self):
        with self.lock:
            super().reset_map()
            self.robot.id += 1
            self.robot.reset_pub.publish(Int32(data=self.robot.id))

    def decide(self, now):
        if self.busy() and now - self.robot.time > 0.5:
            self.stop("모터나 위치 노드의 응답이 없어 정지했습니다")
        return super().decide(now)

    def state(self):
        with self.lock:
            page = self.page
            data = self.snapshot(len(self.path), self.path_id, self.log_no)
            data["straight"] = self.pursuit.is_straight
            self.page = page                 # 화면 연결 여부는 /gui/alive 로만 확인
        for k in ("path", "path_from", "log"):
            del data[k]
        return data


class MissionNode(Node):
    def __init__(self):
        super().__init__("mission_node")
        load()
        cfg["use_tags"] = bool(self.declare_parameter("use_tags", False).value)
        self.chat_pub = self.create_publisher(String, "/chat", LATCHED)
        self.settings_pub = self.create_publisher(String, "/settings", LATCHED)
        self.state_pub = self.create_publisher(String, "/mission/state", LATEST)
        self.lane_reset_pub = self.create_publisher(String, "/lane/reset", 10)
        self.color_pub = self.create_publisher(String, "/lane/color", 10)
        self.eyes = Eyes(lambda: self.lane_reset_pub.publish(String(data="ref")))
        self.body = Body(self)
        self.ctrl = Mission(self.eyes, self.body, self)
        listen_json(self, "/lane/state", self.lane_callback, LATEST)
        listen_json(self, "/detections", self.sign_callback, LATEST)
        listen_json(self, "/tag", self.tag_callback, LATEST)
        listen_json(self, "/command", self.command_callback)
        listen_json(self, "/lane/color_result", self.color_callback)
        self.create_subscription(Float64MultiArray, "/pose", self.body.take, LATEST)
        self.create_subscription(Empty, "/gui/alive", self.alive_callback, LATEST)
        self.create_timer(0.1, lambda: send_json(self.state_pub, self.ctrl.state()))
        self.share()
        self.ctrl.thread.start()

    def share(self):
        save()
        send_json(self.settings_pub, {k: v for k, v in cfg.items() if k not in ("half", "thin")})

    def chat(self, who, text):
        self.get_logger().info("[%s] %s" % (who, text))
        send_json(self.chat_pub, [who, text, time.strftime("%H:%M:%S")])

    def lane_callback(self, d):
        self.eyes.data, self.eyes.time = d, time.monotonic()
        taken = time.monotonic() - max(0.0, time.time() - d["t"])     # 사진을 찍은 시각
        with self.ctrl.lock:
            self.ctrl.see(taken, d)

    def sign_callback(self, d):
        self.eyes.sign, self.eyes.sign_time = d, time.monotonic()

    def tag_callback(self, d):
        self.eyes.tag, self.eyes.tag_time = d, time.monotonic()

    def alive_callback(self, msg):
        self.ctrl.page = time.monotonic()

    def color_callback(self, d):
        if d["low"]:
            cfg["color_low"], cfg["color_high"] = d["low"], d["high"]
            self.share()
        self.ctrl.say(d["text"])

    def command_callback(self, d):
        try:
            error = self.act(d)
        except (KeyError, ValueError, TypeError, AttributeError) as e:
            error = "잘못된 명령: %r" % e
        if error:
            self.ctrl.say(error)

    def act(self, d):
        c, a = self.ctrl, d["a"]
        if a == "stop":
            c.stop()
        elif a == "go":
            c.go()
        elif a == "start_line":
            c.at_start()
        elif a == "status":
            c.say(c.status())
        elif a == "speed_step":
            c.change_speed(float(d["v"]))
            self.share()
        elif a == "way":
            c.set_way("left" if d["v"] == "left" else "right")
        elif a == "steps":
            self.steps(d["steps"], float(d["asked"]))
        elif a == "set":
            low, high = LIMITS[d["k"]]
            value = float(d["v"])
            if not low <= value <= high:
                return "%g ~ %g 사이로 입력하세요" % (low, high)
            cfg[d["k"]] = value
            self.share()
        elif c.busy():
            return "정지한 뒤에 바꾸세요"
        elif a == "color":
            send_json(self.color_pub, {"x": int(d["x"]), "y": int(d["y"])})
        elif a == "place":
            name = re.sub(r"[^가-힣A-Za-z0-9]", "", str(d["v"]))[:10]
            other = {"place_left": "place_right", "place_right": "place_left"}[d["k"]]
            if not name:
                return "목적지 이름을 입력하세요"
            if name in cfg[other] or cfg[other] in name:
                return "두 목적지의 이름이 서로 겹칩니다"
            cfg[d["k"]] = name
            self.share()
        elif a == "toggle":
            k = d["k"]
            if k == "map":
                c.reset_map()
            elif k == "half":
                self.lane_reset_pub.publish(String(data="learn"))
            elif k == "tag100":
                cfg[k] = "right" if cfg[k] == "left" else "left"
            elif k in ("steer", "forward"):
                cfg[k] = -cfg[k]
            self.share()

    def steps(self, steps, asked):
        """llm_node 가 해석한 동작 실행. asked: 사람이 말한 시각"""
        c = self.ctrl
        with c.lock:
            if asked < c.stop_time:
                c.say("그 사이 정지해서 명령을 취소했습니다", "Qwen")
                return
            c.say(" → ".join(LABEL[n] % v if "%" in LABEL[n].replace("%%", "") else LABEL[n]
                             for n, v in steps), "Qwen")
            moves = []
            for name, value in steps:
                if name == "where":
                    c.say(c.where())
                elif name == "status":
                    c.say(c.status())
                elif name in ("slower", "faster"):
                    c.change_speed(-10 if name == "slower" else 10)
                    self.share()
                elif name == "speed":
                    cfg["speed"] = clamp(float(value), 10, 100)
                    self.share()
                elif name in ("next_left", "next_right"):
                    c.set_way(name[5:])
                elif name == "goto":
                    if value not in places() or not c.set_goal(value):
                        return
                    moves.append(("follow", 0))
                elif name == "follow":
                    moves.append(("follow", 0))
                elif name == "wait":
                    moves.append(("wait", value))
                else:
                    sign = -1 if name in ("backward", "turn_left") else 1
                    moves.append(("turn" if name.startswith("turn") else "move", sign * value))
            if moves and not (moves == [("follow", 0)] and c.mode == "follow"):
                c.run_steps(moves, c.token)

    def close(self):
        self.ctrl.quit.set()
        if self.ctrl.thread.ident:
            self.ctrl.thread.join(2)


def main(args=None):
    run(MissionNode, args)
