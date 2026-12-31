"""모든 노드가 같이 쓰는 설정과 도우미"""
import glob
import json
import os
import signal
import sys

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

HOME = os.path.expanduser("~")
PORT = 8003
LEFT_PORT, RIGHT_PORT = "A", "B"
SAVE = os.path.join(HOME, "self_drive_settings.json")
LANE_SAVE = os.path.join(HOME, "self_drive_view3.json")   # 배운 차선 폭과 굵기
OLD_SAVES = [os.path.join(HOME, n) for n in ("auto_settings.json", "mission_settings.json")]
W, H = 640, 480
ROWS = [0.97 - 0.05 * n for n in range(13)]
DT = 0.05
PAGE_TIMEOUT = 1.5       # 화면 연결이 끊기면 이 시간(초) 뒤 정지
LOST_TIME = 0.8          # 선을 놓치고 이 시간(초) 뒤 정지

cfg = {
    "tune": 7, "speed": 30, "look": 14, "gain": 100, "width": 25,
    "sign_area": 1.0, "sign_hold": 0, "sign_wait": 2.0, "tee_early": 10, "early": 1.0, "tag_size": 30, "lane_cm": 22,
    "pivot": 45, "wheel": 7.0, "track": 12,
    "steer": 1, "forward": 1,
    "place_left": "학교", "place_right": "집",     # 갈림길 왼쪽 / 오른쪽에 있는 목적지
    "goal_cm": 0,                                  # 갈림길에서 이만큼 가면 도착. 0 이면 길 끝까지
    "use_tags": False, "tag100": "left",           # AR 태그 사용 여부 (지금은 사용 안 함)
    "color_low": [10, 40, 100], "color_high": [42, 255, 255], "half": None, "thin": None,
}
LIMITS = {
    "speed": (0, 100), "look": (6, 40), "gain": (20, 200),
    "width": (5, 100), "sign_area": (0.1, 30), "sign_hold": (0, 30), "sign_wait": (0, 5), "tee_early": (0, 18), "early": (0, 2.5), "tag_size": (15, 300),
    "lane_cm": (8, 80), "pivot": (20, 100), "wheel": (2, 20), "track": (5, 40), "goal_cm": (0, 1000),
}


def clamp(v, low, high):
    return max(low, min(high, v))


def wrap(a):
    return (a + 180) % 360 - 180


def ro(word):
    """조사 '로/으로' 붙이기"""
    last = (ord(word[-1]) - 0xAC00) % 28 if "가" <= word[-1] <= "힣" else 0
    return word + ("로" if last in (0, 8) else "으로")


def places():
    return {cfg["place_left"]: "left", cfg["place_right"]: "right"}


def load():
    old_speed = first = False
    for path in OLD_SAVES + [SAVE, LANE_SAVE]:   # 처음에는 예전 프로그램에서 맞춘 값을 이어받음
        try:
            with open(path) as f:
                data = json.load(f)
        except (OSError, ValueError):
            continue
        cfg.update({k: data[k] for k in cfg if k in data and (path == LANE_SAVE or k not in ("half", "thin"))})
        if "speed" in data:
            old_speed = "look" not in data
            first = data.get("tune") != 7
    if old_speed:                        # 조향 방식을 바꾸면서 예전 속도를 한 번만 20% 줄임
        cfg["speed"] = max(28, round(cfg["speed"] * 0.8))
    if first or not os.path.exists(SAVE):    # 새 버전을 처음 켤 때 한 번만 새 기준값으로 맞춤
        cfg.update(tune=7, sign_hold=0, speed=30, look=14, gain=100, wheel=7.0, lane_cm=22, track=12)
    if not (isinstance(cfg["half"], list) and len(cfg["half"]) == len(ROWS)):
        cfg["half"] = None


def save():
    write(SAVE, {k: v for k, v in cfg.items() if k not in ("half", "thin", "use_tags")})


def write(path, data):
    with open(path + ".tmp", "w") as f:
        json.dump(data, f)
    os.replace(path + ".tmp", path)


def add_path(name):
    """name 으로 시작하는 파일이 있는 폴더를 찾아 import 할 수 있게 함"""
    for pat in ("*", "Desktop/*", "*/*", "Desktop/*/*"):
        for p in glob.glob(os.path.join(HOME, pat)):
            if os.path.basename(p).startswith(name) and os.path.dirname(p) not in sys.path:
                sys.path.append(os.path.dirname(p))


# ----- ROS2 도우미 -----
LATEST = QoSProfile(depth=1)                     # 항상 가장 최근 것 하나만
LATCHED = QoSProfile(depth=60, durability=DurabilityPolicy.TRANSIENT_LOCAL)  # 늦게 켜진 노드도 받음


def send(pub, msg):
    """끄는 중에 보내다 나는 오류는 무시"""
    try:
        pub.publish(msg)
    except Exception:
        if rclpy.ok():
            raise


def send_json(pub, data):
    send(pub, String(data=json.dumps(data, ensure_ascii=False)))


def listen_json(node, topic, callback, qos=10):
    def on_message(msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            node.get_logger().warning("%s: 잘못된 내용" % topic)
            return
        callback(data)
    return node.create_subscription(String, topic, on_message, qos)


def listen_settings(node, skip=()):
    """mission_node 가 알려 주는 설정을 따라감"""
    load()
    return listen_json(node, "/settings", lambda d: cfg.update(
        {k: v for k, v in d.items() if k in cfg and k not in skip}), LATCHED)


def run(node_class, args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = node_class()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)     # Ctrl+C 가 겹쳐도 정리를 끝까지 함
        if node is not None:
            if hasattr(node, "close"):
                node.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
