"""/wheel_cmd 대로 모터를 돌리고, 엔코더를 /encoder 로 보냄. 모터는 이 노드만 사용"""
import math
import time

from rclpy.node import Node
from std_msgs.msg import Float64MultiArray, Int16MultiArray

from self_drive.common import (DT, LATEST, LEFT_PORT, RIGHT_PORT, add_path, cfg, clamp, listen_settings,
                               run, send)

FULL = 40.0          # 속도 100% 일 때의 바퀴 속도 (cm/s)
TIMEOUT = 0.3        # 이 시간(초) 동안 명령이 없으면 정지


class Wheels:
    """바퀴가 실제로 도는 속도를 재서, 명령한 속도(%)가 되도록 양쪽 모터의 힘을 맞춤"""

    def __init__(self):
        self.extra, self.speed, self.past = [0.0, 0.0], [0.0, 0.0], []

    def measure(self, now, total):
        """total: 바퀴마다 지금까지 돈 각도"""
        self.past = [p for p in self.past if now - p[0] < 0.22] + [(now, list(total))]
        t, old = self.past[0]
        if now - t > 0.04:
            self.speed = [(b - a) * math.pi * cfg["wheel"] / 360 / (now - t) for a, b in zip(old, total)]

    def power(self, want, dt):
        goal = [FULL * w / 100 for w in want]
        out = []
        for i in (0, 1):
            size = abs(goal[i])
            if size < 0.8:
                out.append(0.0)
                continue
            miss = size - self.speed[i] * (1 if goal[i] > 0 else -1)
            self.extra[i] = clamp(self.extra[i] + 9 * clamp(miss, -6, 6) * dt, -25, 45)
            out.append(clamp(28 + 1.6 * size + 1.2 * miss + self.extra[i], 0, 100) * (1 if goal[i] > 0 else -1))
        return tuple(int(round(v)) for v in out)

    def rest(self):
        self.extra = [clamp(v, -10, 15) for v in self.extra]


class MotorNode(Node):
    def __init__(self):
        super().__init__("motor_node")
        listen_settings(self)
        add_path("HandsON_BuildHat_API")
        import HandsON_BuildHat_API as hat
        self.pair = hat.MotorPair(LEFT_PORT, RIGHT_PORT)
        self.pair.stop()
        self.motors = [hat.Motor(LEFT_PORT), hat.Motor(RIGHT_PORT)]
        self.sent, self.sent_time, self.command_time = (0, 0), 0.0, 0.0
        self.want, self.wheels, self.tick = (0, 0), Wheels(), time.monotonic()
        self.power_pub = self.create_publisher(Int16MultiArray, "/motor/power", LATEST)
        self.way = [1, 1]                    # 바퀴가 도는 방향 (앞 1, 뒤 -1)
        self.count, self.total = None, [0.0, 0.0]
        self.publisher = self.create_publisher(Float64MultiArray, "/encoder", LATEST)
        self.create_subscription(Int16MultiArray, "/wheel_cmd", self.command_callback, LATEST)
        self.create_timer(DT, self.timer_callback)
        self.get_logger().info("모터 준비됨 (왼쪽 %s, 오른쪽 %s)" % (LEFT_PORT, RIGHT_PORT))

    def command_callback(self, msg):
        if len(msg.data) == 2:
            self.command_time = time.monotonic()
            self.want = tuple(int(clamp(v, -100, 100)) for v in msg.data)
            if self.want == (0, 0):
                self.drive((0, 0))           # 정지는 기다리지 않고 바로

    def drive(self, want):
        now = time.monotonic()
        if want == self.sent and (want == (0, 0) or now - self.sent_time < 0.25):
            return
        if want == (0, 0):
            self.pair.stop()
        else:
            for i in (0, 1):
                if want[i]:
                    self.way[i] = 1 if want[i] > 0 else -1
            self.pair.start_tank(cfg["forward"] * want[0], cfg["forward"] * want[1])
        self.sent, self.sent_time = want, now

    def timer_callback(self):
        if self.sent != (0, 0) and time.monotonic() - self.command_time > TIMEOUT:
            self.get_logger().warning("주행 명령이 끊겨 정지")
            self.want = (0, 0)
            self.drive((0, 0))
        try:
            count = [float(m.get_degrees_counted()) for m in self.motors]
        except Exception as e:
            self.get_logger().error("엔코더 오류: %r" % e, throttle_duration_sec=2.0)
            return                           # /encoder 가 끊기면 mission_node 가 멈춤
        if self.count is not None:
            for i in (0, 1):
                self.total[i] += abs(count[i] - self.count[i]) * self.way[i]
        self.count = count
        send(self.publisher, Float64MultiArray(data=self.total))   # 앞으로 돈 각도 (도)
        now = time.monotonic()
        dt, self.tick = min(now - self.tick, 0.2), now
        self.wheels.measure(now, self.total)
        if self.want == (0, 0):
            self.wheels.rest()
        else:
            self.drive(self.wheels.power(self.want, dt))
        send(self.power_pub, Int16MultiArray(data=list(self.sent)))

    def close(self):
        self.pair.stop()


def main(args=None):
    run(MotorNode, args)
