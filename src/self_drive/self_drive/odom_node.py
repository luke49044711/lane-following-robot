"""/encoder 와 /imu/yaw 를 합쳐 현재 위치를 /pose(cm, 도) 와 /odom(표준 형식, m) 으로 보냄

출발선이 (0, 0), 출발 방향이 위쪽(+y), 방향은 시계 방향이 +
"""
import math
import time

from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Float32, Float64MultiArray, Int32

from self_drive.common import LATEST, cfg, clamp, listen_settings, run, send, wrap


class OdomNode(Node):
    def __init__(self):
        super().__init__("odom_node")
        listen_settings(self)
        self.x = self.y = self.heading = self.moved = self.spin = 0.0
        self.id = 0
        self.yaw, self.yaw_time, self.used_yaw = None, 0.0, None
        self.corr = 0.0                      # 센서의 + 방향이 시계 방향인지 확인용
        self.count, self.time = None, 0.0
        self.pose_pub = self.create_publisher(Float64MultiArray, "/pose", LATEST)
        self.odom_pub = self.create_publisher(Odometry, "/odom", 10)
        self.create_subscription(Float32, "/imu/yaw", self.yaw_callback, LATEST)
        self.create_subscription(Float64MultiArray, "/encoder", self.encoder_callback, LATEST)
        self.create_subscription(Int32, "/odom/reset", self.reset_callback, 10)

    def yaw_callback(self, msg):
        self.yaw, self.yaw_time = msg.data, time.monotonic()

    def reset_callback(self, msg):
        self.id = msg.data
        self.x = self.y = self.heading = 0.0

    def encoder_callback(self, msg):
        now, count = time.monotonic(), list(msg.data)
        old = self.count or count
        step = [(c - o) * math.pi * cfg["wheel"] / 360 for c, o in zip(count, old)]
        self.count = count
        if max(abs(v) for v in step) > 50:
            step = [0.0, 0.0]                # motor_node 가 다시 켜져 값이 처음부터 시작된 경우
        turn = math.degrees(cfg["steer"] * (step[0] - step[1]) / cfg["track"])
        imu = self.yaw is not None and now - self.yaw_time < 0.3
        if imu:
            if self.used_yaw is not None:
                d = wrap(self.yaw - self.used_yaw)
                self.corr = clamp(self.corr + d * turn, -4000, 4000)
                turn = d if self.corr > -200 else -d
            self.used_yaw = self.yaw
        else:
            self.used_yaw = None             # 센서가 없으면 바퀴 차이로 방향 계산
        dist, mid = (step[0] + step[1]) / 2, math.radians(self.heading + turn / 2)
        self.x += dist * math.sin(mid)
        self.y += dist * math.cos(mid)
        self.heading += turn
        self.moved += dist
        dt, self.time = now - self.time, now
        if 0 < dt < 0.5:
            self.spin += 0.5 * (abs(turn) / max(dt, 0.02) - self.spin)
        send(self.pose_pub, Float64MultiArray(data=[self.x, self.y, self.heading, self.moved, self.spin,
                                                    float(imu), float(self.id)]))
        odom = Odometry()
        odom.header.stamp = self.get_clock().now().to_msg()
        odom.header.frame_id, odom.child_frame_id = "odom", "base_link"
        odom.pose.pose.position.x, odom.pose.pose.position.y = self.x / 100, self.y / 100
        yaw = math.radians(90 - self.heading)    # ROS 표준: +x 가 0도, 반시계 방향이 +
        odom.pose.pose.orientation.z, odom.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        send(self.odom_pub, odom)


def main(args=None):
    run(OdomNode, args)
