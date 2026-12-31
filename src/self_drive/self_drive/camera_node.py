"""USB 카메라 영상을 /image_raw 로 보냄"""
import signal
import time

import cv2
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Image

from self_drive.common import H, LATEST, W, send
from self_drive.detect import to_msg


class CameraNode(Node):
    def __init__(self):
        super().__init__("camera_node")
        self.index = self.declare_parameter("device_id", 0).value
        self.period = 1.0 / self.declare_parameter("fps", 20.0).value
        self.publisher = self.create_publisher(Image, "/image_raw", LATEST)
        self.cap = None

    def open(self):
        cap = cv2.VideoCapture(self.index, cv2.CAP_V4L2)
        if not cap.isOpened():
            self.get_logger().error("카메라를 열 수 없습니다. auto.py 나 mission.py 가 켜져 있으면 끄세요")
            return False
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, W)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, H)
        self.cap = cap
        self.get_logger().info("카메라 열림")
        return True

    def loop(self):
        last, bad = 0.0, 0
        while rclpy.ok():
            if self.cap is None and not self.open():
                time.sleep(2)
                continue
            ok, frame = self.cap.read()
            if not ok:
                bad += 1
                time.sleep(0.05)
                if bad > 40:                 # 뽑혔다 다시 꽂힌 경우
                    self.cap.release()
                    self.cap, bad = None, 0
                continue
            bad, now = 0, time.monotonic()
            if now - last < self.period * 0.8:
                continue
            last = now
            if frame.shape[:2] != (H, W):
                frame = cv2.resize(frame, (W, H))
            send(self.publisher, to_msg(frame, self.get_clock().now().to_msg()))


def main(args=None):
    rclpy.init(args=args)
    node = CameraNode()
    try:
        node.loop()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        if node.cap is not None:
            node.cap.release()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
