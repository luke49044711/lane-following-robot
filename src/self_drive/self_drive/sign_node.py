"""/image_raw 에서 빨간 삼각형 정지 표지판을 찾아 /detections 로 보냄"""
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String

from self_drive.common import LATEST, run, send_json
from self_drive.detect import find_sign, from_msg


class SignNode(Node):
    def __init__(self):
        super().__init__("sign_node")
        self.count = 0
        self.publisher = self.create_publisher(String, "/detections", LATEST)
        self.create_subscription(Image, "/image_raw", self.image_callback, LATEST)

    def image_callback(self, msg):
        percent, box = find_sign(from_msg(msg))
        self.count = self.count + 1 if percent else 0
        send_json(self.publisher, {"class": "stop_sign", "sign": float(percent), "n": self.count,
                                   "box": [int(v) for v in box] if box else None})


def main(args=None):
    run(SignNode, args)
