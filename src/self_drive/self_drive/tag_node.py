"""/image_raw 에서 AR 태그(4x4 100번, 7x7 200번)를 찾아 /tag 로 보냄

지금은 사용하지 않음. 쓰려면: ros2 launch self_drive self_drive.launch.py use_tags:=true
"""
import cv2
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String

from self_drive.common import LATEST, run, send_json
from self_drive.detect import Tags, from_msg


class TagNode(Node):
    def __init__(self):
        super().__init__("tag_node")
        self.tags, self.number, self.count = Tags(), None, 0
        self.publisher = self.create_publisher(String, "/tag", LATEST)
        self.create_subscription(Image, "/image_raw", self.image_callback, LATEST)

    def image_callback(self, msg):
        tag = self.tags.find(cv2.cvtColor(from_msg(msg), cv2.COLOR_BGR2GRAY))
        number = tag[0] if tag else None
        self.count = (self.count + 1 if number == self.number else 1) if tag else 0
        self.number = number
        send_json(self.publisher, {"tag": [tag[0], float(tag[1])] if tag else None, "n": self.count,
                                   "box": tag[2].tolist() if tag else None})


def main(args=None):
    run(TagNode, args)
