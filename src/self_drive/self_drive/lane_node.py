"""/image_raw 에서 양쪽 얇은 선과 갈림길을 찾아 /lane/state, /lane/steering_angle 로 보냄"""
import array
import math
import time

import cv2
import numpy as np
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import Float32, String

from self_drive.common import (H, LANE_SAVE, LATEST, W, cfg, listen_json, listen_settings, run, send,
                               send_json, write)
from self_drive.detect import Lane, find_cross, from_msg, pick_color, seconds


class LaneNode(Node):
    def __init__(self):
        super().__init__("lane_node")
        listen_settings(self, skip=("half", "thin"))
        self.lane, self.image = Lane(), None
        self.last = {"t": 0.0, "angle": None, "rate": 0.0, "cross_n": 0}
        self.shown, self.saved = 0.0, None
        self.sign, self.tag = (0.0, None), (0.0, None)
        self.state_pub = self.create_publisher(String, "/lane/state", LATEST)
        self.angle_pub = self.create_publisher(Float32, "/lane/steering_angle", LATEST)
        self.debug_pub = self.create_publisher(CompressedImage, "/lane/debug_image/compressed", LATEST)
        self.color_pub = self.create_publisher(String, "/lane/color_result", 10)
        self.create_subscription(Image, "/image_raw", self.image_callback, LATEST)
        self.create_subscription(String, "/lane/reset", self.reset_callback, 10)
        listen_json(self, "/lane/color", self.color_callback)
        listen_json(self, "/detections", lambda d: setattr(self, "sign", (time.monotonic(), d)), LATEST)
        listen_json(self, "/tag", lambda d: setattr(self, "tag", (time.monotonic(), d)), LATEST)
        self.create_timer(5.0, self.save_lane)

    def reset_callback(self, msg):
        self.lane.ref = W / 2
        if msg.data == "learn":
            cfg["half"] = cfg["thin"] = None

    def color_callback(self, d):
        if self.image is None:
            low, high, text = None, None, "카메라 화면이 없습니다"
        else:
            low, high, text = pick_color(self.image, int(d["x"]), int(d["y"]))
        send_json(self.color_pub, {"low": low, "high": high, "text": text})

    def save_lane(self):
        now = {"half": cfg["half"], "thin": cfg["thin"]}
        if now != self.saved:
            write(LANE_SAVE, now)
            self.saved = now

    def image_callback(self, msg):
        image, t = from_msg(msg), seconds(msg.header.stamp)
        self.image = image
        mask = self.lane.mask(image)
        angle, target, dots, source = self.lane.find(mask)
        points, sides = self.lane.road(image, mask)
        if angle is None and points:         # 급커브에서는 옆으로 누운 선만 보임
            angle = math.degrees(math.atan2(points[0][1], points[0][0]))
            target = tuple(int(v) for v in self.lane.view().pixel(*points[0]))
        if sides:
            source = "양쪽 선" if len(set(sides)) == 2 else "왼쪽 선만" if sides[0] else "오른쪽 선만"
        cross, old, rate = find_cross(mask, self.lane), self.last, 0.0
        if angle is not None and old["angle"] is not None:
            raw = (angle - old["angle"]) / max(t - old["t"], 0.01)
            rate = old["rate"] + 0.4 * (raw - old["rate"])
        cross = [float(cross[0]), bool(cross[1])] if cross else None
        self.last = {"t": t, "angle": angle, "rate": rate, "source": source, "cross": cross,
                     "cross_n": old["cross_n"] + 1 if cross and cross[0] > 0.6 and self.lane.dead_end(image, cross) else 0,
                     "tee": [round(v, 1) for v in self.lane.tee] if self.lane.tee else None}
        send_json(self.state_pub, dict(self.last, ground=[(round(a, 1), round(b, 2)) for a, b in points]))
        send(self.angle_pub, Float32(data=float(angle) if angle is not None else math.nan))
        now = time.monotonic()
        if now - self.shown > 0.08:
            self.shown = now
            self.show(image.copy(), mask, angle, target, points, now)

    def show(self, view, mask, angle, target, dots, now):
        view[mask > 0] = (0, 200, 0)         # 노란 선으로 본 곳
        place = self.lane.view()
        for p in dots[::2]:                  # 따라갈 길 가운데
            x, y = place.pixel(*p)
            if 0 <= x < W and 0 <= y < H:
                cv2.circle(view, (int(x), int(y)), 4, (255, 0, 255), -1)
        t, d = self.sign
        if d and d["box"] and now - t < 0.4:
            x, y, w, h = d["box"]
            cv2.rectangle(view, (x, y), (x + w, y + h), (0, 0, 255), 3)
            cv2.putText(view, "STOP %.1f%%" % d["sign"], (x, max(20, y - 8)), 0, 0.7, (0, 0, 255), 2)
        t, d = self.tag
        if d and d["tag"] and now - t < 0.4:
            box = np.array(d["box"])
            cv2.polylines(view, [box], True, (255, 0, 255), 3)
            cv2.putText(view, "TAG %d  %dpx" % tuple(d["tag"]), tuple(int(v) for v in box.min(0) - (0, 8)),
                        0, 0.7, (255, 0, 255), 2)
        view[0:120, W - 160:W] = cv2.cvtColor(cv2.resize(mask, (160, 120)), cv2.COLOR_GRAY2BGR)
        ok, buf = cv2.imencode(".jpg", view, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if ok:
            msg = CompressedImage(format="jpeg")
            msg.data = array.array("B", buf.tobytes())
            send(self.debug_pub, msg)

    def close(self):
        self.save_lane()


def main(args=None):
    run(LaneNode, args)
