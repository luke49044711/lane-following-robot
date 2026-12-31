"""카메라 영상에서 차선, 갈림길, 정지 표지판, AR 태그 찾기"""
import array
import math

import cv2
import numpy as np
from sensor_msgs.msg import Image

from self_drive.common import H, ROWS, W, cfg, clamp
from self_drive.pursuit import View, dark_level, find_tee, on_floor, road, sides_open


def to_msg(image, stamp):
    msg = Image(height=image.shape[0], width=image.shape[1], encoding="bgr8", step=image.shape[1] * 3)
    msg.header.stamp = stamp
    msg.header.frame_id = "camera"
    msg.data = array.array("B", image.tobytes())
    return msg


def from_msg(msg):
    return np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def thick_limit():
    """이보다 굵으면 가운데 굵은 선. 양옆 선의 굵기를 배웠으면 그 1.9배"""
    return max(1.9 * cfg["thin"], cfg["width"]) if cfg["thin"] else cfg["width"]


class Lane:
    """양쪽 얇은 선의 가운데를 찾음. 한쪽만 보이면 기억한 폭으로 계산"""

    def __init__(self):
        self.ref = W / 2
        self.points = []
        self.tee = None                  # 갈림길 맞은편 선 (거리 cm, 각도)

    @staticmethod
    def pale(image):
        """카메라가 밝아져 하얗게 뜬 노란 선. 바닥보다 조금이라도 노랗고, 검은 길 바로 옆에 있는 밝은 곳"""
        b, g, r = cv2.split(cv2.GaussianBlur(image, (3, 3), 0).astype(np.int16))
        yellow, light = np.minimum(g, r) - b, np.maximum(np.maximum(b, g), r)
        bright = light > max(dark_level(image), 120)
        if not bright.any():
            return np.zeros(light.shape, np.uint8)
        yellow = yellow - clamp(float(np.percentile(yellow[bright][::7], 30)), -8, 15)   # 바닥의 색을 0 으로
        need = np.interp(light, (225, 245), (24, 7))     # 하얗게 날아간 곳만 기준을 느슨하게
        weak = ((yellow > need) & bright).astype(np.uint8)
        road = cv2.morphologyEx((light < dark_level(image)).astype(np.uint8), cv2.MORPH_OPEN, np.ones((9, 9), np.uint8))
        weak &= cv2.dilate(road, np.ones((41, 41), np.uint8))
        n, labels = cv2.connectedComponents(weak)
        strong = np.zeros(n, bool)           # 확실히 노란 점이 있는 덩어리만
        strong[np.unique(labels[(yellow > need + 7) & (weak > 0)])] = True
        strong[0] = False
        return strong[labels].astype(np.uint8) * 255

    @staticmethod
    def half(i):
        if cfg["half"]:
            return cfg["half"][i]
        return W * (0.25 + 0.26 * ROWS[i])

    def mask(self, image):
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        m = cv2.inRange(hsv, np.array(cfg["color_low"]), np.array(cfg["color_high"])) | self.pale(image)
        road = cv2.morphologyEx((image.max(2) < dark_level(image)).astype(np.uint8), cv2.MORPH_OPEN, np.ones((9, 9), np.uint8))
        m[cv2.dilate(road, np.ones((41, 41), np.uint8)) == 0] = 0       # 검은 길 옆이 아니면 선이 아님 (바닥의 햇빛, 신발)
        m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        return cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))

    def view(self):
        k, c = np.polyfit([H * r for r in ROWS], [self.half(i) for i in range(len(ROWS))], 1)
        return View(float(k), float(c))

    def road(self, image, mask):
        """얇은 선들에서 길 가운데 점 [(앞 cm, 오른쪽 cm)] 과 왼쪽 선인지 목록"""
        view = self.view()
        n, labels, stats, _ = cv2.connectedComponentsWithStats(mask)
        pad = cv2.copyMakeBorder(mask, 0, 0, 1, 1, cv2.BORDER_CONSTANT, value=0)
        dist = cv2.distanceTransform(pad, cv2.DIST_L2, 5)[:, 1:-1]
        ridge = (dist > 0) & (dist >= cv2.dilate(dist, np.ones((3, 3), np.uint8)))
        lines, scale = [], self.half(0)
        for i in range(1, n):
            if stats[i, 4] < 80 or max(stats[i, 2], stats[i, 3]) < 45:
                continue                     # 작은 얼룩
            x0, y0, w, h = stats[i, :4]
            ys, xs = np.where(ridge[y0:y0 + h, x0:x0 + w] & (labels[y0:y0 + h, x0:x0 + w] == i))
            xs, ys = xs + x0, ys + y0
            if len(xs) < 8:
                continue
            size = float(np.median(2 * dist[ys, xs] * scale / np.maximum(view.k * ys + view.c, 8)))
            if size < thick_limit():
                lines.append((xs, ys))
        lines = on_floor(lines, view)
        self.tee = find_tee(lines)
        if self.tee and sides_open(image, view, *self.tee, (4, 6, 8)) .count(False):   # 가운데 굵은 선은 피해서 봄
            self.tee = None                  # 한쪽만 뚫려 있으면 커브
        return road(image, lines, view)

    def dead_end(self, image, cross):
        """가로지르는 선 앞에서 양쪽이 모두 막혀 있는지 (길 끝)"""
        view = self.view()
        gap = float(view.ground(W / 2, cross[0] * H)[0])
        return sides_open(image, view, gap, 0.0, (3, 5)) == (False, False)

    def find(self, mask):
        labels = cv2.connectedComponents(mask)[1]
        pad = cv2.copyMakeBorder(mask, 0, 0, 1, 1, cv2.BORDER_CONSTANT, value=0)
        dist = cv2.distanceTransform(pad, cv2.DIST_L2, 5)[:, 1:-1]
        rows, sizes = [], {}
        for r in ROWS:
            y = int(H * r)
            edge = np.diff(np.concatenate(([0], (mask[y] > 0).astype(np.int8), [0])))
            runs = []
            for a, b in zip(np.where(edge == 1)[0], np.where(edge == -1)[0]):
                size = 2 * float(dist[y, a:b].max()) * self.half(0) / self.half(len(rows))
                label = int(labels[y, a])
                if size >= 3 and b - a < 0.3 * W:      # 가로로 긴 선은 차선이 아님
                    runs.append((float(a + b) / 2, label))
                    sizes.setdefault(label, []).append(size)
            rows.append((y, runs))
        sizes = {k: float(np.median(v)) for k, v in sizes.items() if len(v) >= 2}
        order = sorted(sizes.values(), reverse=True)
        limit = thick_limit()
        if not cfg["thin"] and len(order) > 1 and order[0] >= limit and order[0] >= 2.2 * order[1]:
            limit = math.sqrt(order[0] * order[1])

        both, left_only, right_only = [], [], []
        used = set()
        ref = self.ref
        for i, (y, runs) in enumerate(rows):
            half = self.half(i)
            thin = [x for x, k in runs if k in sizes and sizes[k] < limit]
            thick = [x for x, k in runs if k in sizes and sizes[k] >= limit]
            thick = [x for x in thick if abs(x - ref) < 0.6 * half]
            if thick:
                ref = min(thick, key=lambda x: abs(x - ref))
            gate = 0.35 * half
            lefts = [x for x in thin if x < ref - gate]
            rights = [x for x in thin if x > ref + gate]
            lx = max(lefts) if lefts else None
            rx = min(rights) if rights else None
            if cfg["half"] and lx is not None and rx is not None \
                    and not 0.6 < (rx - lx) / (2 * half) < 1.6:
                if abs(ref - half - lx) < abs(ref + half - rx):
                    rx = None
                else:
                    lx = None
            if lx is not None and rx is not None:
                both.append((i, lx, rx, y))
                used.update(k for x, k in runs if x in (lx, rx))
                ref = (lx + rx) / 2
            elif lx is not None:
                left_only.append((lx, lx + half, y))
                ref = lx + half
            elif rx is not None:
                right_only.append((rx, rx - half, y))
                ref = rx - half
        self.learn(both, [sizes[k] for k in used])

        points = [((a + b) / 2, y) for _, a, b, y in both]
        points += [(c, y) for _, c, y in left_only + right_only]
        dots = [(a, y, "L") for _, a, _, y in both] + [(b, y, "R") for _, _, b, y in both]
        dots += [(x, y, "L") for x, _, y in left_only] + [(x, y, "R") for x, _, y in right_only]
        if both or (left_only and right_only):
            source = "양쪽 선"
        else:
            source = "왼쪽 선만" if left_only else "오른쪽 선만"
        self.points = points
        if len(points) < 2:
            self.ref += 0.1 * (W / 2 - self.ref)
            return None, None, [], "선 없음"
        points.sort(key=lambda p: -p[1])
        self.ref = clamp(points[0][0], 0.15 * W, 0.85 * W)
        tx = float(np.mean([p[0] for p in points]))
        ty = float(np.mean([p[1] for p in points]))
        angle = math.degrees(math.atan2(tx - W / 2, H - ty))
        return angle, (int(tx), int(ty)), dots, source

    def learn(self, both, sizes):
        """양쪽이 다 보일 때 높이별 차선 폭을 기억"""
        if len(both) < 4:
            return
        ys = np.array([ROWS[i] for i, *_ in both])
        sides = [np.array([row[n] for row in both]) for n in (1, 2)]
        if abs(np.polyfit(ys, (sides[0] + sides[1]) / 2, 1)[0]) > 0.06 * H or max(
                np.abs(np.polyval(np.polyfit(ys, x, 1), ys) - x).max() for x in sides) > 6:
            return                       # 비스듬히 보거나 휜 길에서는 폭이 실제보다 넓게 보임
        hs = np.array([(b - a) / 2 for _, a, b, _ in both])
        k, c = np.polyfit(ys, hs, 1)
        if k < 0 or np.abs(np.polyval((k, c), ys) - hs).max() > 25:
            return                       # 커브나 갈림길에서는 배우지 않음
        new = [max(20.0, k * r + c) for r in ROWS]
        thin = float(np.median(sizes))
        cfg["thin"] = thin if cfg["thin"] is None else cfg["thin"] + 0.05 * (thin - cfg["thin"])
        old = cfg["half"] or [self.half(i) for i in range(len(ROWS))]
        cfg["half"] = [o + 0.05 * (n - o) for o, n in zip(old, new)]


def find_cross(mask, lane=None):
    """앞을 가로지르는 선. (화면 높이 비율, 굵은 선인지) 또는 None"""
    lines = cv2.HoughLinesP(mask, 1, np.pi / 180, 120, minLineLength=int(0.3 * W), maxLineGap=12)
    if lines is None:
        return None
    dist, best = None, None
    for x1, y1, x2, y2 in lines.reshape(-1, 4):
        if x1 > x2:
            x1, y1, x2, y2 = x2, y2, x1, y1
        if x1 > 0.38 * W or x2 < 0.62 * W or abs(y2 - y1) > 0.36 * (x2 - x1):
            continue                     # 화면 가운데를 가로로 지나는 선만
        y = y1 + (y2 - y1) * (W / 2 - x1) / (x2 - x1)
        if best is None or y > best[0]:
            best = (y, x1, y1, x2, y2)
    if best is None:
        return None
    dist = cv2.distanceTransform(mask, cv2.DIST_L2, 5)
    y, x1, y1, x2, y2 = best
    sizes = []
    for t in np.linspace(0.1, 0.9, 15):
        px, py = int(x1 + t * (x2 - x1)), int(y1 + t * (y2 - y1))
        col = dist[max(0, py - 25):py + 8, px]
        sizes.append(2 * float(col.max()) if col.size else 0)
    return y / H, float(np.median(sizes)) / (y / H) > 0.8 * thick_limit()


def find_sign(image):
    """빨간 삼각형 정지 표지판. (화면에서 차지하는 비율 %, 네모) 또는 (0, None)"""
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    red = cv2.inRange(hsv, (0, 110, 70), (10, 255, 255)) | cv2.inRange(hsv, (170, 110, 70), (180, 255, 255))
    red = cv2.morphologyEx(red, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    best = (0.0, None)
    for c in cv2.findContours(red, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[-2]:
        hull = cv2.convexHull(c)
        area = cv2.contourArea(hull)
        if area < 250 or cv2.contourArea(c) < 0.75 * area:
            continue
        if area < 0.8 * cv2.minEnclosingTriangle(hull)[0]:
            continue                     # 네모, 동그라미는 여기서 걸러짐
        x, y, w, h = cv2.boundingRect(hull)
        if max(w, h) > 3 * min(w, h):
            continue
        percent = 100.0 * area / (W * H)
        if percent > best[0]:
            best = (percent, (x, y, w, h))
    return best


class Tags:
    """4x4 100번과 7x7 200번만 찾음"""

    def __init__(self):
        a = cv2.aruco
        self.sets = [(a.DICT_4X4_250, 100), (a.DICT_7X7_250, 200)]
        if hasattr(a, "ArucoDetector"):
            self.run = [a.ArucoDetector(a.getPredefinedDictionary(d)).detectMarkers for d, _ in self.sets]
        else:
            p = a.DetectorParameters_create()
            self.run = [lambda g, d=a.Dictionary_get(d): a.detectMarkers(g, d, parameters=p)
                        for d, _ in self.sets]

    def find(self, grey):
        best = None
        for run, (_, want) in zip(self.run, self.sets):
            corners, ids = run(grey)[:2]
            if ids is None:
                continue
            for c, n in zip(corners, ids.ravel()):
                c = c.reshape(4, 2)
                size = math.sqrt(max(cv2.contourArea(c.astype(np.float32)), 0))
                if n == want and (best is None or size > best[1]):
                    best = (want, size, c.astype(int))
        return best


def pick_color(image, x, y):
    """누른 곳의 색으로 노란색 범위 정하기. (low, high, 설명)"""
    patch = image[max(0, y - 2):y + 3, max(0, x - 2):x + 3]
    if patch.size == 0:
        return None, None, "화면 안을 누르세요"
    h, s, v = [int(n) for n in np.median(cv2.cvtColor(patch, cv2.COLOR_BGR2HSV).reshape(-1, 3), axis=0)]
    if not (12 <= h <= 45 and s >= 45 and v >= 90):
        return None, None, "노란색이 아닙니다 (H%d S%d V%d)" % (h, s, v)
    return ([max(h - 10, 8), max(s // 2, 38), max(v // 2, 80)], [min(h + 10, 50), 255, 255],
            "노란색을 맞췄습니다 (H%d S%d V%d)" % (h, s, v))
