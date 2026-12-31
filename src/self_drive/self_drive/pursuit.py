"""두 선 사이의 가운데 길을 따라가는 조향

1. 화면의 차선 가운데 점들을 바닥 위의 실제 위치(cm)로 바꿈 (차선 폭을 자로 사용)
2. 사진을 찍은 순간의 차 위치를 기준으로 그 점들을 지도 위에 쌓아 둠.
   화면이 늦게 와도 어긋나지 않고, 화면 아래로 사라진 바로 앞의 길도 기억함
3. 차 주변의 길에서 옆으로 벗어난 거리, 방향 차이, 길의 휜 정도를 구해 부드럽게 맞춤
4. 방향 센서로 실제로 휜 정도를 재서, 양쪽 모터의 힘 차이를 조금씩 보정
"""
import math
import warnings
from collections import deque

import cv2
import numpy as np

from self_drive.common import H, W, cfg, clamp

FOCAL = 642.0        # 카메라 초점 거리 (픽셀). 실제 주행 기록으로 잰 값
CAM_CM = 17.3        # 바퀴 축에서 카메라까지 (cm). 실제 주행 기록으로 잰 값
LAG = 0.04           # 카메라 자체의 지연 (초)


class View:
    """화면의 위치와 바닥 위의 위치(앞으로 cm, 오른쪽으로 cm)를 서로 바꿈. 높이별 차선 폭으로 카메라 각도를 앎"""

    def __init__(self, k, c):                # 차선 폭의 절반(픽셀) = k * y + c
        k = max(k, 0.05)
        self.k, self.c, self.lane = k, c, cfg["lane_cm"] / 2
        self.tilt = clamp(math.atan((H / 2 + c / k) / FOCAL), 0.15, 1.3)
        self.height = self.lane * math.cos(self.tilt) / k

    def ground(self, x, y):
        down = np.maximum(self.tilt + np.arctan((y - H / 2) / FOCAL), 0.12)
        return CAM_CM + self.height / np.tan(down), (x - W / 2) / np.maximum(self.k * y + self.c, 8) * self.lane

    def pixel(self, front, side):
        down = np.arctan2(self.height, front - CAM_CM)
        y = H / 2 + FOCAL * np.tan(np.clip(down - self.tilt, -1.4, 1.4))
        return W / 2 + side / self.lane * (self.k * y + self.c), y


def dark_level(image):
    """이보다 어두우면 검은 길. 카메라 밝기가 변해도 맞도록 길과 바닥의 밝기 사이로 정함"""
    light = image[::4, ::4].max(2)
    return clamp(cv2.threshold(light, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)[0], 90, 180)


def on_floor(lines, view):
    """선마다 (x들, y들) -> 바닥 위의 점들 [(앞, 오른쪽)]"""
    lines = [view.ground(xs.astype(float), ys.astype(float)) for xs, ys in lines]
    return [np.stack([f, s], 1)[f < 58] for f, s in lines]


def road(image, lines, view):
    """얇은 선의 점들 -> 길 가운데 점들. lines: on_floor 의 결과. [(앞, 오른쪽)], 왼쪽 선 여부들

    선의 방향에 직각으로 차선 폭의 절반만큼 옮김. 길은 검고 바깥은 밝으므로 어두운 쪽이 길.
    """
    light, dark = image.max(2), dark_level(image)
    out, left = [], []

    def shade(front, side):
        x, y = view.pixel(front, side)
        ok = (x >= 0) & (x < W) & (y >= 0) & (y < H)
        v = np.full(len(x), np.nan)
        v[ok] = light[y[ok].astype(int), x[ok].astype(int)]
        return v

    edges, keep = [], []
    for full in lines:
        p = np.unique(np.round(full / 1.5), axis=0) * 1.5
        if len(p) < 4:
            continue
        whole, full = full, full[::max(1, len(full) // 200)]
        far = ((p[:, None] - full[None]) ** 2).sum(2) < 3.5 ** 2
        count = far.sum(1)
        mean = (far[:, :, None] * full[None]).sum(1) / np.maximum(count, 1)[:, None]
        d = (full[None] - mean[:, None]) * far[:, :, None]
        a, b, c = (d[:, :, 0] ** 2).sum(1), (d[:, :, 0] * d[:, :, 1]).sum(1), (d[:, :, 1] ** 2).sum(1)
        turn = 0.5 * np.arctan2(2 * b, a - c)        # 선의 방향
        long = np.hypot(a - c, 2 * b) / np.maximum(a + c, 1e-6)
        nf, ns = -np.sin(turn), np.cos(turn)         # 선에 직각인 방향
        with warnings.catch_warnings():
            warnings.simplefilter("ignore")          # 화면 밖만 있는 경우
            one = np.nanmean([shade(mean[:, 0] + r * nf, mean[:, 1] + r * ns) for r in (2.5, 3.5, 4.5)], 0)
            two = np.nanmean([shade(mean[:, 0] - r * nf, mean[:, 1] - r * ns) for r in (2.5, 3.5, 4.5)], 0)
        one, two = (np.where(np.isnan(p) & ~np.isnan(q), np.where(q > dark, 0.0, 255.0), p)
                    for p, q in ((one, two), (two, one)))   # 한쪽이 화면 밖이면 보이는 쪽의 반대로 봄
        if np.mean((one < dark) & (two < dark)) > 0.5:
            continue                                 # 양쪽이 모두 검은 길이면 가운데 선. 따라가지 않음
        keep.append(whole)
        edges.append((mean, nf, ns, one, two, count, long))
    every = np.concatenate([np.unique(np.round(q), axis=0) for q in keep]) if keep else np.zeros((0, 2))
    for mean, nf, ns, one, two, count, long in edges:
        sign = np.where(one < two, 1.0, -1.0)
        weak = ~(np.abs(one - two) > 35)             # 밝기로 모르면 차에 가까운 쪽
        near_one = np.abs(mean[:, 1] + view.lane * ns) < np.abs(mean[:, 1] - view.lane * ns)
        sign[weak] = np.where(near_one, 1.0, -1.0)[weak]
        good = (count >= 3) & (long > 0.8)
        vote = np.median(sign[good] * np.sign(ns[good] + 1e-9)) if good.any() else 0
        for i in np.where(good)[0]:
            f, c = sign[i] * nf[i], sign[i] * ns[i]
            q = every - mean[i]
            across = q[:, 0] * f + q[:, 1] * c       # 맞은편 선이 보이면 그 사이의 한가운데
            gap = across[(np.abs(q[:, 0] * c - q[:, 1] * f) < 1.2) & (across > 7) & (across < 3 * view.lane)]
            half = gap.min() / 2 if len(gap) else view.lane
            out.append((float(mean[i, 0] + half * f), float(mean[i, 1] + half * c)))
        if vote:
            left.append(vote > 0)
    return out, left


def sides_open(image, view, gap, angle, rows):
    """gap cm 앞을 가로지르는 선 바로 앞의 길이 (왼쪽, 오른쪽)으로 뚫려 있는지. True, False 또는 None(안 보임)

    차선 폭보다 바깥쪽이 검으면 길이 이어진 것. 커브는 한쪽만, T자 갈림길은 양쪽이 뚫려 있음.
    """
    t, out, dark = -math.radians(angle), [], dark_level(image)
    for way in (-1, 1):
        far, side = [], []
        for back in rows:
            for n in (3, 4.5, 6):
                a, b = gap - back, way * (view.lane + n)
                far.append(a * math.cos(t) + b * math.sin(t))
                side.append(b * math.cos(t) - a * math.sin(t))
        x, y = view.pixel(np.array(far), np.array(side))
        ok = (x >= 2) & (x < W - 2) & (y >= 2) & (y < H - 2) & (np.array(far) > CAM_CM + 1)
        if ok.sum() < 3:
            out.append(None)
            continue
        light = image[y[ok].astype(int), x[ok].astype(int)].max(1)
        out.append(True if (light < dark).all() else False if (light >= dark).mean() > 0.5 else None)
    return tuple(out)


def find_tee(lines):
    """T자 갈림길에서 맞은편을 막는 긴 선. (선까지 cm, 선을 똑바로 보려면 오른쪽으로 돌 각도) 또는 None

    lines: 선마다 바닥 위의 점들 [(앞, 오른쪽)]. 커브의 바깥 선은 차 쪽으로 이어지지만,
    갈림길의 맞은편 선은 길 폭보다 넓게 양쪽으로 곧게 뻗고 차 쪽으로 이어지지 않음.
    """
    best, wide = None, cfg["lane_cm"] / 2 + 1
    for p in lines:
        if len(p) < 15 or np.ptp(p[:, 1]) < 2 * wide:
            continue
        ok = np.ones(len(p), bool)
        for _ in range(3):
            a, b = np.polyfit(p[ok, 1], p[ok, 0], 1)
            miss = np.abs(p[:, 0] - a * p[:, 1] - b) * math.cos(math.atan(a))
            ok = miss < 1.5
            if ok.sum() < 0.85 * len(p):
                break
        if ok.sum() < 0.85 * len(p) or abs(a) > 0.6:
            continue
        t = math.atan(a)
        if ((a * p[:, 1] + b - p[:, 0]) * math.cos(t) > 2.5).sum() >= 2:
            continue                         # 차 쪽으로 꺾여 내려오면 갈림길이 아니라 커브
        along = p[ok, 1] * math.cos(t) + (p[ok, 0] - b) * math.sin(t)
        along = along + b * math.sin(t)          # 차에서 선에 내린 수직선의 발이 0
        gap = b * math.cos(t)
        if along.min() < -4 and along.max() > 4 and gap > 5 and (best is None or gap < best[0]):
            best = (gap, -math.degrees(t))
    return best


class Pursuit:
    def __init__(self):
        self.poses = deque(maxlen=60)    # (시각, x, y, 방향, 간 거리)
        self.bias = 0.0                  # 양쪽 모터 힘 차이 보정 (속도에 대한 비율)
        self.restart()

    def restart(self):
        """새로 출발할 때. 전에 보던 길은 잊고, 모터 보정값은 그대로 씀"""
        self.points = deque(maxlen=2500)  # 지도 위의 가운데 점 (x, y, 볼 때까지 간 거리, 중요도)
        self.is_straight = False
        self.curve = 0.0                 # 지금 명령한 휨 (1/cm)
        self.sent = deque(maxlen=60)
        self.start = None                # 출발한 시각
        self.offset = self.angle = 0.0   # 가운데에서 벗어난 거리(cm), 방향 차이(도). 화면 표시용

    def pose(self, t, x, y, heading, moved):
        if not self.poses or t > self.poses[-1][0]:
            self.poses.append((t, x, y, heading, moved))

    def at(self, t):
        for a, b in zip(reversed(list(self.poses)[:-1]), reversed(self.poses)):
            if a[0] <= t:
                s = clamp((t - a[0]) / max(b[0] - a[0], 1e-3), 0, 1)
                return [p + s * (q - p) for p, q in zip(a, b)]
        return list(self.poses[0]) if self.poses else None

    def see(self, t, points, trust=1.0):
        """t 에 찍은 사진에서 찾은 점 [(앞, 오른쪽)] 을 지도에 추가"""
        base = self.at(t - LAG)
        if base is None:
            return
        _, x, y, h, moved = base
        a = math.radians(h)
        for front, side in points:
            self.points.append((x + front * math.sin(a) + side * math.cos(a),
                                y + front * math.cos(a) - side * math.sin(a),
                                moved, trust * min(1.0, (32 / max(front, 1.0)) ** 2)))

    def known_ahead(self):
        """지금은 안 보여도, 조금 전에 본 길이 차 앞에 남아 있는지"""
        if not self.poses or len(self.points) < 5:
            return False
        _, x, y, h, moved = self.poses[-1]
        a, p = math.radians(h), np.array(self.points)
        dx, dy = p[:, 0] - x, p[:, 1] - y
        front, side = dx * math.sin(a) + dy * math.cos(a), dx * math.cos(a) - dy * math.sin(a)
        return int(((front > 5) & (np.hypot(front, side) < 26) & (moved - p[:, 2] < 45)).sum()) >= 5

    def near_path(self, lead):
        """차에서 lead cm 앞 지점의 (벗어난 거리, 방향 차이, 길의 휨). 없으면 None"""
        if not self.poses or len(self.points) < 5:
            return None
        _, x, y, h, moved = self.poses[-1]
        a, p = math.radians(h), np.array(self.points)
        p = p[moved - p[:, 2] < 60]
        dx, dy = p[:, 0] - x, p[:, 1] - y
        front, side = dx * math.sin(a) + dy * math.cos(a), dx * math.cos(a) - dy * math.sin(a)
        keep = (front > -5) & (np.hypot(front, side) < 21)
        if keep.sum() < 5:
            keep = (front > -5) & (np.hypot(front, side) < 34)
            if keep.sum() < 5:
                return None
        front, side = front[keep], side[keep]
        weight = p[keep, 3] * np.exp(-(moved - p[keep, 2]) / 25)
        f0, s0 = np.average(front, weights=weight), np.average(side, weights=weight)
        df, ds = front - f0, side - s0       # 길이 뻗은 방향으로 돌려 놓고 식을 구함 (급커브도 표현됨)
        phi = 0.5 * math.atan2(2 * (weight * df * ds).sum(), (weight * (df * df - ds * ds)).sum())
        if phi and abs(phi) > math.radians(75):
            phi = math.copysign(math.radians(75), phi)
        c, n = math.cos(phi), math.sin(phi)
        front, side = front * c + side * n, side * c - front * n
        far = front.max() - front.min()
        order = 0 if far < 3 else 1 if far < 9 else 2 if far < 17 else 3
        w = weight
        for _ in range(3):                   # 튀는 점은 영향을 줄임
            fit = np.polyfit(front, side, order, w=np.sqrt(w))
            w = weight / np.maximum(1, np.abs(np.polyval(fit, front) - side) / 0.8)
        at, off = lead * c, -lead * n
        s = clamp(at, front.min() - 8, front.max())
        slope = float(np.polyval(np.polyder(fit), s)) if order else 0.0
        bend = float(np.polyval(np.polyder(fit, 2), s)) if order > 1 else 0.0
        gap = float(np.polyval(fit, s)) - slope * (s - at) - off
        return (gap / math.sqrt(1 + slope * slope), phi + math.atan(slope),
                clamp(bend / (1 + slope * slope) ** 1.5, -0.1, 0.1))

    def straight(self):
        """차 바로 앞의 길이 곧으면 (벗어난 거리, 방향 차이). 커브거나 모르면 None"""
        if not self.poses or len(self.points) < 12:
            return None
        _, x, y, h, moved = self.poses[-1]
        a, p = math.radians(h), np.array(self.points)
        p = p[moved - p[:, 2] < 45]
        dx, dy = p[:, 0] - x, p[:, 1] - y
        front, side = dx * math.sin(a) + dy * math.cos(a), dx * math.cos(a) - dy * math.sin(a)
        near = (front > -6) & (front < 38) & (np.abs(side) < 22)
        if near.sum() < 12:
            return None
        front, side = front[near], side[near]
        ok = np.ones(len(front), bool)
        for _ in range(3):                   # 튀는 점을 빼면서 직선을 맞춤
            k, c = np.polyfit(front[ok], side[ok], 1)
            miss = np.abs(side - k * front - c) / math.sqrt(1 + k * k)
            ok = miss < 1.6
            if ok.sum() < 0.8 * len(front):
                return None
        long = np.ptp(front[ok]) * math.sqrt(1 + k * k)
        if long < 20 or front[ok].max() < 22 or abs(k) > 1 or miss[ok].mean() > 0.8:
            return None
        if abs(np.polyfit(front[ok], side[ok], 2)[0]) > 0.009:
            return None                      # 조금씩 휘는 길은 커브
        return c / math.sqrt(1 + k * k), math.atan(k)

    def drive(self, t, speed):
        """(속도, 꺾기). 꺾기는 + 가 오른쪽"""
        a, b = self.at(t - 0.4), self.at(t)
        fast = (b[4] - a[4]) / max(b[0] - a[0], 0.1) if a and b else 0.0
        path = self.near_path(clamp(0.32 * fast + cfg["early"], 0, 9))   # 모터가 늦게 반응하는 만큼 앞을 봄
        want = 0.0
        if path:
            side, angle, bend = path
            side += 1.0 * clamp(bend / 0.07, -1, 1)       # 커브에서는 가운데보다 조금 안쪽으로
            self.offset, self.angle = -side, math.degrees(angle)
            soft = max(cfg["look"], 0.35 * fast)          # 클수록 천천히 부드럽게 가운데로 돌아감
            want = bend + (2 * angle / soft + clamp(side, -6, 6) / soft ** 2) * cfg["gain"] / 100
        line = self.straight()
        self.is_straight = line is not None
        if line:                             # 직선: 작은 오차는 무시하고, 크게 벗어나도 조금씩만 고쳐서 똑바로 감
            side, angle = line
            self.offset, self.angle = -side, math.degrees(angle)
            side -= clamp(side, -0.7, 0.7)
            angle -= clamp(angle, -0.026, 0.026)
            want = clamp(2.2 * angle / 20 + clamp(side, -6, 6) / 20 ** 2, -0.045, 0.045)
        want = clamp(want, -0.105, 0.105)
        self.curve += clamp(0.5 * (want - self.curve), -0.014, 0.014)   # 갑자기 확 꺾지 않음
        self.sent.append((t, self.curve))
        self.learn(t)
        if self.start is None:
            self.start = t
        slow = 1 - 0.35 * min(abs(self.curve) / 0.08, 1)
        speed = max(speed * slow, min(speed, 14))
        ratio = clamp(self.curve * cfg["track"] / 2 + self.bias, -0.85, 0.85)
        speed = min(speed, 100 / (1 + abs(ratio)))
        return speed, speed * ratio

    def stuck(self, t):
        """출발하고 4초가 지났는데도 최근 2.5초 동안 움직이지 않았는지"""
        a, b = self.at(t - 2.5), self.at(t)
        return bool(a and t - self.start > 4 and b[4] - a[4] < 1)

    def learn(self, t):
        a, b = self.at(t - 0.6), self.at(t)
        if a is None or b[0] - a[0] < 0.4 or b[4] - a[4] < 3:
            return
        real = math.radians(b[3] - a[3]) / (b[4] - a[4])
        asked = [c for s, c in self.sent if t - 0.72 <= s <= t - 0.12]
        if asked and max(abs(c) for c in asked) < 0.04:   # 커브에서는 늦은 반응을 잘못 배우므로 직선에서만
            error = sum(asked) / len(asked) - real
            self.bias = clamp(self.bias + 0.008 * error * cfg["track"] / 2, -0.12, 0.12)
