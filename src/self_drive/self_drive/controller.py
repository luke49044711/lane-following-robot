"""주행 판단: 선 따라가기, 갈림길, 정지 표지판, 목적지, 거리·각도 동작 (ROS2 와 무관한 부분)"""
import math
import threading
import time

import numpy as np

from self_drive.common import DT, LIMITS, LOST_TIME, PAGE_TIMEOUT, W, cfg, clamp, places, ro, wrap
from self_drive.pursuit import LAG, Pursuit

TEE_CM = 30          # 갈림길 맞은편 선이 이만큼 가까워지면 돌 준비


class Controller:
    def __init__(self, vision, robot):
        self.vision, self.robot = vision, robot
        self.lock = threading.RLock()
        self.message = ""
        self.pursuit, self.follow_from = Pursuit(), 0.0
        self.quit = threading.Event()
        self.mode = "idle"               # idle, follow, hold
        self.steps, self.step = [], None # 하고 있는 동작
        self.after = "idle"              # 동작이 끝난 뒤의 상태
        self.message = "준비됐습니다"
        self.log, self.log_no = [], 0
        self.say("안녕하세요! 자율주행 어시스턴트입니다 (버전 3.9). 출발 / 긴급 정지 버튼을 누르거나 "
                 "\"%s 가줘\", \"멈춰\", \"현재 상태 알려줘\" 처럼 말해 주세요." % ro(cfg["place_left"]))
        self.path, self.path_id = [(0.0, 0.0)], 0
        self.events = []
        self.order = None                # 명령으로 정한 다음 갈림길 방향
        self.goal = None                 # 목적지 이름
        self.passed = False              # 갈림길을 지났는지
        self.passed_at = 0.0
        self.asked = False               # 갈림길에서 어디로 갈지 물어보고 멈췄는지
        self.sign_at = None              # 표지판을 본 시각. 이때부터 sign_wait 초 뒤에 멈춤
        self.tees = []                   # 갈림길 맞은편 선 [(본 시각, 선까지 갔을 때의 거리, 선에 수직인 방향)]
        self.next_dir = None             # 태그로 정한 다음 갈림길 방향
        self.tag_ready = self.sign_ready = True
        self.tag_seen = self.sign_seen = self.line_seen = 0.0
        self.hold_until = 0.0
        self.page = 0.0
        self.token = 0                   # 정지할 때마다 바뀜. 늦게 온 AI 계획을 버리는 용도
        self.thread = threading.Thread(target=self.loop)

    def say(self, text, who="로봇"):
        with self.lock:
            self.message = text if who == "로봇" else self.message
            self.log_no += 1
            self.log.append([self.log_no, who, text, time.strftime("%H:%M:%S")])
            self.log = self.log[-60:]

    # ----- 명령 -----
    def stop(self, why="정지했습니다"):
        with self.lock:
            self.token += 1
            self.mode, self.steps, self.step, self.after = "idle", [], None, "idle"
            self.order = self.next_dir = self.goal = None
            self.say(why)

    def run_steps(self, steps, token):
        with self.lock:
            if token != self.token:
                return False
            self.mode, self.step, self.after = "idle", None, "idle"
            queue = []
            for name, value in steps:
                if name == "follow":
                    self.after = "follow"
                    if not self.goal:
                        self.passed = False
                else:
                    queue.append((name, value))
            self.page = time.monotonic()
            self.steps = queue
            if not queue:
                self.begin(self.after)
            return True

    def go(self):
        with self.lock:
            if self.mode == "follow" or self.steps or self.step:
                return
            self.page = time.monotonic()
            self.passed = False              # 새로 출발하면 갈림길도 처음부터 (목적지가 없으면 갈림길에서 물어봄)
            self.begin("follow")

    def begin(self, mode):
        self.mode = mode
        if mode == "follow":
            self.line_seen = self.follow_from = time.monotonic()
            self.pursuit.restart()
            # 갈림길에서 물어보느라 멈췄다면 앞의 갈림길을 그대로 기억함 (차를 옮겼으면 방향이 달라져 버려짐)
            keep = self.asked and all(abs(wrap(t[2] - self.robot.heading)) < 45 for t in self.tees)
            self.tees, self.sign_at, self.asked = self.tees if keep else [], None, False
            self.say("선을 따라 출발합니다")

    def busy(self):
        return self.mode != "idle" or bool(self.steps) or self.step is not None

    def status(self):
        v = self.vision.out
        text = {"idle": "정지해 있습니다", "follow": "선을 따라 주행 중입니다",
                "hold": "정지 표지판 앞에서 멈춰 있습니다"}[self.mode]
        if self.step or self.steps:
            text = "명령한 동작을 하는 중입니다"
        way = self.order or self.next_dir
        return ("목적지는 %s. " % self.goal if self.goal else "") + "%s. 속도 설정은 %g%%, 보이는 선은 '%s'%s. %s." % (
            text, cfg["speed"], v["source"],
            ", 다음 갈림길은 %s" % ("왼쪽" if way == "left" else "오른쪽") if way else "", self.where())

    def change_speed(self, step):
        cfg["speed"] = clamp(cfg["speed"] + step, 20, 100)
        self.say("속도를 %g%%로 바꿨습니다" % cfg["speed"])

    def set_way(self, way):
        with self.lock:
            self.order = self.next_dir = way
        self.say("다음 갈림길에서 %s으로 가겠습니다" % ("왼쪽" if way == "left" else "오른쪽"))

    def where(self):
        r = self.robot
        names = ["앞", "오른쪽 앞", "오른쪽", "오른쪽 뒤", "뒤", "왼쪽 뒤", "왼쪽", "왼쪽 앞"]
        name = names[int(((r.heading % 360) + 22.5) // 45) % 8]
        return "출발점에서 오른쪽으로 %.0fcm, 앞으로 %.0fcm 떨어져 있고, 출발 방향 기준 %s(%.0f도)을 보고 있습니다" % (
            r.x, r.y, name, wrap(r.heading))

    def reset_map(self):
        with self.lock:
            r = self.robot
            r.x = r.y = r.heading = 0.0
            self.pursuit.restart()
            self.pursuit.poses.clear()
            self.path, self.events, self.path_id = [(0.0, 0.0)], [], self.path_id + 1
            self.tees, self.asked = [], False
            self.passed = False

    def at_start(self):
        """차를 출발선에 다시 놓았을 때"""
        if self.busy():
            self.say("움직이는 중입니다. 먼저 정지하세요")
            return
        self.reset_map()
        self.say("여기를 출발선으로 정했습니다. 어디로 갈까요?")

    def set_goal(self, place):
        with self.lock:
            if self.passed and self.mode != "idle":
                self.say("이미 갈림길을 지나왔습니다. 멈춘 뒤 차를 출발선에 놓고 다시 말해 주세요")
                return False
            if self.passed:                  # 갈림길을 지나 멈춘 뒤의 새 명령: 차를 출발선에 다시 놓은 것으로 봄
                self.reset_map()
            self.goal, self.next_dir = place, None
            self.order = places()[place]
        self.say("%s 가겠습니다. 갈림길에서 %s입니다" % (ro(place), "왼쪽" if self.order == "left" else "오른쪽"))
        return True

    def arrive(self):
        r, place = self.robot, self.goal
        self.events.append(["GOAL:" + place, round(r.x, 1), round(r.y, 1)])
        self.stop("%s에 도착했습니다!" % place)
        return 0, 0

    # ----- 제어 -----
    def loop(self):
        try:
            while not self.quit.is_set():
                tick = time.monotonic()
                try:
                    with self.lock:
                        self.robot.update()
                        r = self.robot
                        if math.hypot(r.x - self.path[-1][0], r.y - self.path[-1][1]) > 1:
                            self.path.append((round(r.x, 1), round(r.y, 1)))
                        self.pursuit.pose(r.time, r.x, r.y, r.heading, r.moved)
                        left, right = self.decide(time.monotonic())
                        r.drive(left, right)
                except Exception as e:
                    self.stop("오류로 정지: %r" % e)
                    try:
                        self.robot.sent = (1, 1)
                        self.robot.drive(0, 0)
                    except Exception as e2:
                        print("모터 정지 실패:", repr(e2))
                    self.quit.wait(0.5)
                self.quit.wait(max(0.001, DT - (time.monotonic() - tick)))
        finally:
            self.robot.pair.stop()

    def decide(self, now):
        if self.busy() and now - self.page > PAGE_TIMEOUT:
            self.stop("화면 연결이 끊겨 정지했습니다")
        v = self.vision.out
        if v["tag"]:
            self.tag_seen = now
        elif now - self.tag_seen > 2:
            self.tag_ready = True
        if v["sign"]:
            self.sign_seen = now
        elif now - self.sign_seen > 2:
            self.sign_ready = True
        if self.step or self.steps:
            return self.do_step(now, v)
        if self.mode == "hold":
            if now >= self.hold_until:
                self.begin("follow")
            return 0, 0
        if self.mode == "follow":
            return self.follow(now, v)
        return 0, 0

    def follow(self, now, v):
        if now - v["stamp"] > 0.5:
            self.stop("카메라 화면이 끊겨 정지했습니다")
            return 0, 0
        end = bool(self.goal)                # 목적지로 가는 중이면 표지판이 도착 지점
        if (end or self.sign_ready) and v["sign_n"] >= 3 and v["sign"] >= cfg["sign_area"] * (0.5 if end else 1) \
                and self.sign_at is None:
            self.sign_at = now               # 표지판을 처음 확실히 본 시각
        if self.sign_at is not None and now - self.sign_at >= cfg["sign_wait"]:
            self.sign_at, self.sign_ready = None, False
            self.events.append(["STOP", round(self.robot.x, 1), round(self.robot.y, 1)])
            if end and not self.passed:      # 갈림길을 못 알아보고 끝까지 온 경우: 도착이라고 하지 않음
                self.stop("갈림길을 알아보지 못하고 표지판까지 와서 멈췄습니다. 차를 출발선에 놓고 다시 말해 주세요")
                return 0, 0
            if end:
                return self.arrive()
            if cfg["sign_hold"] <= 0:
                self.stop("정지 표지판 앞에 멈췄습니다. 다시 가려면 명령해 주세요")
            else:
                self.mode, self.hold_until = "hold", now + cfg["sign_hold"]
                self.say("정지 표지판! %g초 멈춥니다" % cfg["sign_hold"])
            return 0, 0
        if cfg["use_tags"] and self.tag_ready and v["tag"] and v["tag_n"] >= 3 and v["tag"][1] >= cfg["tag_size"]:
            number = v["tag"][0]
            other = "right" if cfg["tag100"] == "left" else "left"
            way = self.order or (cfg["tag100"] if number == 100 else other)
            if way != self.next_dir:
                self.next_dir = way
                self.say("%d번 태그: 다음 갈림길에서 %s" % (number, "왼쪽" if way == "left" else "오른쪽"))
        gap = self.tee_gap(now)
        if gap is not None and gap < TEE_CM:
            if self.next_dir or self.order:
                return self.tee_junction()
            if not self.passed:
                self.asked = True
                self.stop("갈림길입니다. 어디로 갈까요? (%s / %s)" % (cfg["place_left"], cfg["place_right"]))
                return 0, 0
        if self.goal and self.passed and v["cross_n"] >= 2:
            return self.arrive()             # 길 끝을 막는 선이 보이면 도착
        if self.goal and self.passed and 0 < cfg["goal_cm"] <= self.robot.moved - self.passed_at:
            return self.arrive()
        if v["points"] >= 3 or self.pursuit.known_ahead() or self.sign_at is not None:   # 길이 보이거나, 방금 본 길이 앞에 남아 있을 때
            self.line_seen = now
        elif self.goal and self.passed and now - self.line_seen > 0.3:
            return self.arrive()             # 갈림길을 지나 길이 끝나면 도착
        elif now - self.line_seen > LOST_TIME:
            self.stop("선을 놓쳐 정지했습니다")
            return 0, 0
        speed, turn = self.pursuit.drive(now, max(cfg["speed"], 20))
        if self.pursuit.stuck(now):
            self.stop("힘을 더해도 바퀴가 움직이지 않아 정지했습니다. 속도를 올리거나 배터리를 확인하세요")
            return 0, 0
        return self.mix(speed, turn)

    def see(self, taken, d):
        """새 카메라 결과. taken: 사진을 찍은 시각"""
        if self.mode == "follow" and not self.step and not self.steps and taken > self.follow_from:
            self.pursuit.see(taken, d.get("ground") or [])
            base, tee = self.pursuit.at(taken - LAG), d.get("tee")
            if tee and base:
                self.tees = self.tees[-4:] + [(taken, base[4] + tee[0], base[3] + tee[1])]

    def tee_gap(self, now):
        """갈림길 맞은편 선까지 남은 거리(cm). 최근에 세 번 이상 비슷하게 보였을 때만"""
        self.tees = [t for t in self.tees if self.robot.moved < t[1]]   # 화면 아래로 사라져도 거리로 기억
        if len(self.tees) < 3:
            return None
        middle = float(np.median([t[1] for t in self.tees]))
        if sum(abs(t[1] - middle) < 4 for t in self.tees) < 3:
            return None
        return middle - self.robot.moved

    def tee_junction(self):
        """맞은편 선에 똑바로 다가가 길 한가운데에서 돌기"""
        way, (_, end, heading) = self.next_dir or self.order, self.tees[-1]
        go = max(0.0, end - cfg["lane_cm"] / 2 - cfg["tee_early"] - self.robot.moved)
        side = -90 if way == "left" else 90
        self.turn_to(way, [("go_to", (go, heading)), ("face", heading + side), ("wait", 0.4), ("search", 25)])
        return 0, 0

    @staticmethod
    def mix(speed, turn):
        """turn 이 + 면 오른쪽으로"""
        t = cfg["steer"] * turn
        return speed + t, speed - t

    def turn_to(self, way, steps):
        self.next_dir = self.order = None
        self.passed = True
        self.tag_ready, self.tag_seen = False, time.monotonic()
        self.events.append(["LEFT" if way == "left" else "RIGHT",
                            round(self.robot.x, 1), round(self.robot.y, 1)])
        self.say("갈림길: %s으로 돕니다" % ("왼쪽" if way == "left" else "오른쪽"))
        self.steps, self.after = steps, "follow"

    def do_step(self, now, v):
        r = self.robot
        if self.step is None:
            name, value = self.steps.pop(0)
            face = r.heading
            if name == "go_to":              # 정해진 방향을 보며 앞으로
                name, (value, face) = "move", value
            elif name == "face":             # 정해진 방향이 될 때까지 돌기
                name, value = "turn", value - r.heading
            self.step = {"name": name, "value": value, "time": now, "moved": r.moved,
                         "heading": face if name == "move" else r.heading, "best": 0.0, "best_time": now}
        s = self.step
        name, value, used = s["name"], s["value"], now - s["time"]
        done, out = False, (0, 0)
        if name == "wait":
            done = used >= value
            self.vision.lane.ref = W / 2     # 돌기 전에 보던 선은 잊고 새로 찾음
        elif name in ("move", "search"):
            gone = r.moved - s["moved"]
            left = abs(value) - abs(gone)
            if name == "search" and now - v["stamp"] < 0.3 and v["angle"] is not None and (
                    v["source"] == "양쪽 선" or abs(gone) > 8):
                done = True
            elif left <= 0.5:
                if name == "search":
                    self.stop("돌고 나서 선을 찾지 못해 정지했습니다")
                    return 0, 0
                done = True
            else:
                power = cfg["speed"] if left > 10 else max(cfg["speed"] * 0.7, min(cfg["speed"], 30))
                fix = clamp(1.0 * (s["heading"] - r.heading), -20, 20)
                out = self.mix(math.copysign(power, value), fix)
                progress = abs(gone)
        elif name == "turn":
            turned = r.heading - s["heading"]
            left = abs(value) - turned * math.copysign(1, value)
            done = left <= 2 + 0.17 * r.spin   # 관성으로 더 도는 만큼 미리 멈춤
            power = cfg["pivot"] * (0.6 if left > 25 else 0.4)
            out = self.mix(0, math.copysign(power, value))
            progress = abs(turned)
        if done:
            self.step = None
            if name == "search":
                self.passed_at = r.moved
            if not self.steps:
                self.begin(self.after)
                if self.mode == "idle":
                    self.say("명령을 마쳤습니다")
            return 0, 0
        if name != "wait":
            if progress > s["best"] + 1:
                s["best"], s["best_time"] = progress, now
            elif now - s["best_time"] > 2:
                self.stop("바퀴를 돌렸는데 움직임이 없어 정지했습니다")
                return 0, 0
        return out

    def snapshot(self, since_path, path_id, since_log):
        with self.lock:
            self.page = time.monotonic()
            v, r = self.vision.out, self.robot
            start = since_path if path_id == self.path_id else 0
            way = self.order or self.next_dir
            state = {"idle": "정지", "follow": "선 따라 주행 중", "hold": "표지판 앞에서 정지 중"}[self.mode]
            if self.step or self.steps:
                state = "동작 수행 중"
            return {
                "busy": self.busy(), "state": state, "message": self.message,
                "source": v["source"] if time.monotonic() - v["stamp"] < 1 else "카메라 멈춤",
                "angle": v["angle"],
                "offset": round(self.pursuit.offset, 1) if self.mode == "follow" else None, "tag": v["tag"], "sign": round(v["sign"], 1),
                "next": way, "goal": self.goal, "x": round(r.x, 1), "y": round(r.y, 1), "h": round(wrap(r.heading), 1),
                "imu": r.imu is not None, "wheels": r.sent,
                "path_id": self.path_id, "path_from": start, "path": self.path[start:],
                "events": self.events, "log": [m for m in self.log if m[0] > since_log],
                "cfg": {k: cfg[k] for k in list(LIMITS) + ["steer", "forward", "tag100", "use_tags", "place_left", "place_right"]},
                "quick": [ro(cfg["place_left"]) + " 가줘", ro(cfg["place_right"]) + " 가줘"],
            }
