"""Qwen 으로 한국어 문장을 동작 목록으로 바꾸기"""
import json
import re
import urllib.error
import urllib.request

from self_drive.common import cfg, places, ro

ACTIONS = {
    # 이름: (단위, 최소, 최대)
    "goto": None, "follow": None, "stop": None, "next_left": None, "next_right": None, "where": None,
    "status": None, "slower": None, "faster": None,
    "forward": ("cm", 1, 300), "backward": ("cm", 1, 100),
    "turn_left": ("도", 1, 360), "turn_right": ("도", 1, 360),
    "speed": ("%", 10, 100), "wait": ("초", 0.1, 60),
}
SCHEMA = {
    "type": "object", "required": ["steps", "reply"],
    "properties": {
        "reply": {"type": "string"},
        "steps": {"type": "array", "maxItems": 8, "items": {
            "type": "object", "required": ["action", "value"],
            "properties": {"action": {"type": "string", "enum": list(ACTIONS)},
                           "value": {"type": "number"},
                           "place": {"type": "string"}}}},
    },
}
SYSTEM = """목적지: {left}(갈림길 왼쪽), {right}(갈림길 오른쪽).
너는 자율주행 로봇의 명령 변환기다. 한국어 문장을 JSON 동작 목록으로 바꾼다.
goto: 목적지로 가기. place에 목적지 이름을 넣는다. follow: 목적지 없이 선을 따라 주행(출발). stop: 정지.
next_left / next_right: 다음 갈림길에서 왼쪽 / 오른쪽. where: 지금 위치 묻기.
status: 현재 상태나 속도 묻기. slower / faster: 값을 말하지 않고 속도를 줄이기 / 높이기.
forward / backward: 앞 / 뒤로 cm. turn_left / turn_right: 제자리에서 도.
speed: 속도 %. wait: 초. 값이 필요 없는 동작의 value는 0.
규칙: 말한 순서대로, 말한 것만 넣는다. 1m는 100cm, 한 바퀴는 360도. 돌라고만 하면 90도.
주행 명령이 아니거나 모르겠으면 steps를 비우고 reply에 짧게 답한다."""
EXAMPLES = [
    ("{left_ro} 가줘", [("goto", "{left}")]),
    ("{right}까지 데려다줘", [("goto", "{right}")]),
    ("속도 60으로 {right_ro} 가자", [("speed", 60), ("goto", "{right}")]),
    ("출발해", [("follow", 0)]),
    ("선 따라 가다가 갈림길에서 왼쪽으로 가", [("next_left", 0), ("follow", 0)]),
    ("다음 갈림길은 오른쪽이야", [("next_right", 0)]),
    ("앞으로 30cm 가고 오른쪽으로 돌아", [("forward", 30), ("turn_right", 90)]),
    ("뒤로 20센치 갔다가 3초 쉬고 다시 선 따라가", [("backward", 20), ("wait", 3), ("follow", 0)]),
    ("왼쪽으로 45도 돌아", [("turn_left", 45)]),
    ("속도 50으로 출발", [("speed", 50), ("follow", 0)]),
    ("지금 어디야?", [("where", 0)]),
    ("지금 상태가 어때?", [("status", 0)]),
    ("좀 천천히 가줘", [("slower", 0)]),
    ("안녕", "안녕하세요! 무엇을 할까요?"),
]
STOP_WORDS = re.compile(r"멈춰|멈처|멈추|정지|스톱|스탑|그만|stop|서라|세워", re.I)
LATER_WORDS = re.compile(r"다가|표지판|까지|(초|cm|센치|도|고)\s*(뒤|후)|나서|그리고|않|지\s*마|말고")


def numbers(text):
    """문장에 나온 숫자. 1m 는 100 도 함께 인정"""
    found = set()
    for n, unit in re.findall(r"(\d+(?:\.\d+)?)\s*(m\b|미터|m(?=[가-힣]))?", text):
        found.add(float(n) * (100 if unit else 1))
    for word, value in {"반 바퀴": 180, "반바퀴": 180, "한 바퀴": 360, "한바퀴": 360}.items():
        if word in text:
            found.add(float(value))
    return found


def fill(text):
    """예시 문장에 지금 정해진 목적지 이름 넣기"""
    a, b = cfg["place_left"], cfg["place_right"]
    for k, v in {"{left}": a, "{right}": b, "{left_ro}": ro(a), "{right_ro}": ro(b)}.items():
        text = text.replace(k, v)
    return text


def asked_place(text):
    """가 달라고 한 목적지. 확실할 때만 이름을 돌려줌"""
    names = [p for p in places() if p in text]
    if len(names) != 1 or re.search(r"말고|않|지\s*마|안\s*가|못", text):
        return None
    rest = re.sub(re.escape(names[0]) + r"(가|이|는|은|를|을)?(?=\s|$)", " ", text)
    return names[0] if re.search(r"가|갈|데려|이동|출발|향해|안내|태워", rest) else None


def check(text, steps):
    """AI 가 만든 동작이 문장과 맞는지 검사. 이상하면 이유를 돌려줌"""
    names = [n for n, _ in steps]
    goals = [v for n, v in steps if n == "goto"]
    place = asked_place(text)
    if goals != ([place] if place else []):
        return "목적지가 다름"
    if "goto" in names and names[-1] != "goto":
        return "목적지로 가기는 마지막이어야 함"
    said = numbers(text)
    used = {v for n, v in steps if ACTIONS[n]}
    if used - said - {90.0}:
        return "말하지 않은 숫자가 들어감"
    if 90.0 in used - said and not any(n.startswith("turn") and v == 90 for n, v in steps):
        return "말하지 않은 숫자가 들어감"
    if said - used:
        return "말한 숫자가 빠짐"
    left = any(n in ("next_left", "turn_left") for n in names)
    right = any(n in ("next_right", "turn_right") for n in names)
    if ("왼" in text or "좌회전" in text) != left or ("오른" in text or "우회전" in text) != right:
        return "왼쪽/오른쪽이 다름"
    if ("backward" in names) != bool(re.search(r"뒤로|후진", text)):
        return "앞/뒤가 다름"
    if "갈림길" in text and not any(n.startswith("next") for n in names):
        return "갈림길 방향이 빠짐"
    if "갈림길" not in text and any(n.startswith("next") for n in names):
        return "갈림길 말이 없는데 들어감"
    if "stop" in names:
        return "정지는 따로 말해야 함"
    if "follow" in names[:-1] and any(n in ("forward", "backward", "turn_left", "turn_right", "wait")
                                      for n in names[names.index("follow") + 1:]):
        return "선 따라가기 뒤에는 다른 동작을 할 수 없음"
    return None


class Qwen:
    URL = "http://127.0.0.1:11434"

    def __init__(self):
        self.model, self.cpu = None, False
        self.open = urllib.request.build_opener(urllib.request.ProxyHandler({})).open

    def call(self, path, data=None, timeout=10):
        body = None if data is None else json.dumps(data).encode()
        req = urllib.request.Request(self.URL + path, body, {"Content-Type": "application/json"})
        try:
            with self.open(req, timeout=timeout) as r:
                return json.load(r)
        except urllib.error.HTTPError as e:
            raise RuntimeError("Ollama 오류 %d: %s" % (e.code, e.read().decode(errors="replace")[:200]))
        except (OSError, ValueError) as e:
            raise RuntimeError("Ollama 에 연결할 수 없습니다 (%s). 'ollama list' 로 확인하세요" % e)

    def choose(self):
        if self.model is None:
            found = [m for m in self.call("/api/tags").get("models", [])
                     if "qwen" in m["name"].lower() and "embed" not in m["name"].lower()
                     and m.get("size", 0) < 4e9]
            if not found:
                raise RuntimeError("Qwen 모델이 없습니다. 'ollama pull qwen2.5:1.5b' 로 받으세요")
            self.model = max(found, key=lambda m: m.get("size", 0))["name"]
        return self.model

    def chat(self, messages):
        data = {"model": self.choose(), "messages": messages, "stream": False, "format": SCHEMA,
                "keep_alive": "30m", "options": {"temperature": 0, "num_ctx": 2048, "num_predict": 300}}
        if self.cpu:
            data["options"]["num_gpu"] = 0
        try:
            return self.call("/api/chat", data, 90)["message"]["content"]
        except RuntimeError as e:
            if self.cpu or "오류 5" not in str(e):
                raise
            self.cpu = True                  # GPU 메모리 오류면 CPU 로 다시 시도
            data["options"]["num_gpu"] = 0
            return self.call("/api/chat", data, 90)["message"]["content"]

    def plan(self, text):
        """(동작 목록, 대답)"""
        messages = [{"role": "system", "content": fill(SYSTEM)}]
        for q, a in EXAMPLES:
            steps = [] if isinstance(a, str) else [
                {"action": n, "value": 0, "place": fill(v)} if n == "goto" else {"action": n, "value": v}
                for n, v in a]
            messages += [{"role": "user", "content": fill(q)},
                         {"role": "assistant", "content": json.dumps(
                             {"reply": a if isinstance(a, str) else "", "steps": steps}, ensure_ascii=False)}]
        messages.append({"role": "user", "content": text})
        why = ""
        for _ in range(2):
            content = self.chat(messages)
            try:
                raw = json.loads(content)
                steps = []
                for s in raw["steps"]:
                    name, value = s["action"], float(s.get("value", 0))
                    if name == "goto":
                        value = s.get("place")
                        if value not in places():
                            raise ValueError("목적지는 %s 중 하나" % ", ".join(places()))
                    if ACTIONS[name]:
                        unit, low, high = ACTIONS[name]
                        if not low <= value <= high:
                            raise ValueError("%s 값은 %g~%g%s 사이여야 함" % (name, low, high, unit))
                    steps.append((name, value))
                if not steps:
                    return [], str(raw.get("reply") or "무슨 뜻인지 잘 모르겠습니다")
                why = check(text, steps)
                if why is None:
                    return steps, ""
            except (ValueError, KeyError, TypeError) as e:
                why = str(e)
            messages += [{"role": "assistant", "content": content},
                         {"role": "user", "content": "틀렸다: %s. 다시 바꿔라: %s" % (why, text)}]
        return [], "정확히 알아듣지 못해 움직이지 않았습니다 (%s). 짧게 나눠서 말해 주세요" % why


LABEL = {"goto": "목적지 %s", "follow": "선 따라가기", "next_left": "다음 갈림길 왼쪽", "next_right": "다음 갈림길 오른쪽",
         "forward": "앞으로 %gcm", "backward": "뒤로 %gcm", "turn_left": "왼쪽으로 %g도",
         "turn_right": "오른쪽으로 %g도", "speed": "속도 %g%%", "wait": "%g초 대기", "where": "위치 확인",
         "status": "상태 확인", "slower": "속도 줄이기", "faster": "속도 높이기"}
