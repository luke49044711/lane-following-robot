"""/user_text 의 한국어 문장을 Qwen(Ollama)으로 해석해 /command 로 보냄"""
import re
import threading
import time

from rclpy.node import Node
from std_msgs.msg import String

from self_drive.common import LATCHED, listen_settings, run, send_json
from self_drive.language import LATER_WORDS, STOP_WORDS, Qwen, asked_place, numbers


class LlmNode(Node):
    def __init__(self):
        super().__init__("llm_node")
        listen_settings(self)
        self.qwen, self.one = Qwen(), threading.Lock()
        self.qwen.URL = self.declare_parameter("ollama_url", Qwen.URL).value
        self.command_pub = self.create_publisher(String, "/command", 10)
        self.chat_pub = self.create_publisher(String, "/chat", LATCHED)
        self.create_subscription(String, "/user_text", self.text_callback, 10)

    def say(self, text, who="Qwen"):
        self.get_logger().info("[%s] %s" % (who, text))
        send_json(self.chat_pub, [who, text, time.strftime("%H:%M:%S")])

    def text_callback(self, msg):
        text = msg.data.strip()[:200]
        if not text:
            return
        stop = STOP_WORDS.search(text) and not LATER_WORDS.search(text)
        if stop:
            send_json(self.command_pub, {"a": "stop"})   # 정지는 AI 를 거치지 않고 바로
        self.say(text, "나")
        if stop:
            return
        quick = re.sub(r"[\s.!?~]", "", text)            # 자주 쓰는 짧은 명령은 AI 없이 바로
        for words, command in (
                (("출발", "출발해", "출발해줘"), {"a": "go"}),
                (("출발선에놓았어", "출발선이야"), {"a": "start_line"}),
                (("현재상태알려줘", "상태알려줘", "속도알려줘"), {"a": "status"}),
                (("속도줄여줘",), {"a": "speed_step", "v": -10}),
                (("속도높여줘",), {"a": "speed_step", "v": 10}),
                (("다음갈림길왼쪽",), {"a": "way", "v": "left"}),
                (("다음갈림길오른쪽",), {"a": "way", "v": "right"})):
            if quick in words:
                send_json(self.command_pub, command)
                return
        place = self.simple(text)
        if place:                            # "학교로 가줘" 는 AI 를 기다리지 않고 바로 출발
            send_json(self.command_pub, {"a": "steps", "steps": [("goto", place)], "asked": time.time()})
            return
        threading.Thread(target=self.work, args=(text, time.time()), daemon=True).start()

    @staticmethod
    def simple(text):
        """목적지로 가라는 말만 있으면 그 이름"""
        place = asked_place(text)
        extra = r"다가|갔다|고\s|돌|뒤로|왼|오른|속도|천천|빨리|빠르|느리|초|[?？]|까$|어때|있|왔|몇|얼마"
        return place if place and not numbers(text) and not re.search(extra, text) else None

    def work(self, text, asked):
        if not self.one.acquire(blocking=False):
            self.say("앞의 명령을 생각하는 중입니다")
            return
        try:
            steps, reply = self.qwen.plan(text)
        except RuntimeError as e:
            self.say(str(e))
            steps, reply = [], None
        finally:
            self.one.release()
        if steps:
            send_json(self.command_pub, {"a": "steps", "steps": steps, "asked": asked})
        elif reply:
            self.say(reply)


def main(args=None):
    run(LlmNode, args)
