# 코드

`self_drive`는 ROS2 Humble 패키지입니다(3.9판). 빌드와 실행 방법은 [첫 화면의 README](../README.md)에 있습니다.

| 파일 | 하는 일 |
| --- | --- |
| `camera_node.py` | 카메라 화면 보내기 |
| `lane_node.py`, `detect.py` | 차선과 갈림길 찾기 |
| `sign_node.py` | 빨간 삼각형 정지 표지판 찾기 |
| `imu_node.py`, `odom_node.py` | 방향과 위치 계산 |
| `llm_node.py`, `language.py` | 말과 글로 된 명령 해석(Qwen) |
| `mission_node.py`, `controller.py` | 갈림길 회전, 도착, 안전 정지 판단 |
| `pursuit.py` | 차선 중앙을 따라가는 조향 계산 |
| `motor_node.py` | 바퀴 속도 맞추기 |
| `gui_node.py`, `page.py` | 웹 화면 |
| `tag_node.py` | AR 태그 찾기(지금은 사용 안 함) |
| `common.py` | 함께 쓰는 설정 |
