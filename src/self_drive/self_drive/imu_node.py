"""BNO055 방향 센서의 yaw 를 /imu/yaw 로 보냄 (i2c-7)"""
from rclpy.node import Node
from std_msgs.msg import Float32

from self_drive.common import LATEST, add_path, run, send


class ImuNode(Node):
    def __init__(self):
        super().__init__("imu_node")
        add_path("bno055.py")
        self.imu, self.skip = None, 0
        self.publisher = self.create_publisher(Float32, "/imu/yaw", LATEST)
        self.create_timer(0.02, self.timer_callback)

    def timer_callback(self):
        if self.skip > 0:
            self.skip -= 1
            return
        try:
            if self.imu is None:
                from bno055 import BNO055
                self.imu = BNO055(bus=7)
                self.get_logger().info("방향 센서 연결됨")
            yaw = float(self.imu.euler[0])
        except Exception as e:
            self.get_logger().error("방향 센서 오류 (3초 뒤 다시 시도): %r" % e)
            self.imu, self.skip = None, 150
            return
        send(self.publisher, Float32(data=yaw))


def main(args=None):
    run(ImuNode, args)
