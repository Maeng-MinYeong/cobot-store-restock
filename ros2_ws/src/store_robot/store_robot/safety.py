"""사람이 감지되면 로봇 일시정지"""
import time

from dsr_msgs2.srv import MovePause, MoveResume
from rclpy.node import Node
from std_msgs.msg import Bool

from store_robot.ros_util import CB, call, spin


class Safety(Node):
    def __init__(self):
        super().__init__('safety')
        self.declare_parameter('require_kiosk', True)
        self.declare_parameter('timeout_s', 3.0)
        self.declare_parameter('clear_s', 3.0)
        self.declare_parameter('robot_ns', '/dsr01')
        self.ns = self.get_parameter('robot_ns').value
        self.srv_clients = {}
        self.person = False
        self.last_msg = None
        self.last_seen = 0.0
        self.hold = None
        self.pub = self.create_publisher(Bool, '/safety/hold', 10)
        self.create_subscription(Bool, '/store/person_present', self.on_person, 10, callback_group=CB)
        self.create_timer(0.2, self.tick, callback_group=CB)

    def on_person(self, msg):
        now = time.monotonic()
        self.last_msg = now
        self.person = msg.data
        if msg.data:
            self.last_seen = now

    def tick(self):
        now = time.monotonic()
        stale = self.get_parameter('require_kiosk').value and (
            self.last_msg is None or now - self.last_msg > self.get_parameter('timeout_s').value)
        if stale or self.person:
            hold, why = True, '키오스크 신호 없음' if stale else '사람 감지'
        else:
            hold, why = now - self.last_seen < self.get_parameter('clear_s').value, '사람 떠난 뒤 대기'
        if hold != self.hold:
            self.hold = hold
            self.get_logger().info(f'{"정지" if hold else "재개"}: {why if hold else ""}')
            try:
                srv, name = (MovePause, '/motion/move_pause') if hold else (MoveResume, '/motion/move_resume')
                call(self, self.srv_clients, srv, self.ns + name, timeout=2.0)
            except RuntimeError as exc:
                self.get_logger().warn(str(exc))
        self.pub.publish(Bool(data=self.hold))


def main():
    spin(Safety)
