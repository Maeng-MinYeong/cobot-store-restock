"""키오스크와 Top View의 정지 요구를 합쳐 진행 중인 두산 동작을 일시정지한다."""
import time

from dsr_msgs2.srv import GetRobotState, MovePause, MoveResume
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool
from store_robot_interfaces.msg import HandObservation

from store_robot.ros_util import spin


class HandWatch:
    max_gap_ns = 500_000_000
    clear_ns = 1_000_000_000

    def __init__(self):
        self.enabled = False
        self.reset(0)

    def reset(self, stamp):
        self.after = stamp
        self.last = None
        self.clear_since = None

    def observe(self, stamp, now, present):
        if not self.enabled or stamp <= self.after or not 0 <= now - stamp <= self.max_gap_ns:
            return
        if self.last is not None and stamp <= self.last:
            return
        if present:
            self.clear_since = None
        elif self.clear_since is None or self.last is None or stamp - self.last > self.max_gap_ns:
            self.clear_since = stamp
        self.last = stamp

    def state(self, now):
        if not self.enabled:
            return 'OFF'
        if self.last is None or not 0 <= now - self.last <= self.max_gap_ns:
            return 'WAITING'
        if self.clear_since is None:
            return 'HAND'
        return 'CLEAR' if self.last - self.clear_since >= self.clear_ns else 'CLEARING'


class Safety(Node):
    def __init__(self):
        super().__init__('safety')
        self.declare_parameter('require_kiosk', True)
        self.declare_parameter('timeout_s', 3.0)
        self.declare_parameter('clear_s', 3.0)
        ns = self.declare_parameter('robot_ns', '/dsr01').value
        self.clients_by_op = {
            'state': self.create_client(GetRobotState, ns + '/system/get_robot_state'),
            'pause': self.create_client(MovePause, ns + '/motion/move_pause'),
            'resume': self.create_client(MoveResume, ns + '/motion/move_resume'),
        }
        self.pending = None
        self.paused = False
        self.off_held = False
        self.hand = HandWatch()
        self.hand_status = None
        self.hold = None
        self.person = False
        self.last_msg = None
        self.last_seen = float('-inf')
        self.pub = self.create_publisher(Bool, '/safety/hold', 1)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.enabled_pub = self.create_publisher(Bool, '/safety/hand_enabled', latched)
        self.status_pub = self.create_publisher(String, '/safety/hand_status', latched)
        self.enabled_pub.publish(Bool(data=False))
        self.create_service(SetBool, '/safety/set_hand_detection', self.toggle_hand)
        self.create_subscription(Bool, '/store/person_present', self.on_person, 1)
        self.create_subscription(HandObservation, '/vision/table_hand', self.on_hand, 1)
        # 기본 mutually-exclusive 그룹. 제어기 응답은 비동기로 처리해 감지 콜백을 막지 않는다.
        self.create_timer(.1, self.tick)

    def toggle_hand(self, req, res):
        if req.data != self.hand.enabled:
            if not req.data and self.hand.state(self.get_clock().now().nanoseconds) != 'CLEAR':
                self.off_held = self.paused or (self.pending is not None and self.pending[0] == 'pause')
            if req.data:
                self.off_held = False
            self.hand.enabled = req.data
            self.hand.reset(self.get_clock().now().nanoseconds)
            self.enabled_pub.publish(Bool(data=req.data))
        self.tick()
        res.success, res.message = True, '손 감지 켜짐' if req.data else '손 감지 꺼짐'
        return res

    def on_hand(self, msg):
        if msg.header.frame_id != 'top_view_color_optical_frame':
            return
        self.hand.observe(Time.from_msg(msg.header.stamp).nanoseconds, self.get_clock().now().nanoseconds, msg.in_roi)
        if msg.in_roi:
            self.tick()

    def on_person(self, msg):
        now = time.monotonic()
        self.last_msg = now
        self.person = msg.data
        if msg.data:
            self.last_seen = now
            self.tick()

    def send(self, op):
        client = self.clients_by_op[op]
        if client.service_is_ready():
            self.pending = (op, client.call_async(client.srv_type.Request()), time.monotonic())
        else:
            self.get_logger().warning(f'{op} 서비스 연결 대기', throttle_duration_sec=2.)

    def tick(self):
        now = time.monotonic()
        status = 'OFF_HELD' if self.off_held else self.hand.state(self.get_clock().now().nanoseconds)
        if status != self.hand_status:
            self.status_pub.publish(String(data=status))
            self.hand_status = status
        stale = self.get_parameter('require_kiosk').value and (
            self.last_msg is None or now - self.last_msg > self.get_parameter('timeout_s').value)
        blocked = (status not in ('OFF', 'CLEAR') or stale or self.person
                   or now - self.last_seen < self.get_parameter('clear_s').value)

        if self.pending is not None:
            op, future, sent = self.pending
            if future.done():
                self.pending = None
                try:
                    reply = future.result()
                    if not reply.success:
                        raise RuntimeError('제어기가 명령을 거부함')
                    if op == 'state':
                        if blocked and reply.robot_state == 2 and not self.paused:  # MOVING
                            self.send('pause')
                        elif self.paused and not blocked:
                            if reply.robot_state in (1, 2):
                                self.send('resume')
                            else:
                                # 제어기 보호정지/비상정지는 별도로 해제해야 한다.
                                self.paused = False
                    elif op in ('pause', 'resume'):
                        self.paused = op == 'pause'
                except Exception as exc:
                    self.get_logger().warning(f'{op} 응답 오류: {exc}', throttle_duration_sec=1.)
            elif now - sent > 1.:
                self.get_logger().warning(f'{op} 응답 대기 중', throttle_duration_sec=2.)
                if op == 'state':  # 조회만 재시도. 전송된 동작 명령은 뒤늦게 실행될 수 있다.
                    self.clients_by_op[op].remove_pending_request(future)
                    self.pending = None

        in_flight = self.pending is not None and self.pending[0] in ('pause', 'resume')
        hold = bool(blocked or self.paused or in_flight)
        if self.hold != hold:
            self.get_logger().info('작업 일시정지' if hold else '작업 가능')
        self.hold = hold
        self.pub.publish(Bool(data=hold))
        if self.pending is None:
            if blocked != self.paused:
                self.send('state')


def main():
    spin(Safety)
