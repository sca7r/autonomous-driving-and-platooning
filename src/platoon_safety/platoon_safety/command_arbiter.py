"""Command arbiter.

The single writer of ``/ackermann_cmd``. Three sources may want to drive the vehicle;
the arbiter merges them by a fixed priority and forwards only the winner:

    priority 1 (highest)  /safety/override_cmd   safety override / e-stop
    priority 2            /cmd/manual            manual / teleop driver
    priority 3 (lowest)   /cmd/autonomous        autonomous trajectory tracking

Each source is considered "active" only if it has published within its freshness
window (``input_timeout_s``); a source that goes silent is ignored so a stale command
can never keep control. If ``/safety/estop`` is latched true, the arbiter publishes a
zero command regardless of any source. This guarantees the vehicle is always either
under the highest-priority active source or stopped.

This decouples controllers from the actuator: the longitudinal/lateral/trajectory
nodes publish on ``/cmd/autonomous`` and never touch ``/ackermann_cmd`` directly.
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool
from ackermann_msgs.msg import AckermannDrive

from platoon_common import COMMAND_QOS, EVENT_QOS, Heartbeat


class CommandArbiter(Node):
    def __init__(self):
        super().__init__('command_arbiter')
        self.declare_parameter('input_timeout_s', 0.5)
        self.declare_parameter('publish_period_s', 0.05)
        self.declare_parameter('heartbeat_period_s', 1.0)

        self._timeout = self.get_parameter('input_timeout_s').value
        self._estop = False
        # source -> (last_cmd, last_time)
        self._sources = {'safety': [None, 0.0], 'manual': [None, 0.0], 'autonomous': [None, 0.0]}
        # priority order, highest first
        self._priority = ['safety', 'manual', 'autonomous']

        self.create_subscription(AckermannDrive, '/safety/override_cmd',
                                 lambda m: self._on_cmd('safety', m), COMMAND_QOS)
        self.create_subscription(AckermannDrive, '/cmd/manual',
                                 lambda m: self._on_cmd('manual', m), COMMAND_QOS)
        self.create_subscription(AckermannDrive, '/cmd/autonomous',
                                 lambda m: self._on_cmd('autonomous', m), COMMAND_QOS)
        self.create_subscription(Bool, '/safety/estop', self._on_estop, EVENT_QOS)

        self._pub = self.create_publisher(AckermannDrive, '/ackermann_cmd', COMMAND_QOS)
        period = self.get_parameter('publish_period_s').value
        self.create_timer(period, self._tick)
        Heartbeat(self, period_s=self.get_parameter('heartbeat_period_s').value)
        self.get_logger().info('Command arbiter started.')

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_cmd(self, source: str, msg: AckermannDrive):
        self._sources[source] = [msg, self._now()]

    def _on_estop(self, msg: Bool):
        self._estop = bool(msg.data)

    def _fresh(self, source: str) -> bool:
        _, t = self._sources[source]
        return (self._now() - t) <= self._timeout

    def _tick(self):
        if self._estop:
            self._pub.publish(self._zero())
            return
        for source in self._priority:
            cmd, _ = self._sources[source]
            if cmd is not None and self._fresh(source):
                self._pub.publish(cmd)
                return
        # nothing active -> hold the vehicle stopped
        self._pub.publish(self._zero())

    @staticmethod
    def _zero() -> AckermannDrive:
        cmd = AckermannDrive()
        cmd.speed = 0.0
        cmd.steering_angle = 0.0
        return cmd


def main(args=None):
    rclpy.init(args=args)
    node = CommandArbiter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
