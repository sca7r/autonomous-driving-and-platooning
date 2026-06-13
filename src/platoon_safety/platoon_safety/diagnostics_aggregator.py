"""Diagnostics aggregator.

Watches the heartbeats of the nodes that matter and republishes their liveness as a
standard ``diagnostic_msgs/DiagnosticArray`` on ``/diagnostics``. The Safety Supervisor
subscribes to that topic, so node failures become a first-class safety input rather
than something that has to be noticed by hand. Standard tools such as ``rqt_runtime_monitor``
also consume ``/diagnostics`` directly.

For each watched node it reports:

* ``OK``   — heartbeat seen within the timeout
* ``ERROR`` — heartbeat missing for longer than ``heartbeat_timeout_s``
"""

import rclpy
from rclpy.node import Node
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue

from platoon_common import HeartbeatMonitor


class DiagnosticsAggregator(Node):
    def __init__(self):
        super().__init__('diagnostics_aggregator')
        self.declare_parameter('publish_period_s', 1.0)
        self.declare_parameter('heartbeat_timeout_s', 3.0)
        self.declare_parameter(
            'watched_nodes',
            ['world_model', 'safety_supervisor', 'command_arbiter',
             'platoon_decision_component', 'platoon_ego_localization'])

        watched = list(self.get_parameter('watched_nodes').value)
        timeout = self.get_parameter('heartbeat_timeout_s').value
        self._watched = watched
        self._monitor = HeartbeatMonitor(self, watched, timeout_s=timeout)

        self._pub = self.create_publisher(DiagnosticArray, '/diagnostics', 10)
        self.create_timer(self.get_parameter('publish_period_s').value, self._publish)
        self.get_logger().info(f'Diagnostics aggregator watching {watched}.')

    def _publish(self):
        stale = set(self._monitor.stale_nodes())
        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        for name in self._watched:
            status = DiagnosticStatus()
            status.name = f'platoon/{name}'
            status.hardware_id = name
            if name in stale:
                status.level = DiagnosticStatus.ERROR
                status.message = 'no heartbeat'
            else:
                status.level = DiagnosticStatus.OK
                status.message = 'alive'
            status.values.append(KeyValue(key='heartbeat',
                                          value='stale' if name in stale else 'fresh'))
            arr.status.append(status)
        self._pub.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = DiagnosticsAggregator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
