"""Safety Supervisor.

A cross-cutting, managed (lifecycle) node that can preempt the whole stack. It does
not depend on the platooning state machine being in any particular state — that is the
point: a hazard must be handled the same way whether the vehicle is joining,
platooning, or idle.

It continuously evaluates three conditions and raises an emergency stop if any holds:

1. **Obstacle ahead** — ``/world_model/obstacle_ahead`` is true (already debounced by
   the world model).
2. **Neighbour too close** — the nearest neighbour in the world-model snapshot is
   within ``min_gap_m`` of the ego vehicle.
3. **Node failure** — a watched node has stopped sending heartbeats for longer than
   its timeout, reported via ``/diagnostics`` by the aggregator (or detected directly
   by the built-in HeartbeatMonitor as a fallback).

When tripped it:

* latches ``/safety/estop`` (Bool) true, and
* publishes a zero ``/safety/override_cmd`` (AckermannDrive), which the command arbiter
  always honours first.

The e-stop clears automatically once every condition is clear again, so the system can
resume after a transient hazard; a persistent fault keeps the vehicle stopped.
"""

import json

import rclpy
from rclpy.lifecycle import Node as LifecycleNode
from rclpy.lifecycle import State, TransitionCallbackReturn

from std_msgs.msg import String, Bool
from ackermann_msgs.msg import AckermannDrive
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus

from platoon_common import STATE_QOS, EVENT_QOS, COMMAND_QOS, Heartbeat, HeartbeatMonitor


class SafetySupervisor(LifecycleNode):
    def __init__(self):
        super().__init__('safety_supervisor')
        self.declare_parameter('min_gap_m', 0.4)
        self.declare_parameter('check_period_s', 0.05)
        self.declare_parameter('heartbeat_period_s', 1.0)
        self.declare_parameter('heartbeat_timeout_s', 3.0)
        self.declare_parameter('watched_nodes',
                               ['world_model', 'command_arbiter'])

        self._obstacle_ahead = False
        self._neighbour_violation = False
        self._diag_fault = False
        self._estopped = False

        self._estop_pub = None
        self._override_pub = None
        self._monitor = None
        self._timer = None

    # --- lifecycle -------------------------------------------------------------
    def on_configure(self, state: State) -> TransitionCallbackReturn:
        self._estop_pub = self.create_publisher(Bool, '/safety/estop', EVENT_QOS)
        self._override_pub = self.create_publisher(
            AckermannDrive, '/safety/override_cmd', COMMAND_QOS)

        self.create_subscription(Bool, '/world_model/obstacle_ahead',
                                 self._on_obstacle, EVENT_QOS)
        self.create_subscription(String, '/world_model/state',
                                 self._on_world_state, STATE_QOS)
        self.create_subscription(DiagnosticArray, '/diagnostics',
                                 self._on_diagnostics, 10)

        watched = list(self.get_parameter('watched_nodes').value)
        timeout = self.get_parameter('heartbeat_timeout_s').value
        self._monitor = HeartbeatMonitor(self, watched, timeout_s=timeout)
        self.get_logger().info('Safety supervisor configured.')
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state: State) -> TransitionCallbackReturn:
        period = self.get_parameter('check_period_s').value
        self._timer = self.create_timer(period, self._evaluate)
        Heartbeat(self, period_s=self.get_parameter('heartbeat_period_s').value)
        self.get_logger().info('Safety supervisor active.')
        return super().on_activate(state)

    def on_deactivate(self, state: State) -> TransitionCallbackReturn:
        if self._timer is not None:
            self._timer.cancel()
            self._timer = None
        return super().on_deactivate(state)

    # --- inputs ----------------------------------------------------------------
    def _on_obstacle(self, msg: Bool):
        self._obstacle_ahead = bool(msg.data)

    def _on_world_state(self, msg: String):
        try:
            snap = json.loads(msg.data)
        except (ValueError, TypeError):
            return
        ego = snap.get('ego_pose')
        neighbours = snap.get('neighbours') or []
        min_gap = self.get_parameter('min_gap_m').value
        violation = False
        if ego is not None:
            for n in neighbours:
                d = ((ego['x'] - n['x']) ** 2 + (ego['y'] - n['y']) ** 2) ** 0.5
                if d < min_gap:
                    violation = True
                    break
        self._neighbour_violation = violation

    def _on_diagnostics(self, msg: DiagnosticArray):
        fault = False
        for status in msg.status:
            if status.level == DiagnosticStatus.ERROR:
                fault = True
                break
        self._diag_fault = fault

    # --- evaluation ------------------------------------------------------------
    def _evaluate(self):
        node_fault = self._diag_fault or (not self._monitor.all_alive())
        should_stop = self._obstacle_ahead or self._neighbour_violation or node_fault

        if should_stop:
            self._override_pub.publish(self._zero())
        if should_stop != self._estopped:
            self._estopped = should_stop
            out = Bool()
            out.data = should_stop
            self._estop_pub.publish(out)
            reason = ('obstacle' if self._obstacle_ahead else
                      'neighbour_gap' if self._neighbour_violation else
                      'node_fault' if node_fault else 'clear')
            self.get_logger().warn(f'E-stop {"engaged" if should_stop else "released"} ({reason}).')

    @staticmethod
    def _zero() -> AckermannDrive:
        cmd = AckermannDrive()
        cmd.speed = 0.0
        cmd.steering_angle = 0.0
        return cmd


def main(args=None):
    rclpy.init(args=args)
    node = SafetySupervisor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
