"""World Model node.

The World Model is the single integration point between perception and the rest of
the stack. Perception nodes each publish one fact on their own topic; the world model
subscribes to all of them, keeps the latest value of each, and republishes one
coherent snapshot on ``/world_model/state``. Decision and safety read that snapshot
instead of subscribing to a dozen raw topics, which keeps them decoupled from the
individual sensors.

It is implemented as a **managed (lifecycle) node** so the bring-up sequence can
configure it, activate it once its inputs are ready, and deactivate it cleanly. While
active it also:

* derives ``/world_model/obstacle_ahead`` (a debounced version of ``/obstacle``) so a
  single noisy frame does not trip the safety layer, and
* publishes a heartbeat for the diagnostics aggregator and Safety Supervisor.

Inputs (latest-value cache)
---------------------------
* ``/ego_pose``            geometry_msgs/PoseStamped  — ego pose
* ``/ego_lat_lon``         platoon_msgs/EgoLatLon     — georeferenced ego position
* ``/obstacle``            std_msgs/Bool              — raw obstacle flag
* ``/numberplate``         std_msgs/String            — plate of the vehicle ahead
* ``/vehicle_state``       yasmin_msgs/State (id)     — current FSM state
* ``/filtered_vehicles_enu`` geometry_msgs/PoseArray  — neighbour positions

Outputs
-------
* ``/world_model/state``         std_msgs/String (JSON snapshot, latched)
* ``/world_model/obstacle_ahead`` std_msgs/Bool (debounced)
"""

import json

import rclpy
from rclpy.lifecycle import Node as LifecycleNode
from rclpy.lifecycle import State, TransitionCallbackReturn

from std_msgs.msg import String, Bool
from geometry_msgs.msg import PoseStamped, PoseArray
from platoon_msgs.msg import EgoLatLon

from platoon_common import SENSOR_QOS, STATE_QOS, EVENT_QOS, Heartbeat


class WorldModelNode(LifecycleNode):
    def __init__(self):
        super().__init__('world_model')
        # Parameters
        self.declare_parameter('publish_period_s', 0.1)
        self.declare_parameter('obstacle_debounce_frames', 3)
        self.declare_parameter('heartbeat_period_s', 1.0)

        # Latest-value cache
        self._ego_pose = None
        self._ego_latlon = None
        self._obstacle_raw = False
        self._obstacle_streak = 0
        self._obstacle_ahead = False
        self._numberplate = ''
        self._vehicle_state = 0
        self._neighbours = []

        # Created on configure
        self._subs = []
        self._state_pub = None
        self._obstacle_pub = None
        self._timer = None
        self._heartbeat = None

    # --- lifecycle transitions -------------------------------------------------
    def on_configure(self, state: State) -> TransitionCallbackReturn:
        self._state_pub = self.create_publisher(String, '/world_model/state', STATE_QOS)
        self._obstacle_pub = self.create_publisher(
            Bool, '/world_model/obstacle_ahead', EVENT_QOS)

        self._subs = [
            self.create_subscription(PoseStamped, '/ego_pose', self._on_ego_pose, SENSOR_QOS),
            self.create_subscription(EgoLatLon, '/ego_lat_lon', self._on_latlon, SENSOR_QOS),
            self.create_subscription(Bool, '/obstacle', self._on_obstacle, EVENT_QOS),
            self.create_subscription(String, '/numberplate', self._on_plate, 10),
            self.create_subscription(PoseArray, '/filtered_vehicles_enu',
                                     self._on_neighbours, SENSOR_QOS),
        ]
        # vehicle_state uses yasmin_msgs/State; import lazily so the package still
        # configures even if that interface is unavailable in a stripped build.
        try:
            from yasmin_msgs.msg import State as StateMsg
            self._subs.append(
                self.create_subscription(StateMsg, '/vehicle_state',
                                         self._on_vehicle_state, STATE_QOS))
        except Exception:  # pragma: no cover
            self.get_logger().warn('yasmin_msgs not available; /vehicle_state not tracked.')

        self.get_logger().info('World model configured.')
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state: State) -> TransitionCallbackReturn:
        period = self.get_parameter('publish_period_s').value
        hb = self.get_parameter('heartbeat_period_s').value
        self._timer = self.create_timer(period, self._publish_snapshot)
        self._heartbeat = Heartbeat(self, period_s=hb)
        self.get_logger().info('World model active.')
        return super().on_activate(state)

    def on_deactivate(self, state: State) -> TransitionCallbackReturn:
        if self._timer is not None:
            self._timer.cancel()
            self._timer = None
        self.get_logger().info('World model deactivated.')
        return super().on_deactivate(state)

    def on_cleanup(self, state: State) -> TransitionCallbackReturn:
        self._subs.clear()
        self._state_pub = None
        self._obstacle_pub = None
        return TransitionCallbackReturn.SUCCESS

    # --- callbacks -------------------------------------------------------------
    def _on_ego_pose(self, msg: PoseStamped):
        p = msg.pose.position
        self._ego_pose = {'x': p.x, 'y': p.y, 'z': p.z}

    def _on_latlon(self, msg: EgoLatLon):
        self._ego_latlon = {'lat': msg.latitude, 'lon': msg.longitude, 'alt': msg.altitude}

    def _on_obstacle(self, msg: Bool):
        self._obstacle_raw = bool(msg.data)
        # debounce: only flip the reported flag after N consistent frames
        n = int(self.get_parameter('obstacle_debounce_frames').value)
        if self._obstacle_raw:
            self._obstacle_streak = min(self._obstacle_streak + 1, n)
        else:
            self._obstacle_streak = max(self._obstacle_streak - 1, 0)
        self._obstacle_ahead = self._obstacle_streak >= n
        out = Bool()
        out.data = self._obstacle_ahead
        if self._obstacle_pub is not None:
            self._obstacle_pub.publish(out)

    def _on_plate(self, msg: String):
        self._numberplate = msg.data

    def _on_vehicle_state(self, msg):
        self._vehicle_state = int(msg.id)

    def _on_neighbours(self, msg: PoseArray):
        self._neighbours = [{'x': p.position.x, 'y': p.position.y} for p in msg.poses]

    # --- snapshot --------------------------------------------------------------
    def _publish_snapshot(self):
        snapshot = {
            'ego_pose': self._ego_pose,
            'ego_latlon': self._ego_latlon,
            'obstacle_ahead': self._obstacle_ahead,
            'numberplate': self._numberplate,
            'vehicle_state': self._vehicle_state,
            'neighbours': self._neighbours,
            'stamp': self.get_clock().now().nanoseconds,
        }
        msg = String()
        msg.data = json.dumps(snapshot)
        self._state_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = WorldModelNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
