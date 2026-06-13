"""Shared QoS profiles for the Platoon stack.

A single place to define the quality-of-service contracts every package uses, so
publishers and subscribers always match. Mismatched QoS is one of the most common
reasons ROS 2 topics silently fail to connect; importing these constants avoids that.

Profiles
--------
SENSOR_QOS  : high-rate sensor streams (LiDAR, camera, pose). Best-effort delivery,
              keep-last with a short queue. Dropping an old frame is fine.
COMMAND_QOS : actuator and control commands. Reliable, keep-last; every command
              should arrive, but only the latest matters.
STATE_QOS   : slowly changing latched state (vehicle state, world model snapshot).
              Reliable + transient-local so a late subscriber immediately gets the
              current value instead of waiting for the next publish.
EVENT_QOS   : one-shot events (e-stop, join answers). Reliable, small queue.
"""

from rclpy.qos import (
    QoSProfile,
    QoSReliabilityPolicy,
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
)

SENSOR_QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.BEST_EFFORT,
    durability=QoSDurabilityPolicy.VOLATILE,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=5,
)

COMMAND_QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.RELIABLE,
    durability=QoSDurabilityPolicy.VOLATILE,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=10,
)

STATE_QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.RELIABLE,
    durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=1,
)

EVENT_QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.RELIABLE,
    durability=QoSDurabilityPolicy.VOLATILE,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=10,
)
