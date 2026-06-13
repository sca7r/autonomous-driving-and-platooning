"""Heartbeat publishing and monitoring for liveness detection.

Every long-running node can publish a periodic heartbeat so the rest of the system
can tell whether it is alive. The Safety Supervisor and the diagnostics aggregator
consume these heartbeats; if a node stops publishing for longer than its timeout,
it is treated as failed and the supervisor can trigger a safe state.

Design
------
* `Heartbeat` runs a timer inside the owning node and publishes a `std_msgs/String`
  (the node name) on `/heartbeat/<node_name>` at a fixed period.
* `HeartbeatMonitor` subscribes to every `/heartbeat/*` topic it is told to watch,
  records the last-seen time, and reports which nodes are currently stale.

Both are deliberately dependency-light (only `std_msgs`) so any package can use them
without pulling in extra build dependencies.
"""

from std_msgs.msg import String


class Heartbeat:
    """Periodically publishes a liveness signal for the owning node."""

    def __init__(self, node, period_s: float = 1.0, topic_prefix: str = '/heartbeat'):
        self._node = node
        self._name = node.get_name()
        self._topic = f'{topic_prefix}/{self._name}'
        self._pub = node.create_publisher(String, self._topic, 10)
        self._timer = node.create_timer(period_s, self._tick)

    def _tick(self):
        msg = String()
        msg.data = self._name
        self._pub.publish(msg)

    @property
    def topic(self) -> str:
        return self._topic


class HeartbeatMonitor:
    """Tracks heartbeats from a set of watched nodes and flags stale ones."""

    def __init__(self, node, watched, timeout_s: float = 3.0,
                 topic_prefix: str = '/heartbeat'):
        self._node = node
        self._timeout_s = timeout_s
        self._last_seen = {}
        self._subs = []
        for name in watched:
            topic = f'{topic_prefix}/{name}'
            sub = node.create_subscription(
                String, topic,
                lambda msg, n=name: self._on_beat(n), 10)
            self._subs.append(sub)
            self._last_seen[name] = None

    def _now(self) -> float:
        return self._node.get_clock().now().nanoseconds * 1e-9

    def _on_beat(self, name: str):
        self._last_seen[name] = self._now()

    def stale_nodes(self):
        """Return the list of watched nodes whose heartbeat has timed out."""
        now = self._now()
        stale = []
        for name, t in self._last_seen.items():
            if t is None or (now - t) > self._timeout_s:
                stale.append(name)
        return stale

    def all_alive(self) -> bool:
        return not self.stale_nodes()
