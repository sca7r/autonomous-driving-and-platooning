import pytest
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from lidar_obstacle_detector import LidarObstacleDetector
from rclpy.executors import SingleThreadedExecutor


@pytest.fixture
def node():
    """
    Pytest fixture to initialize and teardown the LidarObstacleDetector node.
    """
    rclpy.init()
    test_node = LidarObstacleDetector()
    yield test_node
    test_node.destroy_node()
    rclpy.shutdown()


def spin_until_message_received(executor, timeout_sec=1.0):
    """
    Spin the ROS2 executor until a timeout or a message is received.
    """
    from time import time
    start_time = time()
    while time() - start_time < timeout_sec:
        executor.spin_once(timeout_sec=0.1)


def test_empty_ranges(node):
    """
    Test case: When LaserScan ranges are empty.
    """
    msg = LaserScan()
    msg.ranges = []  # Simulate no range data
    received_messages = []

    def callback(msg):
        received_messages.append(msg.data)

    node.create_subscription(Bool, '/obstacle', callback, qos_profile_sensor_data)
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    # Publish mock message
    node.scan_callback(msg)
    spin_until_message_received(executor)

    assert received_messages == [False], "Expected False when ranges are empty."


def test_obstacle_within_range(node):
    """
    Test case: Obstacle is detected within the threshold range.
    """
    msg = LaserScan()
    msg.ranges = [10.0] * 360  # Default all ranges to far away
    msg.angle_increment = 0.01
    msg.ranges[180] = 0.4  # Simulate an obstacle within the threshold range
    received_messages = []

    def callback(msg):
        received_messages.append(msg.data)

    node.create_subscription(Bool, '/obstacle', callback, qos_profile_sensor_data)
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    node.scan_callback(msg)
    spin_until_message_received(executor)

    assert received_messages == [True], "Expected True when obstacle is within range."


def test_no_obstacle_beyond_range(node):
    """
    Test case: Obstacle is beyond the distance threshold.
    """
    msg = LaserScan()
    msg.ranges = [10.0] * 360
    msg.angle_increment = 0.01
    msg.ranges[180] = 1.0  # Beyond the threshold
    received_messages = []

    def callback(msg):
        received_messages.append(msg.data)

    node.create_subscription(Bool, '/obstacle', callback, qos_profile_sensor_data)
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    node.scan_callback(msg)
    spin_until_message_received(executor)

    assert received_messages == [False], "Expected False when obstacle is beyond range."


def test_obstacle_at_threshold(node):
    """
    Test case: Obstacle at exactly the distance threshold.
    """
    msg = LaserScan()
    msg.ranges = [10.0] * 360
    msg.angle_increment = 0.01
    msg.ranges[180] = 0.8  # Exactly at the threshold
    received_messages = []

    def callback(msg):
        received_messages.append(msg.data)

    node.create_subscription(Bool, '/obstacle', callback, qos_profile_sensor_data)
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    node.scan_callback(msg)
    spin_until_message_received(executor)

    assert received_messages == [True], "Expected True when obstacle is at threshold."


def test_obstacle_at_edge_of_cone(node):
    """
    Test case: Obstacle at the edge of the detection cone.
    """
    msg = LaserScan()
    msg.ranges = [10.0] * 360
    msg.angle_increment = 0.01
    msg.ranges[90] = 0.3  # Obstacle within range at the edge of the cone
    received_messages = []

    def callback(msg):
        received_messages.append(msg.data)

    node.create_subscription(Bool, '/obstacle', callback, qos_profile_sensor_data)
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    node.scan_callback(msg)
    spin_until_message_received(executor)

    assert received_messages == [True], "Expected True when obstacle is at the edge of the cone."

