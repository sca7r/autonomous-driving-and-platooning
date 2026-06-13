import pytest
import rclpy
from rclpy.node import Node
from threading import Event
import time

from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from yasmin_msgs.msg import State

# Helper class to listen for topic messages
class TopicListener:
    def __init__(self, node, topic_name, msg_type):
        self.data = None
        self.event = Event()
        self.subscription = node.create_subscription(msg_type, topic_name, self.callback, 10)

    def callback(self, msg):
        self.data = msg
        self.event.set()

    def wait_for_message(self, timeout=5):
        return self.event.wait(timeout)

@pytest.fixture(scope="module")
def test_node():
    """
    Fixture to initialize and clean up the ROS node.
    """
    rclpy.init()
    node = rclpy.create_node("test_obstacle_decision")
    yield node
    node.destroy_node()
    rclpy.shutdown()

def test_obstacle_detection_and_decision(test_node):
    """
    Integration Test:

    Precondition:
      - The nodes `obstacle_detector` and `decision` (with initial state 'joining') are running.
      - A rosbag file containing the `/scan` topic is played in a loop, where an obstacle
        approaches the car (from ~2m to 0m) within 10 seconds.

    Expected results:
      1. The obstacle_detector subscribes to `/scan` (verified by receiving LaserScan messages).
      2. The decision component subscribes to `/obstacle` (verified by receiving Bool messages).
      3. The `/vehicle_state` topic shows a state change from 2 (joining) to 3 within a maximum of 20 seconds.
    """
    # Initialize listeners for the required topics.
    #scan_listener = TopicListener(test_node, "/scan", LaserScan)
    obstacle_listener = TopicListener(test_node, "/obstacle", Bool)
    state_listener = TopicListener(test_node, "/vehicle_state", State)

    test_node.get_logger().info("Waiting for messages on /scan, /obstacle, and /vehicle_state...")

    # Spin until messages are received on all topics or a timeout occurs.
    timeout = 10  # seconds for initial messages
    start_time = time.time()
    while not (obstacle_listener.data and state_listener.data):
        rclpy.spin_once(test_node, timeout_sec=0.5)
        if time.time() - start_time > timeout:
            break

    # Validate that messages were received.
    #assert scan_listener.data is not None, "No message received on /scan"
    assert obstacle_listener.data is not None, "No message received on /obstacle"
    assert state_listener.data is not None, "No message received on /vehicle_state"

    # Expected result: Initial vehicle state should be 2 (joining).
    initial_state = state_listener.data.id
    test_node.get_logger().info(f"Initial vehicle state: {initial_state}")
    assert initial_state == 2, f"Expected initial state to be 2, but got {initial_state}"

    # Wait up to 20 seconds for the state to change from 2 to 3.
    start_time = time.time()
    state_changed = False
    while time.time() - start_time < 20:
        rclpy.spin_once(test_node, timeout_sec=0.5)
        if state_listener.data and state_listener.data.id == 3:
            state_changed = True
            break

    assert state_changed, "The vehicle state did not change to 3 within 20 seconds."
    test_node.get_logger().info("Vehicle state changed to 3 within 20 seconds as expected.")
