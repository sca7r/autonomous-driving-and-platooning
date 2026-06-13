import pytest
import rclpy
from rclpy.node import Node
from threading import Event
import time

from nav_msgs.msg import Path
from ackermann_msgs.msg import AckermannDrive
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
    node = rclpy.create_node("test_path_traj")
    yield node
    node.destroy_node()
    rclpy.shutdown()

def test_pathplanner_and_trajectoryplanner(test_node):
    """
    Integration Test:
    
    Precondition:
      - Nodes: ego_localization, pathplanner, trajectoryplanner, lead_vehicle, server,
        and communication_handler are running.
      - A rosbag file is playing that publishes `/pose_modelcars` containing vehicles with id 6 and id 7,
        with car id 6 placed behind car id 7.
    
    Test step:
      - Publish a `/vehicle_state` message with state_id=2 ('joining').
    
    Expected Results:
      1. The pathplanner publishes a path (on `/planned_path`) that contains at least two Positions.
      2. The trajectoryplanner publishes an Ackermann command (on `/ackermann_drive`) with a speed ≠ 0.0.
    """
    # Create a publisher for /vehicle_state
    state_publisher = test_node.create_publisher(State, '/vehicle_state', 10)
    # Create and publish a State message with id=2 (joining)
    state_msg = State()
    state_msg.id = 2
    for _ in range(3):  # Publish several times to ensure the message is seen
        state_publisher.publish(state_msg)
        rclpy.spin_once(test_node, timeout_sec=0.1)
    
    # Create listeners for the topics from pathplanner and trajectoryplanner.
    path_listener = TopicListener(test_node, "/planned_path", Path)
    ackermann_listener = TopicListener(test_node, "/ackermann_drive", AckermannDrive)
    
    test_node.get_logger().info("Waiting for messages on /planned_path and /ackermann_drive...")
    start_time = time.time()
    timeout = 10.0  # seconds
    while (not path_listener.data or not ackermann_listener.data) and (time.time() - start_time < timeout):
        rclpy.spin_once(test_node, timeout_sec=0.5)
    
    # Expected Result 1: Check that the path message was published and contains at least two positions.
    assert path_listener.data is not None, "No message received on /planned_path"
    num_positions = len(path_listener.data.poses)
    test_node.get_logger().info(f"Number of positions in planned path: {num_positions}")
    assert num_positions >= 2, f"Expected path to contain at least 2 positions, but got {num_positions}"
    
    # Expected Result 2: Check that the ackermann command message was published with a nonzero speed.
    assert ackermann_listener.data is not None, "No message received on /ackermann_drive"
    speed = ackermann_listener.data.speed
    test_node.get_logger().info(f"Ackermann command speed: {speed}")
    print(f"Ackermann command speed: {speed}")
    assert speed != 0.0, "Ackermann command speed is 0.0, expected nonzero speed"
