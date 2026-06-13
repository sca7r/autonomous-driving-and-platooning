import pytest
import rclpy
from rclpy.node import Node
from threading import Event

from mocap_msgs.msg import RigidBodies
from geometry_msgs.msg import PoseStamped, TwistStamped
from platoon_msgs.msg import EgoLatLon
from v2x.msg import CAM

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
    node = rclpy.create_node("test_posemodelcars")
    yield node
    node.destroy_node()
    rclpy.shutdown()

def test_integration_platoon_system(test_node):
    """
    Integration Test:
    Validate that the nodes process the /pose_modelcars topic correctly
    and publish the expected outputs.
    """
    # Initialize listeners for all relevant topics
    pose_listener = TopicListener(test_node, "/ego_pose", PoseStamped)
    latlon_listener = TopicListener(test_node, "/ego_lat_lon", EgoLatLon)
    twist_listener = TopicListener(test_node, "/ego_twist", TwistStamped)
    cam_listener = TopicListener(test_node, "/CAM", CAM)  # From platoon_v2x_handler

    test_node.get_logger().info("Waiting for messages from nodes...")

    # Spin until all messages are received or timeout
    timeout = 10  # seconds
    start_time = test_node.get_clock().now().nanoseconds / 1e9
    while not (pose_listener.data and latlon_listener.data and twist_listener.data and cam_listener.data):
        rclpy.spin_once(test_node, timeout_sec=0.5)
        if (test_node.get_clock().now().nanoseconds / 1e9 - start_time) > timeout:
            break

    # Validate /ego_pose topic
    assert pose_listener.data is not None, "No message received on /ego_pose"

    # Validate /ego_twist topic
    assert twist_listener.data is not None, "No message received on /ego_twist"
    assert twist_listener.data.twist.linear.x is not None, "Invalid twist.linear.x data"

    # Validate /ego_lat_lon topic
    assert latlon_listener.data is not None, "No message received on /ego_lat_lon"

    # Validate /CAM topic
    assert cam_listener.data is not None, "No message received on /CAM"

    test_node.get_logger().info("All expected messages received and validated successfully.")

