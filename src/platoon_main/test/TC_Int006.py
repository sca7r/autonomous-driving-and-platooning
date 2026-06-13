import pytest
import rclpy
from rclpy.node import Node
from threading import Event
from geometry_msgs.msg import Pose, PoseStamped
from std_msgs.msg import String, Bool
from mocap_msgs.msg import RigidBodies
from geometry_msgs.msg import PoseStamped, TwistStamped
from platoon_msgs.msg import EgoLatLon, UserInputs, LvAnswer
from yasmin_msgs.msg import State
from nav_msgs.msg import Path
from ackermann_msgs.msg import AckermannDrive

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
    node = rclpy.create_node("test_platoon_nodes")
    yield node
    node.destroy_node()
    rclpy.shutdown()

def test_integration_platoon_components(test_node):
    """
    Integration Test:
    Validate behavior of platoon_ego_localization, platoon_decision_component, and platoon_pathplanner.
    """
    # Initialize listeners for expected topics
    pose_listener = TopicListener(test_node, "/ego_pose", PoseStamped)
    latlon_listener = TopicListener(test_node, "/ego_lat_lon", EgoLatLon)
    twist_listener = TopicListener(test_node, "/ego_twist", TwistStamped)
    vehicle_state_listener = TopicListener(test_node, "/vehicle_state", State)
    planned_path_listener = TopicListener(test_node, "/planned_path", Path)
    traj_listener = TopicListener(test_node, "/ackermann_drive", AckermannDrive)

    # Publishers to simulate preconditions
    request_list_pub = test_node.create_publisher(UserInputs, "/user_inputs", 10)
    lv_answer_pub = test_node.create_publisher(LvAnswer, "/lv_answer", 10)
    vacant_spot_pub = test_node.create_publisher(Pose, "/vacant_spot", 10)
   

    test_node.get_logger().info("Publishing preconditions...")

    # Publish preconditions
    ui_msg = UserInputs()
    ui_msg.request_list = True
    ui_msg.confirm_handover = True
    request_list_pub.publish(ui_msg)
    lv_msg = LvAnswer()
    lv_msg.accept = True
    lv_answer_pub.publish(lv_msg)


    # Publish a vacant spot with Pose (5,5,0)
    vacant_spot_msg = Pose()
    vacant_spot_msg.position.x = 5.0
    vacant_spot_msg.position.y = 5.0
    vacant_spot_msg.position.z = 0.0
    vacant_spot_pub.publish(vacant_spot_msg)


    test_node.get_logger().info("Waiting for components to process messages...")

    # Spin until all messages are received or timeout
    timeout = 10  # seconds
    start_time = test_node.get_clock().now().nanoseconds / 1e9
    while not (pose_listener.data and latlon_listener.data and twist_listener.data 
               and vehicle_state_listener.data and planned_path_listener.data):
        rclpy.spin_once(test_node, timeout_sec=0.5)
        if (test_node.get_clock().now().nanoseconds / 1e9 - start_time) > timeout:
            break

    # Validate /ego_pose, /ego_lat_lon, /ego_twist
    assert pose_listener.data is not None, "No message received on /ego_pose"
    assert latlon_listener.data is not None, "No message received on /ego_lat_lon"
    assert twist_listener.data is not None, "No message received on /ego_twist"

    # Validate vehicle state: joining
    assert vehicle_state_listener.data is not None, "No message received on /vehicle_state"
    assert vehicle_state_listener.data.name == "joining", "Incorrect vehicle state: expected 'joining'"

    # Validate /planned_path
    assert planned_path_listener.data is not None, "No message received on /planned_path"
    assert traj_listener.data is not None, "No message received on /ackermann_drive"

    test_node.get_logger().info("All expected messages received and validated successfully.")

