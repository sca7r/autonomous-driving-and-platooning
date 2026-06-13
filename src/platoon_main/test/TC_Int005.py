import pytest
import rclpy
from rclpy.node import Node
from platoon_msgs.msg import LvInfo, PlatoonList
from std_msgs.msg import UInt8
from rclpy.executors import SingleThreadedExecutor
from geometry_msgs.msg import Pose  # Import Pose message
from platoon_server.server_node import Platoon_Server
import time

# Mock Node for testing
class TestPlatoonServer(Node):
    def __init__(self):
        super().__init__('test_platoon_server')
        self.response_lv_pub = self.create_publisher(LvInfo, '/response_lv', 10)
        self.request_to_server_pub = self.create_publisher(UInt8, '/request_to_server', 10)

        self.lv_info_sub = self.create_subscription(LvInfo, '/lv_info', self.lv_info_callback, 10)
        self.server_info_sub = self.create_subscription(PlatoonList, '/server_info', self.server_info_callback, 10)
        self.request_to_lv_sub = self.create_subscription(UInt8, '/request_to_lv', self.request_to_lv_callback, 10)

        self.received_lv_info = None
        self.received_server_info = None
        self.received_request_to_lv = None

    def lv_info_callback(self, msg):
        # Log received message for debugging
        self.get_logger().info(f"Received LvInfo: {msg}")
        self.received_lv_info = msg

    def server_info_callback(self, msg):
        self.get_logger().info(f"Received PlatoonList: {msg}")
        self.received_server_info = msg

    def request_to_lv_callback(self, msg):
        self.get_logger().info(f"Received RequestToLv: {msg}")
        self.received_request_to_lv = msg


@pytest.fixture
def setup_server_and_test_node():
    rclpy.init()
    server_node = Platoon_Server()
    test_node = TestPlatoonServer()

    executor = SingleThreadedExecutor()
    executor.add_node(server_node)
    executor.add_node(test_node)

    yield server_node, test_node, executor

    server_node.destroy_node()
    test_node.destroy_node()
    rclpy.shutdown()

def test_platoon_server(setup_server_and_test_node):
    server_node, test_node, executor = setup_server_and_test_node

    # Mock input data for LvInfo message
    response_lv_msg = LvInfo()
    response_lv_msg.lv_id = 1
    response_lv_msg.numberplate = "XYZ123"  # The expected value
    response_lv_msg.destination = "City A"
    response_lv_msg.eta = "10min"
    response_lv_msg.distance = "5km"
    
    # Initialize the answer field
    response_lv_msg.answer.accept = True
    response_lv_msg.answer.deny = False
    
    # Initialize vacant_spot as a Pose message (instead of uint8)
    response_lv_msg.vacant_spot = Pose()
    response_lv_msg.vacant_spot.position.x = 0.0
    response_lv_msg.vacant_spot.position.y = 0.0
    response_lv_msg.vacant_spot.position.z = 0.0
    response_lv_msg.vacant_spot.orientation.x = 0.0
    

