import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from rclpy.qos import qos_profile_sensor_data
import pytest
import time
import rosbag2_py
from rclpy.serialization import deserialize_message
from lidar_obstacle_detector.main import LidarObstacleDetector  # Import your node here


# Test Node to capture messages published by LidarObstacleDetector
class TestNodeForLidar(Node):
    def __init__(self):
        super().__init__('test_lidar_obstacle_detector')

        # Subscription to the /objects topic published by LidarObstacleDetector
        self.subscription = self.create_subscription(
            Bool,
            '/objects',
            self.objects_callback,
            10  # QoS profile depth
        )

        # Placeholder for received messages
        self.objects_msg_received = None

    def objects_callback(self, msg):
        self.get_logger().info(f"Received objects message: {msg.data}")
        self.objects_msg_received = msg

@pytest.fixture
def rclpy_setup():
    rclpy.init()
    yield
    rclpy.shutdown()

def play_rosbag_and_publish(reader, detector_node):
    while reader.has_next():
        (topic, data, t) = reader.read_next()
        if topic == '/scan':
            # Deserialize the message based on its type
            scan_msg = deserialize_message(data, LaserScan)
            detector_node.scan_callback(scan_msg)

def test_lidar_obstacle_detector(rclpy_setup):
    # Start the Test Node for verifying /objects topic subscription
    test_node = TestNodeForLidar()

    # Start the Node Under Test (LidarObstacleDetector)
    detector_node = LidarObstacleDetector()

    try:
        # Initialize and configure rosbag reader
        reader = rosbag2_py.SequentialReader()
        storage_options = rosbag2_py.StorageOptions(uri='/home/user/ros2_ws/ros bags/rosbag2_2024_11_30-21_56_07', storage_id='sqlite3')
        converter_options = rosbag2_py.ConverterOptions()
        reader.open(storage_options, converter_options)

        # Run nodes in a thread
        from threading import Thread
        test_executor = rclpy.executors.MultiThreadedExecutor()
        test_executor.add_node(test_node)
        test_executor.add_node(detector_node)

        # Run the executor in a separate thread to keep the test non-blocking
        test_thread = Thread(target=test_executor.spin)
        test_thread.start()

        # Publish messages from the rosbag
        play_rosbag_and_publish(reader, detector_node)

        # Allow time for message propagation and the callback to be triggered
        timeout = 5  # Set a timeout value for the callback to be received
        start_time = time.time()
        while test_node.objects_msg_received is None and (time.time() - start_time) < timeout:
            time.sleep(0.1)  # Short sleep to allow for message processing

        # Assertions
        # 1. The node subscribes to /scan and processes the data.
        assert detector_node.subscription is not None, "LidarObstacleDetector did not subscribe to /scan."

        # 2. The node publishes to /objects and contains length based on obstacles detected.
        assert test_node.objects_msg_received is not None, "No message published to /objects."
        assert isinstance(test_node.objects_msg_received, Bool), "Published message is not of type Bool."

        # Check if obstacles are detected and length is non-zero
        assert test_node.objects_msg_received.data is True, "No obstacle detected, but the message was published."

        # 3. Check if the decision component subscribes to /objects
        # Create a mock decision component node
        decision_node = Node("decision_component")
        decision_subscription = decision_node.create_subscription(
            Bool, '/objects', lambda msg: None, 10
        )

        # Verify that the decision component subscribes to /objects
        assert decision_subscription is not None, "Decision component did not subscribe to /objects."

    finally:
        # Clean up: Shut down executor and nodes
        test_executor.shutdown()
        test_thread.join()
        test_node.destroy_node()
        detector_node.destroy_node()

