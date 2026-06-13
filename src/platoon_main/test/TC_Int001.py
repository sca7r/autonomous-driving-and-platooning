'''''''''
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from rclpy.qos import qos_profile_sensor_data
import pytest
import time
import os
import rosbag2_py
from rclpy.serialization import deserialize_message
from lidar_obstacle_detector.main import LidarObstacleDetector  # Import your detector node here


class TestNodeForLidar(Node):
    """Test node to capture messages published by the LiDAR Obstacle Detector."""
    def __init__(self):
        super().__init__('test_lidar_obstacle_detector')

        # Subscription to the /obstacle topic
        self.subscription = self.create_subscription(
            Bool,
            '/obstacle',
            self.objects_callback,
            10
        )
        self.objects_msg_received = None  # Placeholder for received messages

    def objects_callback(self, msg):
        """Callback to handle received messages."""
        self.get_logger().info(f"Received message: {msg.data}")
        self.objects_msg_received = msg


@pytest.fixture
def rclpy_setup():
    """Fixture to initialize and shutdown rclpy for tests."""
    rclpy.init()
    yield
    rclpy.shutdown()


def play_rosbag_and_publish(reader, detector_node):
    """Play a rosbag and publish messages to the detector node."""
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic == '/scan':
            scan_msg = deserialize_message(data, LaserScan)
            detector_node.scan_callback(scan_msg)


def test_lidar_obstacle_detector(rclpy_setup):
    """Test the LiDAR Obstacle Detector node."""
    test_node = TestNodeForLidar()
    detector_node = LidarObstacleDetector()

    try:
        # Set up rosbag reader
        reader = rosbag2_py.SequentialReader()
        storage_options = rosbag2_py.StorageOptions(
            uri=os.getenv('ROSBAG_PATH', '/path/to/rosbag'),  # Set rosbag path dynamically
            storage_id='sqlite3'
        )
        converter_options = rosbag2_py.ConverterOptions()
        reader.open(storage_options, converter_options)

        # Set up and run the test executor
        from threading import Thread
        test_executor = rclpy.executors.MultiThreadedExecutor()
        test_executor.add_node(test_node)
        test_executor.add_node(detector_node)

        # Run executor in a separate thread
        test_thread = Thread(target=test_executor.spin)
        test_thread.start()

        # Play the rosbag and publish messages to the detector
        play_rosbag_and_publish(reader, detector_node)

        # Wait for message propagation
        timeout = 10  # Set timeout for the test
        start_time = time.time()
        while test_node.objects_msg_received is None and (time.time() - start_time) < timeout:
            time.sleep(0.1)

        # Perform assertions
        assert test_node.objects_msg_received is not None, "No message received on /obstacle."
        assert isinstance(test_node.objects_msg_received, Bool), "Message received is not of type Bool."
        assert test_node.objects_msg_received.data is True, "Obstacle detection failed."

    finally:
        # Clean up resources
        test_executor.shutdown()
        test_thread.join()
        test_node.destroy_node()
        detector_node.destroy_node()
'''''''''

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
class TestNodeForLidar(Node):  # Using the original name to avoid confusion
    def __init__(self):
        super().__init__('test_lidar_obstacle_detector')

        # Subscription to the /objects topic published by LidarObstacleDetector
        self.subscription = self.create_subscription(
            Bool,
            "/obstacle",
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
            detector_node.get_logger().info(f"Publishing scan data: {scan_msg.ranges[:10]}")  # Log first 10 ranges
            detector_node.scan_callback(scan_msg)


def test_lidar_obstacle_detector(rclpy_setup):
    # Start the Test Node for verifying /objects topic subscription
    test_node = TestNodeForLidar()  # Correct reference
    detector_node = LidarObstacleDetector()  # Import your main detector node

    try:
        # Initialize and configure rosbag reader
        reader = rosbag2_py.SequentialReader()
        storage_options = rosbag2_py.StorageOptions(
            uri='/home/user/ros2_ws/ros bags/rosbag2_2024_11_30-21_56_07',
            storage_id='sqlite3'
        )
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
        timeout = 15  # Adjusted timeout
        start_time = time.time()
        while test_node.objects_msg_received is None and (time.time() - start_time) < timeout:
            time.sleep(0.1)

        # Assertions with detailed logging
        assert detector_node.subscription is not None, "LidarObstacleDetector did not subscribe to /scan."

        assert test_node.objects_msg_received is not None, "No message published to /objects."
        assert isinstance(test_node.objects_msg_received, Bool), "Published message is not of type Bool."

        assert test_node.objects_msg_received.data is False, "No obstacle detected, but the message was published."

    finally:
        # Clean up: Shut down executor and nodes
        test_executor.shutdown()
        test_thread.join()
        test_node.destroy_node()
        detector_node.destroy_node()


