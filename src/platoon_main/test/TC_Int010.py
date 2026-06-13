import pytest
import rclpy
from rclpy.node import Node
from threading import Event
import math

from mocap_msgs.msg import RigidBodies
from geometry_msgs.msg import PoseStamped, TwistStamped
from platoon_msgs.msg import EgoLatLon
from v2x.msg import CAM
from geometry_msgs.msg import PoseArray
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
    node = rclpy.create_node("test_posemodelcars_extended")
    yield node
    node.destroy_node()
    rclpy.shutdown()

def haversine_distance(lat1, lon1, lat2, lon2):
    """
    Compute the haversine distance (in meters) between two points given in degrees.
    """
    R = 6371000  # Earth radius in meters
    dlat = math.radians(lat2 - lat1)
    dlon = math.radians(lon2 - lon1)
    a = math.sin(dlat / 2) ** 2 + math.cos(math.radians(lat1)) * math.cos(math.radians(lat2)) * math.sin(dlon / 2) ** 2
    c = 2 * math.atan2(math.sqrt(a), math.sqrt(1 - a))
    return R * c

def test_integration_platoon_system_cam_extended(test_node):
    """
    Integration Test:
    1. Validates that platoon_ego_localization subscribes to /pose_modelcars and publishes /ego_lat_lon, /ego_pose, and /ego_twist.
    2. Validates that platoon_v2x_handler subscribes to /ego_lat_lon and publishes /CAM.
    3. Checks that the coordinates in the published /CAM are within 100 meters of the WGS84 reference point (lat=50.24, lon=11.32).
    4. Verifies that the station id in the /CAM corresponds to the id of the car (6).
    """
    # Initialize listeners for all relevant topics
    pose_listener = TopicListener(test_node, "/ego_pose", PoseStamped)
    latlon_listener = TopicListener(test_node, "/ego_lat_lon", EgoLatLon)
    twist_listener = TopicListener(test_node, "/ego_twist", TwistStamped)
    cam_listener = TopicListener(test_node, "/CAM", CAM)  # From platoon_v2x_handler
    filtered_listener = TopicListener(test_node, "/filtered_vehicles_enu", PoseArray)


    test_node.get_logger().info("Waiting for messages from nodes (extended CAM checks)...")

    # Spin until all messages are received or timeout
    timeout = 10  # seconds
    start_time = test_node.get_clock().now().nanoseconds / 1e9
    while not (pose_listener.data and latlon_listener.data and twist_listener.data and cam_listener.data and filtered_listener.data):
        rclpy.spin_once(test_node, timeout_sec=0.5)
        if (test_node.get_clock().now().nanoseconds / 1e9 - start_time) > timeout:
            break

    # Validate message reception for basic topics
    assert pose_listener.data is not None, "No message received on /ego_pose"
    assert twist_listener.data is not None, "No message received on /ego_twist"
    assert latlon_listener.data is not None, "No message received on /ego_lat_lon"
    assert cam_listener.data is not None, "No message received on /CAM"

    # --- Additional CAM Checks ---

    # Expected result 3:
    cam_lat = cam_listener.data.cam.cam_parameters.basic_container.reference_position.latitude  # Adjust if necessary based on your CAM message definition
    cam_lon = cam_listener.data.cam.cam_parameters.basic_container.reference_position.longitude

    cam_lat = cam_lat / 1e7
    cam_lon = cam_lon / 1e7
    # origion of model city
    reference_lat =  50.24132213367954
    reference_lon = 11.321265180951718

    distance = haversine_distance(cam_lat, cam_lon, reference_lat, reference_lon)
    test_node.get_logger().info(f"Distance from reference point: {distance:.2f} meters")
    assert distance < 100, (
        f"CAM coordinates are {distance:.2f} meters away from the reference point; expected < 100 meters."
    )

    # Expected result 4:
    # The station id in /CAM must correspond to the id of the car (6)
    # Assumes that CAM message has 'station_id' attribute.
    assert cam_listener.data.header.station_id == 6, (
        f"CAM station_id is {cam_listener.data.header.station_id}, expected 6."
    )
    assert filtered_listener.data is not None, "No message received on /filtered_vehicles_enu"

    test_node.get_logger().info("All extended CAM checks passed successfully.")
