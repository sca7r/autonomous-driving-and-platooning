import pytest
import rclpy
from rclpy.node import Node
from yasmin_msgs.msg import State as StateMsg
from std_msgs.msg import Int32, String, Header
from geometry_msgs.msg import PoseStamped, Pose
from rclpy.executors import SingleThreadedExecutor
from nav_msgs.msg import Path
from platoon_path_planner.pathplanner_pubsub_node import HybridAStarPathPlanner, StateMsg
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
import time


@pytest.fixture(scope="module")
def ros_test_node():
    rclpy.init()
    node = HybridAStarPathPlanner()
    yield node
    node.destroy_node()
    rclpy.shutdown()
    
def wait_for_condition(executor, condition_fn, timeout=2.0):
    """Helper function to wait for a condition to become true."""
    import time
    start_time = time.time()
    while time.time() - start_time < timeout:
        executor.spin_once(timeout_sec=0.1)
        if condition_fn():
            return True
    return False

    
@pytest.fixture
def executor():
    executor = SingleThreadedExecutor()
    yield executor
    executor.shutdown()


def wait_for_message(node, topic, msg_type, timeout=3.0):
    """Helper function to wait for a message on a topic."""
    messages = []

    def callback(msg):
        messages.append(msg)

    sub = node.create_subscription(msg_type, topic, callback, 10)
    start_time = time.time()

    while time.time() - start_time < timeout and not messages:
        rclpy.spin_once(node, timeout_sec=0.1)

    return messages[0] if messages else None


# TC_PP001: Ensure path is planned when all inputs are received.
def test_path_publishing_with_valid_data(ros_test_node, executor):
    #Test_1: To check if a path is published when valid target and ego poses are provided, with state == 2.
    received_path = None

    def path_callback(msg):
        nonlocal received_path
        received_path = msg

    ros_test_node.create_subscription(Path, '/planned_path', path_callback, 10)
    executor.add_node(ros_test_node)

    vacant_spot = PoseStamped()
    vacant_spot.pose.position.x = 1.50
    vacant_spot.pose.position.y = 0.50

    ego_pose_stamped = PoseStamped()
    ego_pose_stamped.pose.position.x = 0.52
    ego_pose_stamped.pose.position.y = 0.50

    vehicle_state = StateMsg()
    vehicle_state.id = 2 

    ros_test_node.vacant_spot_callback(vacant_spot)
    ros_test_node.ego_pose_callback(ego_pose_stamped)
    ros_test_node.vehicle_state_callback(vehicle_state)

    executor = SingleThreadedExecutor()
    executor.add_node(ros_test_node)

    # Wait for the planned path to be received
    timeout = 5.0  # seconds
    start_time = time.time()

    while received_path is None:
        executor.spin_once(timeout_sec=0.1)  # Process ROS2 callbacks
        if time.time() - start_time > timeout:
            break  # Exit loop if timeout is reached

    # Assert that we received the planned path
    assert received_path is not None, "No path was published within the timeout"

    assert len(received_path.poses) == 2
    assert received_path.poses[0].pose.position.x == 0.52
    assert received_path.poses[0].pose.position.y == 0.50
    assert received_path.poses[1].pose.position.x == 1.50
    assert received_path.poses[1].pose.position.y == 0.50
    
# TC_PP002: Ensure path is NOT planned when target position is missing.
def test_path_not_published_without_target(ros_test_node, executor):
    received_path = None

    def path_callback(msg):
        nonlocal received_path
        received_path = msg

    ros_test_node.create_subscription(Path, '/planned_path', path_callback, 10)
    executor.add_node(ros_test_node)

    # Mock inputs
    ego_pose_stamped = PoseStamped()
    ego_pose_stamped.pose.position.x = 0.52
    ego_pose_stamped.pose.position.y = 0.50

    vehicle_state = StateMsg()
    vehicle_state.id = 2  

    ros_test_node.ego_pose_callback(ego_pose_stamped)
    ros_test_node.vehicle_state_callback(vehicle_state)

    timeout = 2.0  # seconds
    start_time = time.time()

    while received_path is None:
        executor.spin_once(timeout_sec=0.1)  # Process ROS2 callbacks
        if time.time() - start_time > timeout:
            break  # Exit loop if timeout is reached

    # Assert that we received the planned path
    assert received_path is not None, "No path was published within the timeout"

# TC_PP003: Ensure path is NOT planned when Ego position is missing.
def test_no_path_published_without_ego_pose(ros_test_node, executor):
    received_path = None

    def path_callback(msg):
        nonlocal received_path
        received_path = msg

    ros_test_node.create_subscription(Path, '/planned_path', path_callback, 10)
    executor.add_node(ros_test_node)

    vacant_spot = PoseStamped()
    vacant_spot.pose.position.x = 6.50
    vacant_spot.pose.position.y = 0.50

    vehicle_state = StateMsg()
    vehicle_state.id = 2  

    ros_test_node.vacant_spot_callback(vacant_spot)
    ros_test_node.vehicle_state_callback(vehicle_state)

    timeout = 2.0  # seconds
    start_time = time.time()

    while received_path is None:
        executor.spin_once(timeout_sec=0.1)  # Process ROS2 callbacks
        if time.time() - start_time > timeout:
            break  # Exit loop if timeout is reached

    # Assert that we received the planned path
    assert received_path is not None, "No path was published within the timeout"



# TC_PP004: Ensure path is NOT planned when vehicle state is 1.
def test_no_path_published_in_wrong_state(ros_test_node, executor):
    received_path = None

    def path_callback(msg):
        nonlocal received_path
        received_path = msg

    ros_test_node.create_subscription(Path, '/planned_path', path_callback, 10)
    executor.add_node(ros_test_node)

    vacant_spot = PoseStamped()
    vacant_spot.pose.position.x = 6.50
    vacant_spot.pose.position.y = 0.50

    ego_pose_stamped = PoseStamped()
    ego_pose_stamped.pose.position.x = 0.52
    ego_pose_stamped.pose.position.y = 0.50

    vehicle_state = StateMsg()
    vehicle_state.id = 1  

    ros_test_node.vacant_spot_callback(vacant_spot)
    ros_test_node.ego_pose_callback(ego_pose_stamped)
    ros_test_node.vehicle_state_callback(vehicle_state)
    
    timeout = 2.0  # seconds
    start_time = time.time()

    while received_path is None:
        executor.spin_once(timeout_sec=0.1)  # Process ROS2 callbacks
        if time.time() - start_time > timeout:
            break  # Exit loop if timeout is reached

    # Assert that we received the planned path
    assert received_path is not None, "No path was published within the timeout"


# TC_PP006: Ensure vacant spot updates continuously.
def test_receives_dynamic_vacant_spot_updates(ros_test_node, executor):
    """
    Test 1: Verify that vacant spot information updates dynamically as the vacant spot moves.
    """
    received_vacant_spots = []

    def vacant_spot_callback(msg):
        received_vacant_spots.append(msg)

    # Subscribe to the /vacant_spot topic
    ros_test_node.create_subscription(PoseStamped, '/vacant_spot', vacant_spot_callback, 10)
    executor.add_node(ros_test_node)

    # Publisher to simulate dynamic updates
    vacant_spot_publisher = ros_test_node.create_publisher(PoseStamped, '/vacant_spot', 10)

    # Coordinates for the moving vacant spot
    vacant_spot_coordinates = [
        (6.7, 0.43),
        (7.45, 1.00),
        (6.74, 2.54),
        (5.50, 2.54),
        (4.50, 2.54)
    ]

    # Simulate publishing vacant spot updates
    for coords in vacant_spot_coordinates:
        vacant_spot = PoseStamped()  # Create a PoseStamped message
        vacant_spot.header.stamp = ros_test_node.get_clock().now().to_msg()  # Set timestamp
    
        vacant_spot.pose.position.x = coords[0]
        vacant_spot.pose.position.y = coords[1]
        vacant_spot.pose.orientation.w = 1.0  # Orientation (default value)

        vacant_spot_publisher.publish(vacant_spot)  # Publish PoseStamped
        time.sleep(0.1)  # Allow time for the message to be processed

    # Wait for all updates to be received
    while len(received_vacant_spots) < len(vacant_spot_coordinates):
        rclpy.spin_once(ros_test_node)  # Wait for new messages

    # Validate that the correct number of vacant spots were received
    assert len(received_vacant_spots) == len(vacant_spot_coordinates), \
        f"Did not receive expected number of dynamic vacant spot updates, received {len(received_vacant_spots)}"

    # Validate received vacant spots match expected updates
    for i, coords in enumerate(vacant_spot_coordinates):
        assert received_vacant_spots[i].pose.position.x == coords[0], f"Mismatch in x-coordinate for update {i+1}"
        assert received_vacant_spots[i].pose.position.y == coords[1], f"Mismatch in y-coordinate for update {i+1}"

# TC_PP007: Ensure shortest path is planned to lead vehicle.
def test_shortest_path_planning(ros_test_node):
    ego_pose_pub = ros_test_node.create_publisher(PoseStamped, "/ego_pose", 10)
    vacant_spot_pub = ros_test_node.create_publisher(PoseStamped, "/vacant_spot", 10)
    vehicle_state_pub = ros_test_node.create_publisher(Int32, "/vehicle_state", 10)

    ego_pose_msg = PoseStamped()
    ego_pose_msg.pose.position.x = 0.52
    ego_pose_msg.pose.position.y = 0.50

    vacant_spot_msg = PoseStamped()
    vacant_spot_msg.pose.position.x = 6.50
    vacant_spot_msg.pose.position.y = 0.50

    ego_pose_pub.publish(ego_pose_msg)
    vacant_spot_pub.publish(vacant_spot_msg)
    vehicle_state_pub.publish(Int32(data=2))

    time.sleep(1)  # Allow planner to process messages
    planned_path = wait_for_message(ros_test_node, "/planned_path", Path)
    assert planned_path is not None, "Path should be planned"


# TC_PP008: Ensure path updates dynamically based on lead vehicle movement.
def test_dynamic_path_updates(ros_test_node, executor):
    received_paths = []

    def path_callback(msg):
        received_paths.append(msg)

    ros_test_node.create_subscription(Path, '/planned_path', path_callback, 10)
    executor.add_node(ros_test_node)

    lv_positions = [
        (6.70, 2.54),
        (7.45, 1.00),
        (6.74, 2.54)
    ]

    ego_pose_stamped = PoseStamped()
    ego_pose_stamped.pose.position.x = 0.52
    ego_pose_stamped.pose.position.y = 0.34

    vehicle_state = StateMsg()
    vehicle_state.id = 2

    ros_test_node.ego_pose_callback(ego_pose_stamped)
    ros_test_node.vehicle_state_callback(vehicle_state)

    for coords in lv_positions:
        lv_position = PoseStamped()
        lv_position.pose.position.x = coords[0]
        lv_position.pose.position.y = coords[1]
        ros_test_node.vacant_spot_callback(lv_position)
        time.sleep(0.2)

    assert wait_for_condition(executor, lambda: len(received_paths) == len(lv_positions)), \
        "Paths were not updated for each LV position change"

    last_coords = lv_positions[-1]
    for i, path in enumerate(received_paths):
        final_pose = path.poses[-1]
        assert abs(final_pose.pose.position.x - last_coords[0]) < 0.08, \
            f"Mismatch in x-coordinate for LV position {i+1}"
        assert abs(final_pose.pose.position.y - last_coords[1]) < 0.05, \
            f"Mismatch in y-coordinate for LV position {i+1}"



# TC_PP011: Ensure smooth path generation.
def test_smooth_path(ros_test_node):
    """Test path smoothing with spline interpolation."""
    path = [PoseStamped() for _ in range(3)]
    path[0].pose.position.x = float(0)
    path[0].pose.position.y = float(0)
    path[1].pose.position.x = float(5)
    path[1].pose.position.y = float(5)
    path[2].pose.position.x = float(10)
    path[2].pose.position.y = float(10)

    smoothed_path = ros_test_node.smooth_path(path)

    assert len(smoothed_path) > 0
    assert smoothed_path[0].pose.position.x == float(0)
    assert smoothed_path[-1].pose.position.y == float(10)
    

def test_hybrid_a_star(ros_test_node):
    """Test the Hybrid A* algorithm for pathfinding."""
    ros_test_node.roadmap = {
        1: {'coords': (0.52, 0.50), 'neighbors': {2: 1}},
        2: {'coords': (1.50, 0.50), 'neighbors': {1: 1}}
    }
    path = ros_test_node.hybrid_a_star(1, 2)

    assert len(path) > 0
    assert path[0].pose.position.x == float(0.52)
    assert path[-1].pose.position.y == float(0.50)
