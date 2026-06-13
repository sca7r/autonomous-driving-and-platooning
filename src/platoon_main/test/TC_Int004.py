import rclpy
import pytest
import time
from rclpy.node import Node
from geometry_msgs.msg import Pose, PoseStamped
from nav_msgs.msg import Path
from yasmin_msgs.msg import State as StateMsg
from platoon_path_planner.pathplanner_pubsub_node import PathPlanner
from rclpy.executors import MultiThreadedExecutor
from unittest.mock import MagicMock

@pytest.fixture
def ros_test_environment():
    """Fixture to set up the ROS test environment."""
    rclpy.init()  
    test_node = Node('test_node')  
    executor = MultiThreadedExecutor()  
    executor.add_node(test_node)  
    yield test_node, executor  
    
    test_node.destroy_node()  
    rclpy.shutdown()  


@pytest.mark.rostest
class TestPathPlanner:

    def test_path_planner_integration(self, ros_test_environment):
        """Test that the PathPlanner publishes the expected path."""
        test_node, executor = ros_test_environment

        vacant_spot_pub = test_node.create_publisher(Pose, "/vacant_spot", 10)
        vehicle_state_pub = test_node.create_publisher(StateMsg, "/vehicle_state", 10)
        ego_pose_pub = test_node.create_publisher(PoseStamped, "/ego_pose", 10)

        path_planner = PathPlanner()

        path_published = False

        def path_callback(msg):
            nonlocal path_published
            path_published = True
            assert isinstance(msg, Path), "The published message is not of type Path."
            assert len(msg.poses) > 0, "The planned path should contain poses."

        test_node.create_subscription(Path, "/planned_path", path_callback, 10)

        vacant_spot_msg = Pose()
        vacant_spot_msg.position.x = 3.50  
        vacant_spot_msg.position.y = 2.54  

        vehicle_state_msg = StateMsg()
        vehicle_state_msg.id = 2  

        ego_pose_msg = PoseStamped()
        ego_pose_msg.pose.position.x = 2.50
        ego_pose_msg.pose.position.y = 1.50

        vacant_spot_pub.publish(vacant_spot_msg)
        vehicle_state_pub.publish(vehicle_state_msg)
        ego_pose_pub.publish(ego_pose_msg)

        timeout = 5.0  
        start_time = time.time()

        while time.time() - start_time < timeout and not path_published:
            executor.spin_once(timeout_sec=0.1)


        assert path_published, "Path was not published within the timeout period."


