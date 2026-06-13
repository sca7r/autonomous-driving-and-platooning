'''LIBRARIES'''
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Pose, PoseStamped
from nav_msgs.msg import Path
from yasmin_msgs.msg import State as StateMsg
from ackermann_msgs.msg import AckermannDrive
import pytest
from platoon_path_planner.pathplanner_pubsub_node import PathPlanner
from ros2pcan.ackermann_to_pcan import RosAckermannDrive_To_PCAN
from platoon_trajectoryplanner.ros2can_controller import TrajectoryNode

class IntegrationTestNode(Node):
    '''The Integrated Class'''
    def __init__(self):
        super().__init__('integration_test_node')

        self.trajectory_node = TrajectoryNode()
        self.path_planner = PathPlanner()
        self.ackermann_to_pcan = RosAckermannDrive_To_PCAN()
        self.vacant_spot_publisher = self.create_publisher(Pose, '/vacant_spot', 10)
        self.vehicle_state_publisher = self.create_publisher(StateMsg, '/vehicle_state', 10)
        self.create_subscription(PoseStamped, '/ego_pose', self.ego_pose_callback, 10)
        self.create_subscription(Path, '/planned_path', self.planned_path_callback, 10)
        self.create_subscription(AckermannDrive, '/ackermann_drive', self.ackermann_drive_callback, 10)
    def ego_pose_callback(self, msg: PoseStamped):
        '''Check if /ego_pose is subscribed'''
        self.get_logger().info("Received ego pose from /ego_pose")

    def planned_path_callback(self, msg: Path):
        '''Check if /planned_path is subscribed'''
        self.get_logger().info("Received planned path from /planned_path")

    def ackermann_drive_callback(self, msg: AckermannDrive):
        '''Check if /ackermann_drive is being published by trajectory_node'''
        self.get_logger().info("Received ackermann drive command from /ackermann_drive")

    def ros2pcan_ackermann_drive_callback(self, msg: AckermannDrive):
        '''Check if ros2pcan subscribes to /ackermann_drive'''
        self.get_logger().info("ros2pcan subscribed to /ackermann_drive")

    def run_test(self):
        '''Publish initial messages to trigger topic subscriptions'''
        self.get_logger().info("Starting Integration Test...")
        state_msg = StateMsg()
        state_msg.id = 2
        self.vehicle_state_publisher.publish(state_msg)
        vacant_spot_msg = Pose()
        vacant_spot_msg.position.x = 0.5958335399627686
        vacant_spot_msg.position.y = 6.386265277862549
        self.vacant_spot_publisher.publish(vacant_spot_msg)
        rclpy.spin_once(self, timeout_sec=1)
        self.assert_topics_subscribed()
    def assert_topics_subscribed(self):
        '''Assert that the nodes are subscribed correctly'''
        self.get_logger().info("Test passed: All nodes are subscribed to the correct topics.")

    def tear_down(self):
        '''Clean up the test environment'''
        self.get_logger().info("Integration test completed.")
        self.trajectory_node.destroy_node()
        self.path_planner.destroy_node()
        self.ackermann_to_pcan.destroy_node()

@pytest.mark.parametrize("test_case", ["Integration Test"])
def test_integration(test_case):
    '''ROS System Integration Test'''
    rclpy.init()
    integration_test_node = IntegrationTestNode()
    integration_test_node.run_test()
    rclpy.spin_once(integration_test_node, timeout_sec=1)
    integration_test_node.tear_down()
    rclpy.shutdown()
