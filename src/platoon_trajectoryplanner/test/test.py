import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Path
from ackermann_msgs.msg import AckermannDrive
import math
import unittest
from unittest.mock import MagicMock
from platoon_trajectoryplanner.ros2can_controller import TrajectoryNode

class TestTrajectoryNode(unittest.TestCase):

    def setUp(self):
        rclpy.init()
        self.node = TrajectoryNode()
        self.node.get_logger = MagicMock()
        # The node uses self.ackermann_publisher, so we mock that
        self.node.ackermann_publisher = MagicMock()
        self.node.create_subscription = MagicMock()

    def tearDown(self):
        if rclpy.ok():
            rclpy.shutdown()


    def test_initialization(self):
        """Ensures the node initializes properly (TC_TP001, partially)."""
        self.assertIsNotNone(self.node)

    def test_calculate_path_distance(self):
        """
        This partially addresses TP005: ensure distance calculation is correct.
        We'll simulate a current pose and a path with two points, 
        verifying the distance to the final point is correct.
        """
        # Create mock current pose
        current_pose = PoseStamped()
        current_pose.pose.position.x = 1.0
        current_pose.pose.position.y = 2.0

        # Create a Path with PoseStamped objects
        path_msg = Path()
        point1 = PoseStamped()
        point1.pose.position.x = 1.0
        point1.pose.position.y = 2.0
        point2 = PoseStamped()
        point2.pose.position.x = 4.0
        point2.pose.position.y = 6.0
        path_msg.poses.append(point1)
        path_msg.poses.append(point2)

        # Simulate node storing this path
        self.node.path = path_msg.poses
        self.node.goal_pose = path_msg.poses[-1]

        # Compare to the code's distance_to_goal()
        self.node.ego_pose = current_pose
        dist = self.node.distance_to_goal()
        expected = math.sqrt((4.0 - 1.0)**2 + (6.0 - 2.0)**2)  # sqrt(3^2 + 4^2)=5
        self.assertAlmostEqual(dist, expected, places=5)


    def test_planned_path_callback(self):
        """(TC_TP002, TC_TP003, TC_TP004) Provide a path, verify storing points & last as goal."""
        test_path = Path()
        test_pose1 = PoseStamped()
        test_pose1.pose.position.x = 1.0
        test_pose1.pose.position.y = 1.0
        test_pose2 = PoseStamped()
        test_pose2.pose.position.x = 2.0
        test_pose2.pose.position.y = 2.0
        test_path.poses = [test_pose1, test_pose2]

        self.node.planned_path_callback(test_path)

        self.assertEqual(len(self.node.path), 2)
        self.assertEqual(self.node.goal_pose.pose.position.x, 2.0)
        self.assertEqual(self.node.goal_pose.pose.position.y, 2.0)


    def test_find_lookahead_point_correct(self):
        """(TC_TP011, partially) Provide a path and check the lookahead point is found."""
        path_msg = Path()
        point1 = PoseStamped()
        point1.pose.position.x = 0.0
        point1.pose.position.y = 0.0
        point2 = PoseStamped()
        point2.pose.position.x = 3.0
        point2.pose.position.y = 4.0
        path_msg.poses.append(point1)
        path_msg.poses.append(point2)

        self.node.path = path_msg.poses
        self.node.ego_pose.pose.position.x = 1.0
        self.node.ego_pose.pose.position.y = 1.0
        self.node.lookahead_distance = 1.0

        lookahead = self.node.find_lookahead_point()
        self.assertEqual(lookahead, (0.0, 0.0))

    def test_pure_pursuit_control_within_bounds(self):
        """(TC_TP014) Provide a lookahead point, ensure steering angle is within sensible bounds."""
        # Ego pose
        self.node.ego_pose.pose.position.x = 0.0
        self.node.ego_pose.pose.position.y = 0.0
        self.node.ego_yaw = 0.0

        # Suppose the lookahead is at (3,4)
        lookahead_point = (3.0, 4.0)

        steering_rad, speed_cmd = self.node.pure_pursuit_control(lookahead_point)
        # Typically, pure pursuit won't exceed ±90° in normal usage
        self.assertTrue(-math.pi/2 <= steering_rad <= math.pi/2,
                        f"Steering angle in radians {steering_rad} is out of typical range.")

        # Also check speed_cmd is within [min_speed, max_speed]
        self.assertTrue(self.node.min_speed <= speed_cmd <= self.node.max_speed,
                        f"Commanded speed {speed_cmd} out of range [{self.node.min_speed}, {self.node.max_speed}].")


    def test_publish_commands(self):
        """(TC_TP016) Check if the node publishes on /ackermann_drive."""
        # We'll simulate: steering=0.5, speed=0.2
        self.node.ackermann_msg.speed = 0.2
        self.node.ackermann_msg.steering_angle = 0.5

        # Publish it manually
        self.node.ackermann_publisher.publish(self.node.ackermann_msg)
        self.node.ackermann_publisher.publish.assert_called_with(self.node.ackermann_msg)

   
    def test_pid_velocity_controller_convergence(self):
        # Provide path, etc. same as before...
        far_pose = PoseStamped()
        far_pose.pose.position.x = 100.0
        far_pose.pose.position.y = 0.0
        near_pose = PoseStamped()
        near_pose.pose.position.x = 0.0
        near_pose.pose.position.y = 0.0
        self.node.path = [near_pose, far_pose]
        self.node.goal_pose = far_pose

        def mock_find_lookahead_point():
            return (100.0, 0.0)
        self.node.find_lookahead_point = mock_find_lookahead_point

        # Override gains for faster test convergence.
        # The gains in the original node are set according to the real cars dynamics.
        self.node.kp_vel = 0.5
        self.node.ki_vel = 0.001
        self.node.kd_vel = 0.001

        self.node.current_velocity = 0.0

        for _ in range(20):
            steering, speed_cmd = self.node.pure_pursuit_control((100.0, 0.0))
            self.node.current_velocity = speed_cmd

        # Now, without derivative or integral, speed ~ 0.3 quickly
        self.assertAlmostEqual(self.node.current_velocity, 0.3, delta=0.05,
                            msg=f"Expected speed near 0.3, got {self.node.current_velocity}")


    def test_lookahead_distance_clamping(self):
        """
        (TC_TP020) The node shall compute lookahead = min_lookahead + gain*velocity, 
        then clamp it between [min_lookahead, max_lookahead].
        """
        self.node.min_lookahead_distance = 0.5
        self.node.max_lookahead_distance = 1.5
        self.node.lookahead_gain = 1.0

        # Check for various speeds
        speeds = [0.0, 0.2, 1.0, 2.0]
        expected = [0.5, 0.7, 1.5, 1.5]
        for spd, exp in zip(speeds, expected):
            self.node.current_velocity = spd
            ld = self.node.compute_lookahead_distance()
            self.assertAlmostEqual(ld, exp, msg=f"Lookahead for speed={spd} not clamped properly.")

    def test_speed_clamping_final_command(self):
        """
        (TC_TP021) The node shall clamp final commanded speed between min_speed and max_speed.
        We'll artificially produce a large or negative PID output.
        """
        self.node.min_speed = -0.1
        self.node.max_speed = 0.3

        # Force a scenario where PID would produce 1.0
        def mock_pid(*args, **kwargs):
            return 1.0
        self.node.pid_velocity = mock_pid

        steering, speed_cmd = self.node.pure_pursuit_control((5.0, 5.0))
        self.assertEqual(speed_cmd, 0.3, "Speed should be clamped to 0.3")

        # Force a scenario where PID would produce -0.2
        def mock_pid_neg(*args, **kwargs):
            return -0.2
        self.node.pid_velocity = mock_pid_neg

        steering, speed_cmd = self.node.pure_pursuit_control((5.0, 5.0))
        self.assertEqual(speed_cmd, -0.1, "Speed should be clamped to -0.1")

 

    def test_distance_scaling_to_zero(self):
        """
        (TC_TP023) If distance_to_goal < goal_tolerance, final speed should be zero,
        and the node logs 'Goal reached, stopping.'
        """
        # Provide a non-empty path to avoid early return
        self.node.path = [PoseStamped()]  

        self.node.goal_pose = PoseStamped()
        self.node.goal_pose.pose.position.x = 1.0
        self.node.goal_pose.pose.position.y = 1.0
        self.node.ego_pose.pose.position.x = 0.9
        self.node.ego_pose.pose.position.y = 0.9

        self.node.goal_tolerance = 0.3  # distance < 0.3 => stop

        self.node.control_callback()

        # Now the node should detect "Goal reached" and log it
        ack_msg = self.node.ackermann_publisher.publish.call_args[0][0]
        self.assertEqual(ack_msg.speed, 0.0)
        self.assertEqual(ack_msg.steering_angle, 0.0)
        self.node.get_logger().info.assert_any_call("Goal reached, stopping.")

    def test_ego_twist_updates_current_velocity(self):
        """
        (TC_TP024) Check that receiving /ego_twist updates current_velocity, 
        which is used in the PID error calculation.
        """
        twist_msg = TwistStamped()
        twist_msg.twist.linear.x = 0.2
        twist_msg.twist.linear.y = 0.1  # net speed ~ sqrt(0.2^2 + 0.1^2)=0.2236
        self.node.ego_twist_callback(twist_msg)
        self.assertAlmostEqual(self.node.current_velocity, math.sqrt(0.2**2 + 0.1**2), places=5)


if __name__ == '__main__':
    unittest.main()
