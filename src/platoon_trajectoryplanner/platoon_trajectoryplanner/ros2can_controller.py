'''
This node receives a path as an input and accodint to it outputs steering and speed commands.
For steering, a Pure Pursuit algorithm is implemented.
Speed control is achieved using a PID controller.
The gains were set empirically; system analysis was not performed.
This could be improved to achieve smoother lateral movement.

Author: Harsh Patil, February 2025
'''
import math
import numpy as np

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Path
from ackermann_msgs.msg import AckermannDrive


class TrajectoryNode(Node):
    '''trajectory Node'''
    def __init__(self):
        super().__init__('trajectory_node')

        self.ackermann_publisher = self.create_publisher(AckermannDrive, 'ackermann_drive', 1)
        self.create_subscription(PoseStamped, '/ego_pose', self.ego_pose_callback, 10)
        self.create_subscription(TwistStamped, '/ego_twist', self.ego_twist_callback, 10)
        self.create_subscription(Path, '/planned_path', self.planned_path_callback, 10)

        self.ego_pose = PoseStamped()
        self.ego_yaw = 0.0
        self.current_velocity = 0.0

        self.path = []
        self.goal_pose = None

        # Basic Pure Pursuit Parameters
        self.steering_amplification = 1.5
        self.vehicle_wheelbase = 0.4
        self.min_lookahead_distance = 0.5
        self.max_lookahead_distance = 1.5
        self.lookahead_gain = 1.0
        self.lookahead_distance = 1.0

        # Velocity & PID
        self.reverse_improvement = False
        self.max_speed = 0.3
        self.min_speed = -0.1
        self.kp_vel = 0.5
        self.ki_vel = 0.1
        self.kd_vel = 2.0
        self.integral_vel = 0.0
        self.last_vel_error = 0.0

        # For distance-to-goal stopping
        self.goal_tolerance = 0.4

        # Internal timer
        self.timer_period = 0.05
        self.timer = self.create_timer(self.timer_period, self.control_callback)

        # Ackermann command message
        self.ackermann_msg = AckermannDrive()

    def ego_pose_callback(self, msg: PoseStamped):
        """Save content of ego pose to member variables and
          calculate yaw according to quaterion orientation"""
        self.ego_pose = msg
        q = msg.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y**2 + q.z**2)
        self.ego_yaw = math.atan2(siny_cosp, cosy_cosp)

    def ego_twist_callback(self, msg: TwistStamped):
        """Calculate absolute value for spped and save it"""
        vx = msg.twist.linear.x
        vy = msg.twist.linear.y
        self.current_velocity = math.sqrt(vx**2 + vy**2)

    def planned_path_callback(self, msg: Path):
        """Save path"""
        self.path = msg.poses
        if len(self.path) > 0:
            self.goal_pose = self.path[-1]
        else:
            self.goal_pose = None
            self.get_logger().warn("Planned path is empty.")

    def control_callback(self):
        """Main control loop: find lookahead, compute steering, compute speed."""
        # If no path or no goal, stop
        if not self.path or self.goal_pose is None:
            self.ackermann_msg.speed = 0.0
            self.ackermann_msg.steering_angle = 0.0
            self.ackermann_publisher.publish(self.ackermann_msg)
            return

        # Check if we've reached the goal
        if self.is_goal_reached():
            self.get_logger().info("Goal reached, stopping.")
            self.ackermann_msg.speed = 0.0
            self.ackermann_msg.steering_angle = 0.0
            self.ackermann_publisher.publish(self.ackermann_msg)
            return

        # 1) Compute dynamic lookahead distance
        self.lookahead_distance = self.compute_lookahead_distance()

        # 2) Find the lookahead point
        lookahead_point = self.find_lookahead_point()
        if lookahead_point is None:
            self.get_logger().info("No valid lookahead point found.")
            self.ackermann_msg.speed = 0.0
            self.ackermann_msg.steering_angle = 0.0
            self.ackermann_publisher.publish(self.ackermann_msg)
            return

        # 3) Compute steering angle & speed
        steering_angle, speed_cmd = self.pure_pursuit_control(lookahead_point)
        self.ackermann_msg.steering_angle = (self.steering_amplification
        * math.degrees(steering_angle))  # Radians
        self.ackermann_msg.speed = speed_cmd

        self.ackermann_publisher.publish(self.ackermann_msg)

    def compute_lookahead_distance(self):
        """L = min + gain * speed, clipped to [min, max]"""
        ld = self.min_lookahead_distance + self.lookahead_gain * self.current_velocity
        return float(np.clip(ld, self.min_lookahead_distance, self.max_lookahead_distance))

    def find_lookahead_point(self):
        """Find a point on the path that is approximately ld ahead of the current vehicle position.
        """
        if not self.path:
            return None

        path_x = np.array([p.pose.position.x for p in self.path])
        path_y = np.array([p.pose.position.y for p in self.path])

        dx = path_x - self.ego_pose.pose.position.x
        dy = path_y - self.ego_pose.pose.position.y
        dist_arr = np.sqrt(dx**2 + dy**2)

        diff = dist_arr - self.lookahead_distance
        idx = np.where(diff >= 0.0, diff, np.inf).argmin()
        if idx >= len(path_x):
            idx = len(path_x) - 1

        return (path_x[idx], path_y[idx])

    def pure_pursuit_control(self, lookahead_point):
        """Returns the (steering_angle [rad], speed_command).
        If the lookahead is behind the vehicle, we will go in reverse,
          according to self.reverse_improvment"""

        ego_x = self.ego_pose.pose.position.x
        ego_y = self.ego_pose.pose.position.y

        lx = lookahead_point[0] - ego_x
        ly = lookahead_point[1] - ego_y

        # Convert to local coordinates
        local_x = lx * math.cos(-self.ego_yaw) - ly * math.sin(-self.ego_yaw)
        local_y = lx * math.sin(-self.ego_yaw) + ly * math.cos(-self.ego_yaw)

        # If local_x < 0 => the lookahead point is "behind" in the forward axis => reverse
        forward_motion = local_x > 0.0

        # Compute alpha in local coordinates
        alpha = math.atan2(local_y, abs(local_x))  # abs(local_x) so alpha is in [−pi/2, pi/2]

        # Pure Pursuit steering:
        #   delta = atan( 2*L*sin(alpha) / lookahead_distance )
        # Make sure to keep sign for alpha (left = +, right = -).
        steering_angle = math.atan2(2.0 * self.vehicle_wheelbase * math.sin(alpha),
                                    self.lookahead_distance)

        if not forward_motion and self.reverse_improvement:
            steering_angle = -0.8*steering_angle

        # kappa ~ 2 * sin(alpha) / lookahead_distance
        # speed_ff = 1 / sqrt(kappa + epsilon)
        epsilon = 0.001
        kappa = 2.0 * abs(math.sin(alpha)) / max(self.lookahead_distance, 0.001)
        speed_feedforward = 1.0 / math.sqrt(kappa + epsilon)  # naive
        speed_feedforward = np.clip(speed_feedforward, 0.1, self.max_speed)
        distance_to_goal = self.distance_to_goal()
        pid_out = self.pid_velocity(distance_to_goal, speed_feedforward, self.current_velocity)


        if not forward_motion and self.reverse_improvement:
            pid_out = -abs(pid_out)  # negative speed
            pid_out = 0.2*pid_out

        # Clip final speed to [min_speed, max_speed]
        final_speed = float(np.clip(pid_out, self.min_speed, self.max_speed))

        return steering_angle, final_speed

    def pid_velocity(self, distance_to_goal, feedforward_speed, current_speed):
        """
        This function implements a PID controller for velocity. 
        The 'distance_to_goal' is used to scale the feedforward speed, effectively slowing down 
        when close to the goal. Then a PID correction is applied based on the velocity error.
        """
        dt = self.timer_period
        scale = min(distance_to_goal / 2.0, 1.0)
        desired_speed = feedforward_speed * scale
        error = desired_speed - current_speed
        self.integral_vel += error * dt
        derivative_vel = (error - self.last_vel_error) / dt if dt > 1e-8 else 0.0

        p_term = self.kp_vel * error
        i_term = self.ki_vel * self.integral_vel
        d_term = self.kd_vel * derivative_vel
        pid_output = p_term + i_term + d_term

        self.last_vel_error = error
        velocity_cmd = feedforward_speed + pid_output
        return velocity_cmd

    def distance_to_goal(self):
        """Return the straight-line distance from current pose to the final goal pose."""
        if not self.goal_pose:
            return 0.0
        gx = self.goal_pose.pose.position.x
        gy = self.goal_pose.pose.position.y
        ex = self.ego_pose.pose.position.x
        ey = self.ego_pose.pose.position.y
        return math.sqrt((gx - ex)**2 + (gy - ey)**2)

    def is_goal_reached(self):
        """Returns whether close enough to the goal"""
        dist = self.distance_to_goal()
        return dist < self.goal_tolerance

def main(args=None):
    '''main function'''
    rclpy.init(args=args)
    node = TrajectoryNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
    