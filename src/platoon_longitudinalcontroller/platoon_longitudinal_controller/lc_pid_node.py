import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, AccelStamped
from std_msgs.msg import Float64
from builtin_interfaces.msg import Time

class LongitudinalNode(Node):
    def __init__(self):
        super().__init__('platoon_longitudinal_controller')

        # Declare 'kp' parameter with a default value of 1.0
        self.declare_parameter('kp', 1.0)

        # Get the current value of 'kp'
        self.kp = self.get_parameter('kp').get_parameter_value().double_value
        self.get_logger().info(f'Initial kp value: {self.kp}')

        # Initialize other PID parameters
        self.ki = 0.5
        self.kd = 0.2

        # PID state variables
        self.integral_error = 0.0
        self.previous_error = 0.0
        self.previous_time = self.get_clock().now()

        # Target and current velocity
        self.target_velocity = 0.0
        self.current_velocity = 0.0

        # Subscriber for target velocity (Twist message from trajectory planner)
        self.subscription = self.create_subscription(
            Twist,
            '/trj_vel',
            self.twist_callback,
            10)
        self.get_logger().info('Subscribed to /trj_vel for target velocity updates.')

        # Publisher for AccelStamped messages
        self.publisher_ = self.create_publisher(AccelStamped, '/accel_command', 10)

        # Additional publishers for current velocity and error
        self.current_velocity_pub = self.create_publisher(Float64, '/current_velocity', 10)
        self.error_pub = self.create_publisher(Float64, '/error', 10)

        # Timer for PID control loop
        timer_period = 0.1  # 10 Hz
        self.timer = self.create_timer(timer_period, self.timer_callback)

        # Periodically check for parameter updates
        self.create_timer(1.0, self.check_for_parameters)

        self.get_logger().info('Publisher part of the node has been started.')

    def twist_callback(self, msg):
        # Update the target velocity based on data from the trajectory planner
        self.target_velocity = msg.linear.x  # Assuming longitudinal control is on the x-axis
        self.get_logger().info(f'Received target velocity from trajectory planner: {self.target_velocity}')

    def check_for_parameters(self):
        # Check for the latest value of the 'kp' parameter
        new_kp = self.get_parameter('kp').get_parameter_value().double_value
        if new_kp != self.kp:
            self.kp = new_kp
            self.get_logger().info(f'Updated kp to {self.kp}')

    def timer_callback(self):
        # Get the latest value of 'kp' in each callback
        self.kp = self.get_parameter('kp').get_parameter_value().double_value

        # Calculate the current error
        error = self.target_velocity - self.current_velocity

        # Calculate time difference
        current_time = self.get_clock().now()
        time_delta = (current_time - self.previous_time).nanoseconds * 1e-9  # Convert to seconds

        # Log the target and current velocities for debugging
        self.get_logger().info(f'Target Velocity: {self.target_velocity}, Current Velocity: {self.current_velocity}')
        self.get_logger().info(f'Time Delta: {time_delta}')

        if time_delta > 0:
            # Update integral of error
            self.integral_error += error * time_delta

            # Calculate derivative of error
            derivative_error = (error - self.previous_error) / time_delta if time_delta > 0 else 0.0

            # PID output for acceleration (control signal)
            acceleration_command = (self.kp * error) + (self.ki * self.integral_error) + (self.kd * derivative_error)

            # Update current velocity based on acceleration command (simple integration for demonstration)
            self.current_velocity += acceleration_command * time_delta

            # Debug output for each component of the PID calculation
            self.get_logger().info(f'Error: {error}')
            self.get_logger().info(f'Integral of Error: {self.integral_error}')
            self.get_logger().info(f'Derivative of Error: {derivative_error}')
            self.get_logger().info(f'Computed Acceleration Command: {acceleration_command}')

            # Prepare the AccelStamped message
            msg = AccelStamped()
            msg.header.stamp = current_time.to_msg()
            msg.header.frame_id = 'base_link'
            msg.accel.linear.x = acceleration_command  # Publish the calculated acceleration
            msg.accel.linear.y = 0.0
            msg.accel.linear.z = 0.0
            msg.accel.angular.x = 0.0
            msg.accel.angular.y = 0.0
            msg.accel.angular.z = 0.0

            # Publish the acceleration command
            self.publisher_.publish(msg)
            self.get_logger().info(f'Publishing acceleration command: {acceleration_command}')

            # Publish current velocity
            current_velocity_msg = Float64()
            current_velocity_msg.data = self.current_velocity
            self.current_velocity_pub.publish(current_velocity_msg)

            # Publish error
            error_msg = Float64()
            error_msg.data = error
            self.error_pub.publish(error_msg)

            # Update previous error and time
            self.previous_error = error
            self.previous_time = current_time
        else:
            self.get_logger().warning('Time delta is zero or negative, skipping this iteration.')

def main(args=None):
    rclpy.init(args=args)

    # Create and run the LongitudinalNode
    longitudinal_controller_node = LongitudinalNode()

    try:
        rclpy.spin(longitudinal_controller_node)
    except KeyboardInterrupt:
        pass
    finally:
        longitudinal_controller_node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
