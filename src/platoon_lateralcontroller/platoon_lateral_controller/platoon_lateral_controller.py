import rclpy  # Import ROS 2 client library
from rclpy.node import Node  # Import the Node class from rclpy
from geometry_msgs.msg import Twist  # Import the Twist message type from geometry_msgs
from ackermann_msgs.msg import AckermannDrive  # Import the AckermannDrive message type from ackermann_msgs
import math  # Import the math library

class LateralControllerNode(Node):  # Define a class named LateralControllerNode that inherits from Node

    def __init__(self):  # Define the initialization method for the class
        super().__init__('platoon_lateral_controller')  # Initialize the Node with the name 'platoon_lateral_controller'

        # Load vehicle parameters
        self.wheelbase = self.declare_parameter('wheelbase', 2.5).value  # Declare a parameter 'wheelbase' with a default value of 2.5 meters
        self.max_steering_angle = self.declare_parameter('max_steering_angle', 0.5).value  # Declare a parameter 'max_steering_angle' with a default value of 0.5 radians

        # Subscriber for Twist messages on the /trj_vel topic
        self.subscription = self.create_subscription(
            Twist,  # Message type to subscribe to
            '/trj_vel',  # Topic to subscribe to
            self.twist_callback,  # Callback function to handle messages
            10)  # Queue size for incoming messages
        self.subscription  # prevent unused variable warning
        self.get_logger().info('Subscriber part of the node has been started.')  # Log info about the subscriber

        # Publisher for AckermannDrive messages
        self.publisher_ = self.create_publisher(AckermannDrive, '/ackermann_cmd', 10)  # Create a publisher for AckermannDrive messages on the /ackermann_cmd topic
        timer_period = 1.0  # Set the timer period to 1.0 seconds
        self.timer = self.create_timer(timer_period, self.timer_callback)  # Create a timer that calls the timer_callback every 1.0 seconds
        self.get_logger().info('Publisher part of the node has been started.')  # Log info about the publisher

        # Store the latest velocity message
        self.latest_velocity = None  # Initialize a variable to store the latest Twist message

    def twist_callback(self, msg):  # Define the callback function for Twist messages
        # Handle the received Twist message
        linear = msg.linear  # Extract the linear component of the message
        angular = msg.angular  # Extract the angular component of the message
        self.get_logger().info(f'Received velocity: linear=({linear.x}, {linear.y}, {linear.z}), angular=({angular.x}, {angular.y}, {angular.z})')  # Log the received velocities

        # Store the latest velocity message
        self.latest_velocity = msg  # Update the latest velocity message

    def timer_callback(self):  # Define the callback function for the timer
        if self.latest_velocity:  # Check if there is a latest velocity message
            # Compute the steering angle based on the latest velocity
            steering_angle = self.compute_steering_angle(self.latest_velocity)  # Compute the steering angle

            # Create and publish the AckermannDrive message
            ackermann_msg = AckermannDrive()  # Create a new AckermannDrive message
            ackermann_msg.steering_angle = steering_angle  # Set the steering angle in the message
            ackermann_msg.steering_angle_velocity = 2.0  # Set the steering angle velocity in the message
            ackermann_msg.speed = 0.0  # Set the speed in the message
            self.publisher_.publish(ackermann_msg)  # Publish the AckermannDrive message
            self.get_logger().info(f'Publishing AckermannDrive command: steering_angle={ackermann_msg.steering_angle}, steering_angle_velocity: {ackermann_msg.steering_angle_velocity},speed={ackermann_msg.speed}')  # Log the published message details

    def compute_steering_angle(self, velocity):  # Define a method to compute the steering angle
        # Compute the steering angle based on Ackermann steering geometry
        linear_speed = velocity.linear.x  # Extract the linear speed from the velocity message
        angular_velocity = velocity.angular.z  # Extract the angular velocity from the velocity message

        if linear_speed != 0:  # Check if linear speed is not zero
            steering_angle = math.atan2(self.wheelbase * angular_velocity, linear_speed)  # Compute the steering angle using Ackermann geometry
        else:  # If linear speed is zero
            steering_angle = 0.0  # Set the steering angle to zero

        # Ensure the steering angle is within the limits
        steering_angle = max(min(steering_angle, self.max_steering_angle), -self.max_steering_angle)  # Clamp the steering angle within the allowed range

        return steering_angle  # Return the computed steering angle

def main(args=None):  # Define the main function
    rclpy.init(args=args)  # Initialize ROS 2

    # create node
    platoon_lateral_controller = LateralControllerNode()  # Create an instance of LateralControllerNode

    try:
        # use node
        rclpy.spin(platoon_lateral_controller)  # Keep the node running
    except KeyboardInterrupt:  # Handle keyboard interrupt
        pass

    # destroy node
    platoon_lateral_controller.destroy_node()  # Destroy the node
    rclpy.shutdown()  # Shutdown ROS 2

if __name__ == '__main__':  # Check if the script is being run directly
    main()  # Call the main function
