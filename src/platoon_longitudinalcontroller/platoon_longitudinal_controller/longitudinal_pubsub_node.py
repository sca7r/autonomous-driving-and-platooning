import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, AccelStamped
from builtin_interfaces.msg import Time

class LongitudinalNode(Node):

    def __init__(self):
        super().__init__('platoon_longitudinal_controller')

        # Subscriber for Twist messages on the /trj_vel topic
        self.subscription = self.create_subscription(
            Twist,
            '/trj_vel',
            self.twist_callback,
            10)
        self.subscription  # prevent unused variable warning
        self.get_logger().info('Subscriber part of the node has been started.')

        # Publisher for AccelStamped messages
        self.publisher_ = self.create_publisher(AccelStamped, '/accel_command', 10)
        timer_period = 0.5
        self.timer = self.create_timer(timer_period, self.timer_callback)
        self.get_logger().info('Publisher part of the node has been started.')

    def twist_callback(self, msg):
        # Handle the received Twist message
        linear = msg.linear
        angular = msg.angular
        self.get_logger().info(f'Received velocity: linear=({linear.x}, {linear.y}, {linear.z}), angular=({angular.x}, {angular.y}, {angular.z})')

    def timer_callback(self):
        msg = AccelStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'

        # Fill the acceleration data
        msg.accel.linear.x = 1.0
        msg.accel.linear.y = 0.0
        msg.accel.linear.z = 0.0
        msg.accel.angular.x = 0.0
        msg.accel.angular.y = 0.0
        msg.accel.angular.z = 0.5

        self.publisher_.publish(msg)
        self.get_logger().info('Publishing: "%s"' % msg)

def main(args=None):
    rclpy.init(args=args)

    # create node
    platoon_longitudinal_controller = LongitudinalNode()

    try:
        # use node
        rclpy.spin(platoon_longitudinal_controller)
    except KeyboardInterrupt:
        pass

    # destroy node
    platoon_longitudinal_controller.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
