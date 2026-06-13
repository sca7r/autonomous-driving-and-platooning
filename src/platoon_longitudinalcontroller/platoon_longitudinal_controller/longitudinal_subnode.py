import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

class LongitudinalSubscriber(Node):

    def __init__(self):
        super().__init__('longitudinal_subnode')
        
        # Subscriber for Twist messages on the /trj_vel topic
        self.subscription = self.create_subscription(
            Twist,
            '/trj_vel',
            self.twist_callback,
            10)
        self.subscription  # prevent unused variable warning
        self.get_logger().info('Subscriber node has been started.')

    def twist_callback(self, msg):
        # Handle the received Twist message
        linear = msg.linear
        angular = msg.angular
        self.get_logger().info(f'Received velocity: linear=({linear.x}, {linear.y}, {linear.z}), angular=({angular.x}, {angular.y}, {angular.z})')

def main(args=None):
    rclpy.init(args=args)
    longitudinal_subnode = LongitudinalSubscriber()

    try:
        rclpy.spin(longitudinal_subnode)
    except KeyboardInterrupt:
        pass

    longitudinal_subnode.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

