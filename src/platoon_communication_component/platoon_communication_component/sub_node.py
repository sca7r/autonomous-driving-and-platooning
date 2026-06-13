import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from platoon_msgs.msg import VehicleState
from platoon_msgs.msg import UserCommands
from std_msgs.msg import UInt8
from std_msgs.msg import Bool

class CommunicationSubNode(Node):

    def __init__(self):
        super().__init__('platoon_decision_component')
        timer_period = 0.5  # seconds
        self.publisher_ = self.create_publisher(UInt8, 'Vehicle_State', 1)
        self.subscription_ls = self.create_subscription(Bool, '/LV_Accepted_Joining', self.lv_callback, 1)
        self.subscription_user = self.create_subscription(UserCommands, '/User_Command', self.user_callback, 1)
        self.timer = self.create_timer(timer_period, self.timer_callback)
        self.subscription_ls  # prevent unused variable warning
        self.subscription_user
        self.i = 0

    def timer_callback(self):
        msg = UInt8()
        msg.data = self.i
        self.publisher_.publish(msg)
        self.get_logger().info('Publishing: "%s"' % msg.data)
        self.i += 1
        if self.i == 3:
            self.i = 0

    def lv_callback(self, data):
        self.lv_anwser = data
        self.get_logger().info('Answer: %s' % str(data))
        
    def user_callback(self, data):
        self.user_commands = data
        self.get_logger().info('Answer: %s' % str(self.user_commands))

def main(args=None):
    rclpy.init(args=args)

    platoon_decision_component = CommunicationSubNode()

    rclpy.spin(platoon_decision_component)

    platoon_decision_component.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
