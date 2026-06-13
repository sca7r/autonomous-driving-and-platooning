import rclpy
from rclpy.node import Node
from platoon_msgs.msg import UserCommands


class UI_Input(Node):
  def __init__(self):
    super().__init__("platoon_user_interface_input")
    self.publisher_UserCmd = self.create_publisher(UserCommands,'/User_Input_Commands' ,10)
    timer_period = 0.5
    self.timer = self.create_timer(timer_period, self.timer_callback)
    self.count = 0
    self.get_logger().info("Node has been started")

    
  def timer_callback(self):
    inputs = UserCommands()
    inputs.data = [False, False, False, False]
     
     
    # get user inputs
    try:
      user_input = int(input("1: Initiate Request\n2:Abort Request\n3:Confirm Handover\n4:Abort Joining\nEnter your choice: "))
    except ValueError:
      self.get_logger().warn("Invalid input. Please enter an integer from 1 to 4.")
      return
    if user_input not in [1, 2, 3, 4]:
      self.get_logger().warn("Invalid input. Please enter a number from 1 to 4.")
      return
    inputs.data[user_input - 1] = True
    self.publisher_UserCmd.publish(inputs)
    self.get_logger().info(f'Published UserCommands: {inputs.data}')

    

def main(args=None):
    rclpy.init(args=args)
    node = UI_Input()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
  main()
