import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Bool
from geometry_msgs.msg import Pose

class LV_Input(Node):
  def __init__(self):
    super().__init__("platoon_lead_vehicle")
    self.publisher_LV_certificate = self.create_publisher(Image,'/Certificate_image' ,10)
    self.publisher_LV_Response = self.create_publisher(Bool, '/Response_LV', 10)
    self.publisher_LV_Spot = self.create_publisher(Pose, '/Spot_info', 10)
    timer_period = 0.5
    self.timer = self.create_timer(timer_period, self.timer_callback)
    self.count = 0
    self.get_logger().info("Node has been started")

    
  def timer_callback(self):
    my_certificate = Image()
    my_response = Bool()
    my_spot = Pose()
    self.publisher_LV_certificate.publish(my_certificate)
    self.publisher_LV_Response.publish(my_response)
    self.publisher_LV_Spot.publish(my_spot)

    

def main(args=None):
    rclpy.init(args=args)
    node = LV_Input()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
  main()
