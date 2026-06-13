import rclpy
from rclpy.node import Node
from std_msgs.msg import String, UInt8
from platoon_msgs.msg import LvInfo, PlatoonList, UserInputs, LvAnswer, HvInfo
from geometry_msgs.msg import Pose, PoseStamped

class CommunicationHandler(Node):

    def __init__(self):
        super().__init__('communication_handler')

        # Publishers
        self.request_to_server_pub = self.create_publisher(HvInfo, '/request_to_server', 10)
        self.platoon_list_pub = self.create_publisher(PlatoonList, '/platoon_list', 10)
        self.expected_number_plate_pub = self.create_publisher(String, '/expected_numberplate', 10)
        self.lv_answer_pub = self.create_publisher(LvAnswer, '/lv_answer', 10)
        self.vacant_spot_pub = self.create_publisher(PoseStamped, '/vacant_spot', 10)

        # Subscribers
        self.lv_info_sub = self.create_subscription(LvInfo, '/lv_info', self.lv_info_callback, 10)
        self.user_inputs_sub = self.create_subscription(UserInputs, '/user_inputs', self.user_inputs_callback, 10)
        self.platoon_list_sub = self.create_subscription(PlatoonList, '/server_info', self.platoon_list_callback, 10)

        # Data storage
        self.current_lv_id = None
        self.platoon_list = None
        self.lv_answer = LvAnswer()
        self.get_logger().info("Communication Handler Node has started.")

    def lv_info_callback(self, msg):
        """Handles information about the lead vehicle."""
        self.lv_answer = msg.answer
        vacant_spot = PoseStamped()
        vacant_spot.pose = msg.vacant_spot
        vacant_spot.header.frame_id = 'map' 

        self.vacant_spot_pub.publish(vacant_spot)
        self.lv_answer_pub.publish(self.lv_answer)

    def user_inputs_callback(self, msg):
        """Handles user inputs and publishes the requested LV ID."""
        self.get_logger().info(f"Received /user_inputs: Selected LV ID = {msg.selected_lv_id}")

        self.current_lv_id = msg.selected_lv_id
        self.publish_request_to_server()
        self.publish_expected_numberplate()

    def platoon_list_callback(self, msg):
        """Handles the list of available platoons and republishes it for UI."""
        self.get_logger().info(f"Received /platoon_list with {len(msg.lv_id)} lead vehicles.")
        
        self.platoon_list = msg
        self.platoon_list_pub.publish(msg)
        
        self.publish_expected_numberplate()

    def publish_expected_numberplate(self):
        """Publishes the numberplate for the current LV ID on /expected_numberplate."""
        if self.current_lv_id and self.platoon_list:
            if self.current_lv_id in self.platoon_list.lv_id:
                index = self.platoon_list.lv_id.index(self.current_lv_id)
                numberplate = self.platoon_list.numberplate[index]

                self.get_logger().info(f"Matched LV ID {self.current_lv_id} to numberplate: {numberplate}")
                
                expected_msg = String()
                expected_msg.data = numberplate
                self.expected_number_plate_pub.publish(expected_msg)
            else:
                self.get_logger().warn(f"LV ID {self.current_lv_id} not found in the current platoon list.")
        else:
            self.get_logger().info("Cannot match LV ID to a numberplate: No LV ID or platoon list not available.")
    
    def publish_request_to_server(self):
        """Publishes HV information along with the request to the server."""
        if self.current_lv_id:
            hv_info_msg = HvInfo()
            hv_info_msg.lv_id = self.current_lv_id
            hv_info_msg.hv_id = 6  # Example HV ID
            hv_info_msg.destination = "Eastdale"
            hv_info_msg.numberplate = "MC-AX-06"
            hv_info_msg.car_model = "RRSPORT"
            hv_info_msg.colour = "White"
            hv_info_msg.eta = "15 min"
            hv_info_msg.distance = "10 km"

            self.request_to_server_pub.publish(hv_info_msg)
            self.get_logger().info(f"Published request to server with HV Info: {hv_info_msg}")
        else:
            self.get_logger().warn("No current LV ID selected, request to server not published.")


def main(args=None):
    rclpy.init(args=args)
    node = CommunicationHandler()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Node is shutting down.")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()