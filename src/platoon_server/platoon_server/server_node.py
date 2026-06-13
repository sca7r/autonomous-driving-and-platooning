"""
Platoon Server Node Module

This ROS2 server node manages lead vehicle information, platoon requests,
and communication between host and lead vehicles.
"""

import rclpy
from rclpy.node import Node
from platoon_msgs.msg import LvInfo, PlatoonList, HvInfo


class PlatoonServer(Node):
    """
    ROS2 Server Node for handling platoon and lead vehicle information.
    """

    def __init__(self):
        """Initialize the Platoon Server Node."""
        super().__init__('platoon_server')
        timer_period = 0.05  # seconds
        self.timer = self.create_timer(timer_period, self.timer_callback)

        self.response_lv_sub = self.create_subscription(
            LvInfo, '/response_lv', self.response_lv_callback, 10
        )
        self.request_to_server_sub = self.create_subscription(
            HvInfo, '/request_to_server', self.request_to_server_callback, 10
        )

        self.lv_info_pub = self.create_publisher(LvInfo, '/lv_info', 10)
        self.server_info_pub = self.create_publisher(PlatoonList, '/server_info', 10)
        self.request_to_lv_pub = self.create_publisher(HvInfo, '/request_to_lv', 10)

        self.active_platoons = {}
        self.request_hv_info = HvInfo()
        self.response_lv = LvInfo()
        self.platoon_list = PlatoonList()

        self.get_logger().info("Server Node initialized and waiting for requests...")

    def timer_callback(self):
        """Publishes periodic updates on lead vehicle and platoon list."""
        self.lv_info_pub.publish(self.response_lv)
        self.server_info_pub.publish(self.platoon_list)
        self.request_to_lv_pub.publish(self.request_hv_info)

    def response_lv_callback(self, msg):
        """
        Processes lead vehicle response messages and updates active platoon list.
        
        Args:
            msg (LvInfo): Lead vehicle information message.
        """
        self.active_platoons[msg.lv_id] = {
            "numberplate": msg.numberplate,
            "destination": msg.destination,
            "eta": msg.eta,
            "distance": msg.distance,
        }

        self.response_lv.lv_id = msg.lv_id
        if self.response_lv.lv_id == self.request_hv_info.lv_id:
            self.response_lv.answer.accept = msg.answer.accept
            self.response_lv.answer.deny = msg.answer.deny
            self.response_lv.vacant_spot = msg.vacant_spot

        self.platoon_list.lv_id = list(self.active_platoons.keys())
        self.platoon_list.numberplate = [
            v["numberplate"] for v in self.active_platoons.values()
        ]
        self.platoon_list.destination = [
            v["destination"] for v in self.active_platoons.values()
        ]
        self.platoon_list.eta = [
            int(v["eta"].replace("min", "").strip()) for v in self.active_platoons.values()
        ]
        self.platoon_list.distance_to_destination = [
            float(v["distance"].replace("km", "").strip())
            for v in self.active_platoons.values()
        ]

    def request_to_server_callback(self, msg):
        """
        Handles requests from host vehicles to join a platoon.
        
        Args:
            msg (HvInfo): Host vehicle request information.
        """
        self.get_logger().info(f"Received request to join lead vehicle ID: {msg.lv_id}")

        if msg.lv_id in self.active_platoons:
            self.request_hv_info = msg  # Store the full HvInfo message
            self.get_logger().info(f"Request sent to lead vehicle with ID {msg.lv_id}.")
        else:
            self.get_logger().warn(f"Invalid lead vehicle ID {msg.lv_id}. Request not sent.")


def main(args=None):
    """Main function to initialize and run the server node."""
    rclpy.init(args=args)
    server_node = PlatoonServer()
    rclpy.spin(server_node)
    server_node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
