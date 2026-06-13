import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Pose
from platoon_msgs.msg import LvInfo, LvAnswer
from mocap_msgs.msg import RigidBodies
from std_msgs.msg import UInt8
import math

class Platoon_Lead_Vehicle(Node):
    def __init__(self):
        super().__init__('platoon_lead_vehicle')
        timer_period = 0.1  # seconds
        self.timer = self.create_timer(timer_period, self.timer_callback)
        self.publisher_response_lv = self.create_publisher(LvInfo, '/response_lv', 1)
        self.subscription_optitrack = self.create_subscription(RigidBodies, '/pose_modelcars', self.optitrack_callback, 1)
        self.subscription_request = self.create_subscription(UInt8, '/request_to_lv', self.request_callback, 1)

        # Parameters
        self.declare_parameter('lv_id', None)
        self.lv_id = int(self.get_parameter('lv_id').value)
        self.declare_parameter('distance', 0.5)
        self.distance = self.get_parameter('distance').value

        # Default values
        self.lv_position = Pose()
        self.vacant_spot = Pose()
        self.response_lv = LvInfo()
        self.lv_answer = LvAnswer()
        self.lv_answer.accept = False
        self.lv_answer.deny = False

        # Predefined data for lead vehicles
        self.platoon_data = {
            4: {"numberplate": "MC-RL04", "destination": "Westport", "eta": "28min", "distance": "25.8km"},
            5: {"numberplate": "MC-KS05", "destination": "Eastdale", "eta": "45min", "distance": "39.2km"},
            7: {"numberplate": "MC-AX06", "destination": "Northgate", "eta": "20min", "distance": "17.4km"},
        }

        if self.lv_id is not None:
            self.get_logger().info(f"Lead Vehicle ID (lv_id): {self.lv_id}")
            self.set_platoon_data()
        else:
            self.get_logger().warn("Lead Vehicle ID (lv_id) not set at startup.")

    def set_platoon_data(self):
        if self.lv_id in self.platoon_data:
            data = self.platoon_data[self.lv_id]
            #print(data)
            self.response_lv.lv_id = self.lv_id
            self.response_lv.numberplate = data["numberplate"]
            self.response_lv.destination = data["destination"]
            self.response_lv.eta = data["eta"]
            self.response_lv.distance = data["distance"]
            #print(self.response_lv)
        else:
            self.get_logger().error(f"No data available for LV ID {self.lv_id}.")

    def timer_callback(self):
        self.response_lv.answer = self.lv_answer
        self.response_lv.vacant_spot = self.vacant_spot
        #print(f'timer: {self.response_lv}')
        self.publisher_response_lv.publish(self.response_lv)

    def request_callback(self, request):
        if request.data != self.lv_id:
            return
        if not self.lv_answer.accept and not self.lv_answer.deny:
            print(f"Do you accept the joining request for LV ID {self.lv_id}? (yes/no)")
            answer = input("Enter your response: ")
            if answer.lower() in ['yes', 'y']:
                self.lv_answer.accept = True
                self.lv_answer.deny = False
                self.get_logger().info("Joining request accepted.")
            elif answer.lower() in ['no', 'n']:
                self.lv_answer.accept = False
                self.lv_answer.deny = True
                self.get_logger().info("Joining request denied.")
            else:
                print("Invalid input. Request unanswered.")

    def optitrack_callback(self, rigid_bodies_msg: RigidBodies):
        for rigid_body_temp in rigid_bodies_msg.rigidbodies:
            if rigid_body_temp.rigid_body_name == str(self.lv_id):
                self.lv_position.position = rigid_body_temp.pose.position
                self.lv_position.orientation = rigid_body_temp.pose.orientation
                self.calc_vacant_spot()
                break

    def calc_vacant_spot(self):
        q_x, q_y, q_z, q_w = (
            self.lv_position.orientation.x,
            self.lv_position.orientation.y,
            self.lv_position.orientation.z,
            self.lv_position.orientation.w,
        )
        siny_cosp = 2 * (q_w * q_z + q_x * q_y)
        cosy_cosp = 1 - 2 * (q_y * q_y + q_z * q_z)
        lv_yaw = math.atan2(siny_cosp, cosy_cosp)
        self.vacant_spot.position.x = self.lv_position.position.x - math.cos(lv_yaw) * self.distance
        self.vacant_spot.position.y = self.lv_position.position.y - math.sin(lv_yaw) * self.distance
        self.vacant_spot.position.z = self.lv_position.position.z
        self.vacant_spot.orientation = self.lv_position.orientation

def main(args=None):
    rclpy.init(args=args)
    platoon_lead_vehicle = Platoon_Lead_Vehicle()
    rclpy.spin(platoon_lead_vehicle)
    platoon_lead_vehicle.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()



if __name__ == '__main__':
    main()

