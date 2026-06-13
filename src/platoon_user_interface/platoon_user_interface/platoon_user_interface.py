import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Pose
from platoon_msgs.msg import LvInfo, LvAnswer, PlatoonList, UserInputs
from mocap_msgs.msg import RigidBodies, RigidBody
from std_msgs.msg import UInt8
import math
from yasmin_msgs.msg import State
import time
import threading

class Platoon_User_Interface(Node):
    def __init__(self):
        super().__init__('platoon_user_interface')
        timer_period = 0.1  # seconds
        self.timer = self.create_timer(timer_period, self.timer_callback)
        self.publisher_lv_answer = self.create_publisher(LvAnswer, '/lv_answer', 1)
        self.publisher_vacant_spot = self.create_publisher(Pose, '/vacant_spot', 1)
        self.publisher_user_inputs = self.create_publisher(UserInputs, '/user_inputs', 1)
        self.subscription_lv_info = self.create_subscription(LvInfo, '/lv_info', self.lv_info_callback, 1)
        self.subscription_lv_info
        self.subscription_state = self.create_subscription(State, '/vehicle_state', self.state_callback, 1)
        self.subscription_state
        self.subscription_platoon_list = self.create_subscription(PlatoonList, '/platoon_list', self.platoon_list_callback, 1)
        self.subscription_platoon_list
        self.vacant_spot = Pose()
        self.lv_answer = LvAnswer()
        self.lv_answer.accept = False
        self.lv_answer.deny = False
        self.user_inputs = UserInputs()
        self.user_inputs.request_list = False
        self.user_inputs.reject_initiation = False
        self.user_inputs.confirm_handover = False
        self.user_inputs.abort_joining = False
        self.user_inputs.selected_lv_id = 0
        self.platoon_list = PlatoonList()
        self.vehicle_state = State()
        #self.input_thread = threading.Thread(target=self.handle_user_input)
        #self.input_thread.daemon = True
        #self.input_thread.start()
        



    def handle_user_input(self):
        time.sleep(0.5)
        #print(f'state {self.vehicle_state.name}')
        if self.vehicle_state.name == 'manual' and self.user_inputs.request_list is not True:
            self.user_inputs.abort_joining = False
            self.user_inputs.confirm_handover = False
            self.user_inputs.reject_initiation = False
            self.user_inputs.request_list = False
            self.user_inputs.selected_lv_id = 0
            initiate = input('Do you want to perform platooning? (yes/no):')
            if initiate == 'yes' or initiate == 'y':
                self.user_inputs.request_list = True
                self.publisher_user_inputs.publish(self.user_inputs)
                time.sleep(1)
                print('List of available platoons:')
                for index in range(len(self.platoon_list.lv_id)):
                    print(f"LV ID={self.platoon_list.lv_id[index]}, "
                        f"Numberplate={self.platoon_list.numberplate[index]}, "
                        f"Destination={self.platoon_list.destination[index]}, "
                        f"ETA={self.platoon_list.eta[index]}min, "
                        f"Distance={self.platoon_list.distance_to_destination[index]:.1f}km")
                    
                self.user_inputs.selected_lv_id = int(input('\nWhich Lead Vehicle do you want to join (LV_ID):'))
                self.publisher_user_inputs.publish(self.user_inputs)
                time.sleep(1)
        if self.vehicle_state.name == 'request_initiated' and self.user_inputs.reject_initiation is not True and self.user_inputs.confirm_handover is not True:
            self.user_inputs.abort_joining = False
            self.user_inputs.request_list = False
            while self.lv_answer.accept == False and self.lv_answer.deny == False:
                reject_init = input('Waiting for LVs respone\nDo you want to REJECT your initiation (yes/no):')
                if reject_init == 'yes' or reject_init == 'y':
                    self.user_inputs.reject_initiation = True
                    self.publisher_user_inputs.publish(self.user_inputs)
                    time.sleep(1)
                    return
                if reject_init == 'no' or reject_init == 'n':
                    self.publisher_user_inputs.publish(self.user_inputs)
                    time.sleep(1)
                    return
            if self.lv_answer.deny == True:
                print('The Lead Vehicle denied your request.')
                return
            elif self.lv_answer.accept == True:
                handover = input('The Lead Vehicle accepted your request.\nDo you want to CONFIRM HANDOVER and join the platoon (yes/no):')
                if handover == 'yes' or handover == 'y':
                    self.user_inputs.confirm_handover = True
                    self.publisher_user_inputs.publish(self.user_inputs)
                    time.sleep(1)
                    return
                else:
                    self.user_inputs.confirm_handover = False
                    self.publisher_user_inputs.publish(self.user_inputs)
                    time.sleep(1)
        if self.vehicle_state.name == 'joining' and self.user_inputs.abort_joining is not True:
            print('Your vehicle is now joining!')
            return
            abort = input('Your vehicle is now joining to platoon\nDo you want to ABORT joining (yes):')
            if abort == 'yes' or abort == 'y':
                self.user_inputs.abort_joining = True
                self.publisher_user_inputs.publish(self.user_inputs)
                print('Your car is now again in manual mode')
                time.sleep(1)

    

    def timer_callback(self):
        
        self.publisher_user_inputs.publish(self.user_inputs)
        self.publisher_vacant_spot.publish(self.vacant_spot)
        self.publisher_lv_answer.publish(self.lv_answer)
        self.handle_user_input()




    def lv_info_callback(self, data):
        self.lv_answer = data.answer
        self.vacant_spot = data.vacant_spot

       
            

    def platoon_list_callback(self, data):
       self.platoon_list = data


    def state_callback(self, data):
        self.vehicle_state = data


    
def main(args=None):
    rclpy.init(args=args)
    platoon_user_interface = Platoon_User_Interface()
    rclpy.spin(platoon_user_interface)
    platoon_user_interface.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
