'''
This node represents the decision component of team Platoon.

author: Harsh Patil@example.com
date: December 2024
'''
import time
import threading
import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Bool
from yasmin_msgs.msg import State as StateMsg
from yasmin import State, Blackboard, StateMachine
from yasmin_viewer import YasminViewerPub
from platoon_msgs.msg import UserInputs, LvAnswer


class ManuallyControlledState(State):
    """
    Class for the manual state
    """
    def __init__(self, fsm_node):
        super().__init__(["request_initiated"])
        self.fsm_node = fsm_node

    def execute(self, blackboard: Blackboard) -> str:
        """
        Execute the state.
        """
        print("Executing ManuallyControlledState")
        blackboard.current_state = "manual"
        while not blackboard.user_request_list:
            if blackboard.stop:
                return "manual"  # Exit if stop is set
            time.sleep(0.1)
        return "request_initiated"

    def get_outcomes(self):
        """
        Return all possible outcomes.
        """
        return ["request_initiated"]


class ObstacleInfrontState(State):
    """
    Class for the obstacle infront state
    """
    def __init__(self, fsm_node):
        super().__init__(["manual", "joining"])
        self.fsm_node = fsm_node

    def execute(self, blackboard: Blackboard) -> str:
        """
        Execute the state.
        """
        print("Executing ObstacleInfrontState")
        blackboard.current_state = "obstacle_infront"

        while True:
            if blackboard.stop:
                print("[DEBUG] Stopping FSM, remaining in 'obstacle_infront'.")
                return "joining"
            if not blackboard.obstacle:
                print("[DEBUG] Obstacle cleared, transitioning to 'joining'.")
                return "joining"
            if blackboard.user_confirmes_takeover:
                print("[DEBUG] Transitioning to 'manual' due to user takeover confirmation.")
                return "manual"
            time.sleep(0.05)

    def get_outcomes(self):
        """
        Return all possible outcomes.
        """
        return ["manual", "joining"]


class PlatooningState(State):
    """
    Class for the platooning state
    """
    def __init__(self, fsm_node):
        super().__init__(["leaving"])
        self.fsm_node = fsm_node

    def execute(self, blackboard: Blackboard) -> str:
        """
        Execute the state.
        """
        print("Executing PlatooningState")
        blackboard.current_state = "platooning"
        while not (blackboard.reached_end_location or blackboard.user_initiates_leaving):
            if blackboard.stop:
                return "manual"
            time.sleep(0.1)
        return "leaving"
    def get_outcomes(self):
        """
        Return all possible outcomes.
        """
        return ["leaving"]




class LeavingState(State):
    """
    Class for the leaving state
    """
    def __init__(self, fsm_node):
        super().__init__(["manual"])
        self.fsm_node = fsm_node

    def execute(self, blackboard: Blackboard) -> str:
        """
        Execute the state.
        """
        print("Executing LeavingState")
        blackboard.current_state = "leaving"
        while not blackboard.leaving_finished:
            if blackboard.stop:
                return "manual"
            time.sleep(0.1)
        return "manual"

    def get_outcomes(self):
        """
        Return all possible outcomes.
        """
        return ["manual"]


class RequestInitiatedState(State):
    """
    Class for the request initiated state
    """
    def __init__(self, fsm_node):
        super().__init__(["joining", "manual"])
        self.fsm_node = fsm_node

    def execute(self, blackboard: Blackboard) -> str:
        """
        Execute the state.
        """
        print("Executing RequestInitiatedState")
        blackboard.current_state = "request_initiated"
        while True:
            if blackboard.stop:
                return "manual"
            if blackboard.user_confirms_handover and blackboard.lv_acceptance:
                return "joining"
            if blackboard.user_rejects_initiation or blackboard.lv_deny:
                return "manual"

    def get_outcomes(self):
        """
        Return all possible outcomes.
        """
        return ["joining", "manual"]



class JoiningState(State):
    """
    Class for the joining state
    """
    def __init__(self, fsm_node):
        super().__init__(["manual", "platooning", "obstacle_infront"])
        self.fsm_node = fsm_node

    def execute(self, blackboard: Blackboard) -> str:
        """
        Execute the state.
        """
        blackboard.current_state = "joining"

        while True:
            if blackboard.stop:
                return "manual"

            if blackboard.obstacle:
                print("[DEBUG] Transitioning to 'obstacle_infront' due to obstacle.")
                return "obstacle_infront"

            if blackboard.user_aborts_joining:
                print("[DEBUG] Transitioning to 'manual' due to user abort.")
                return "manual"

            if (blackboard.numberplate_received and
                str(blackboard.expected_numberplate).replace(' ', '') ==
                str(blackboard.detected_numberplate).replace(' ', '')):
                blackboard.numberplate_received = False
                print("[DEBUG] Transitioning to 'platooning' as plates match.")
                return "platooning"

            # Stay in 'joining' if no other conditions are met
            time.sleep(0.05)

    def get_outcomes(self):
        """
        Return all possible outcomes.
        """
        return ["manual", "platooning", "obstacle_infront"]


class Platoon_Decision_Component(Node):
    """
    ROS2 node representing the platoon_decision_component
    """
    def __init__(self, blackboard):
        super().__init__('platoon_decision_component')
        self.blackboard = blackboard
        self.fsm = None  # FSM instance
        self.fsm_thread = None  # FSM execution thread
        self.stop_fsm = threading.Event()
        timer_period = 0.05  # seconds
        # create publisher for the vehicle state
        self.publisher_state = self.create_publisher(StateMsg, '/vehicle_state', 1)
        # subscribers for lv_answer and user_inputs
        self.subscription_lv = self.create_subscription(LvAnswer,
                                                         '/lv_answer', self.lv_callback, 1)
        self.subscription_user = self.create_subscription(UserInputs,
                                                           '/user_inputs', self.user_callback, 1)
        self.subscription_expected_np = self.create_subscription(String,
                                                                  '/expected_numberplate',
                                                                    self.expected_np_callback, 1)
        self.subscription_detected_np = self.create_subscription(String,
                                                                  '/numberplate',
                                                                    self.detected_np_callback, 1)
        self.subscription_obstacle = self.create_subscription(Bool,
                                                               '/obstacle',
                                                                 self.obstacle_callback, 1)
        # create timer
        self.timer = self.create_timer(timer_period, self.timer_callback)
        self.old_np = 'B'

    def timer_callback(self):
        """
        Callback for the timer. Executed every timer period
        """
        state_msg = StateMsg()
        state_msg.name = self.blackboard.current_state
        if self.blackboard.current_state == 'manual':
            state_msg.id = 0
        elif self.blackboard.current_state == 'request_initiated':
            state_msg.id = 1
        elif self.blackboard.current_state == 'joining':
            state_msg.id = 2
        elif self.blackboard.current_state == 'obstacle_infront':
            state_msg.id = 3
        elif self.blackboard.current_state == 'platooning':
            state_msg.id = 4
        elif self.blackboard.current_state == 'leaving':
            state_msg.id = 5
        self.publisher_state.publish(state_msg)

    def obstacle_callback(self, data):
        """
        Callback for /obstacle. Store it on blackboard.
        """
        self.blackboard.obstacle = data.data

    def lv_callback(self, data):
        """
        Callback for /lv_answer. Store it on the blackboard.
        """
        self.blackboard.lv_acceptance = data.accept
        self.blackboard.lv_deny = data.deny


    def detected_np_callback(self, data):
        """
        Callback for the detected numberplate. Check if valid and if so store it on blackboard.
        """
        list_possible_numberplates = [
            'MC-RL04', 'MC-KS05', 'MC-AX06'
        ]
        if str(data.data).replace(' ', '') in list_possible_numberplates:
            self.blackboard.detected_numberplate = data.data
            self.blackboard.numberplate_received = True



    def expected_np_callback(self, data):
        """
        Callback for the expected numberplate. Store it on blackboard
        """
        self.blackboard.expected_numberplate = data.data

    def user_callback(self, data):
        """
        Callback for the user inputs. Store them on the blackboard
        """
        self.blackboard.user_request_list = data.request_list
        self.blackboard.user_rejects_initiation = data.reject_initiation
        self.blackboard.user_confirms_handover = data.confirm_handover
        self.blackboard.user_aborts_joining = data.abort_joining
        self.blackboard.user_confirmes_takeover = data.confirm_takeover
        self.blackboard.user_initiates_leaving = data.initiate_leaving



    def set_initial_state(self, fsm: StateMachine, initial_state: str):
        """
        Set the initial state of the FSM. Needed for proper testing.
        """
        fsm.set_start_state(initial_state)
        self.blackboard.current_state = initial_state


    def restart_fsm(self, fsm: StateMachine):
        """
        Restart the FSM thread with the updated state. Needed for proper testing.
        """
        if self.fsm_thread and self.fsm_thread.is_alive():
            self.stop_fsm.set()
            self.fsm_thread.join()
        self.fsm = fsm
        self.stop_fsm.clear()
        def run_fsm():
            while not self.stop_fsm.is_set():
                fsm.execute(self.blackboard)
        self.fsm_thread = threading.Thread(target=run_fsm, daemon=True)
        self.fsm_thread.start()


def main(args=None):
    """
    Main function to run the node
    """
    rclpy.init(args=args)
    # Create a StateMachine
    sm = StateMachine(outcomes=["finished"])
    # Create and set blackboard
    blackboard = Blackboard()
    blackboard.stop = False
    blackboard.user_request_list = False
    blackboard.user_rejects_initiation = False
    blackboard.user_confirms_handover = False
    blackboard.user_aborts_joining = False
    blackboard.user_confirmes_takeover = False
    blackboard.lv_acceptance = False
    blackboard.lv_deny = False
    blackboard.final_state = False
    blackboard.expected_numberplate = 'A'
    blackboard.detected_numberplate = 'B'
    blackboard.leaving_finished = False
    blackboard.reached_end_location = False
    blackboard.user_initiates_leaving = False
    blackboard.numberplate_received = False
    blackboard.obstacle = False
    blackboard.previous_state = "manual"
    blackboard.current_state = "manual"

    platoon_decision_component = Platoon_Decision_Component(blackboard)

    sm.add_state("manual", ManuallyControlledState(platoon_decision_component),
                  transitions={"request_initiated": "request_initiated"})
    sm.add_state("request_initiated", RequestInitiatedState(platoon_decision_component),
                  transitions={"joining": "joining", "manual": "manual"})
    sm.add_state("joining", JoiningState(platoon_decision_component),
                  transitions={"manual": "manual", "obstacle_infront": "obstacle_infront",
                                "platooning": "platooning"})
    sm.add_state("obstacle_infront", ObstacleInfrontState(platoon_decision_component),
                  transitions={"manual": "manual", "joining": "joining"})
    sm.add_state("platooning", PlatooningState(platoon_decision_component),
                  transitions={"leaving": "leaving"})
    sm.add_state("leaving", LeavingState(platoon_decision_component),
                  transitions={"manual": "manual"})
    platoon_decision_component.fsm = sm
    platoon_decision_component.set_initial_state(sm, "manual")
    YasminViewerPub("YASMIN_DEMO", sm)

    def execute_fsm():
        try:
            while rclpy.ok():
                outcome = sm.execute(blackboard)
        except Exception as e:
            platoon_decision_component.get_logger().error(f"Error during FSM execution: {e}")

    fsm_thread = threading.Thread(target=execute_fsm)
    fsm_thread.start()

    rclpy.spin(platoon_decision_component)


    fsm_thread.join()
    platoon_decision_component.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
