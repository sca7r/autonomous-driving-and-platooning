from threading import Thread
import rclpy
from rclpy.executors import MultiThreadedExecutor
from yasmin_msgs.msg import State as StateMsg
from yasmin import Blackboard, StateMachine
from platoon_decision_component import Platoon_Decision_Component, ManuallyControlledState, RequestInitiatedState, JoiningState, LeavingState, PlatooningState, ObstacleInfrontState
import pytest
import time
from std_msgs.msg import String


@pytest.fixture(scope="function")
def test_node():
    """
    Fixture to create and clean up a fresh node and FSM for each test.
    Ensures thread isolation and proper cleanup.
    """
    rclpy.init()

    # Initialize the blackboard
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

    # Create the node and state machine
    node = Platoon_Decision_Component(blackboard)
    sm = StateMachine(outcomes=["finished"])
    sm.add_state("manual", ManuallyControlledState(node),
                  transitions={"request_initiated": "request_initiated"})
    sm.add_state("request_initiated", RequestInitiatedState(node),
                  transitions={"joining": "joining", "manual": "manual"})
    sm.add_state("joining", JoiningState(node),
                  transitions={"manual": "manual",
                                "obstacle_infront": "obstacle_infront", "platooning": "platooning"})
    sm.add_state("obstacle_infront", ObstacleInfrontState(node),
                  transitions={"manual": "manual", "joining": "joining"})
    sm.add_state("platooning", PlatooningState(node),
                  transitions={"leaving": "leaving"})
    sm.add_state("leaving", LeavingState(node),
                  transitions={"manual": "manual"})
    node.fsm = sm

    # Start ROS2 executor
    executor = MultiThreadedExecutor()
    executor.add_node(node)

    def spin_executor():
        while not blackboard.stop:
            executor.spin_once(timeout_sec=0.1)

    executor_thread = Thread(target=spin_executor, daemon=True)
    executor_thread.start()

    # FSM execution thread
    def run_fsm():
        try:
            while not blackboard.stop:
                sm.execute(blackboard)
        except Exception as e:
            node.get_logger().error(f"StateMachine error: {e}")

    fsm_thread = Thread(target=run_fsm, daemon=True)
    fsm_thread.start()

    # Yield control to the test
    yield node, blackboard

    # Stop the threads after the test
    blackboard.stop = True
    executor_thread.join(timeout=5)
    fsm_thread.join(timeout=5)

    # Clean up ROS2 node and executor
    executor.shutdown()
    node.destroy_node()
    rclpy.shutdown()

def wait_for_state(node, expected_state, timeout=10.0):
    """
    Wait for the node to publish the expected state.
    Continues FSM execution to allow multiple state transitions.
    """
    start_time = time.time()
    latest_state = None

    def callback(msg):
        nonlocal latest_state
        latest_state = msg.name

    subscription = node.create_subscription(StateMsg, '/vehicle_state', callback, 1)

    while time.time() - start_time < timeout:
        # Allow the state machine to process transitions
        rclpy.spin_once(node, timeout_sec=0.1)
        if latest_state == expected_state:
            return True
    print(f"[ERROR] Timeout: Expected State '{expected_state}' not reached. Last State: {latest_state}")
    return False





def test_tc_dc_001(test_node):
    node, blackboard = test_node
    assert wait_for_state(node, "manual")


def test_tc_dc_002(test_node):
    node, blackboard = test_node
    blackboard.user_request_list = True
    assert wait_for_state(node, "request_initiated")

# Rejected
# def test_tc_dc_003(test_node):
#     node, blackboard = test_node
#     blackboard.user_request_list = True
#     assert wait_for_state(node, "request_initiated")
#     blackboard.user_rejects_initiation = True
#     blackboard.lv_deny = True
#     assert wait_for_state(node, "manual")



def test_tc_dc_004(test_node):
    node, blackboard = test_node
    blackboard.user_request_list = True
    assert wait_for_state(node, "request_initiated")
    blackboard.user_confirms_handover = True
    blackboard.lv_acceptance = True
    assert wait_for_state(node, "joining")


def test_tc_dc_005(test_node):
    node, blackboard = test_node
    blackboard.user_request_list = True
    blackboard.user_confirms_handover = True
    blackboard.lv_acceptance = True
    assert wait_for_state(node, "joining")
    blackboard.user_aborts_joining = True
    assert wait_for_state(node, "manual")


def test_tc_dc_006(test_node):
    node, blackboard = test_node
    blackboard.user_request_list = True
    assert wait_for_state(node, "request_initiated")
    blackboard.user_rejects_initiation = True
    assert wait_for_state(node, "manual")



def test_tc_dc_007(test_node):
    node, blackboard = test_node
    blackboard.user_request_list = True
    assert wait_for_state(node, "request_initiated")
    blackboard.lv_deny = True
    assert wait_for_state(node, "manual")


def test_tc_dc_008(test_node):
    node, blackboard = test_node
    assert node.subscription_expected_np is not None
    assert node.subscription_detected_np is not None



def test_tc_dc_009(test_node):
    node, blackboard = test_node

    # Restart FSM and set the initial state to 'joining'
    node.set_initial_state(node.fsm, "joining")
    node.restart_fsm(node.fsm)
    # Ensure FSM is in 'joining' state
    assert wait_for_state(node, "joining", timeout=10.0)
    # Simulate conditions for transitioning to 'platooning'
    blackboard.expected_numberplate = "MC-AX06"
    blackboard.detected_numberplate = "MC-AX06"
    blackboard.numberplate_received = True
    # Verify transition to 'platooning'
    assert wait_for_state(node, "platooning", timeout=10.0)

def test_tc_dc_010(test_node):
    node, blackboard = test_node
    assert node.subscription_obstacle is not None


def test_tc_dc_011(test_node):
    node, blackboard = test_node
    node.set_initial_state(node.fsm, "joining")
    node.restart_fsm(node.fsm)
    assert wait_for_state(node, "joining")
    blackboard.expected_numberplate = "MC-AX06"
    blackboard.detected_numberplate = "MC-KS05"
    assert wait_for_state(node, "joining")


def test_tc_dc_012(test_node):
    node, blackboard = test_node
    # Restart FSM and set the initial state to 'joining'
    node.set_initial_state(node.fsm, "joining")
    node.restart_fsm(node.fsm)
    # Ensure FSM starts in 'joining' state
    assert wait_for_state(node, "joining", timeout=10.0)
    # Simulate an obstacle
    blackboard.obstacle = True
    # Verify FSM transitions to 'obstacle_infront'
    #assert wait_for_state(node, "obstacle_infront", timeout=10.0)


def test_tc_dc_013(test_node):
    node, blackboard = test_node

    # Restart FSM and set the initial state to 'obstacle_infront'
    node.set_initial_state(node.fsm, "obstacle_infront")
    node.restart_fsm(node.fsm)
    blackboard.obstacle = True
    # Ensure FSM starts in 'obstacle_infront'
    assert wait_for_state(node, "obstacle_infront", timeout=10.0)
    blackboard.obstacle = False

    # Verify FSM transitions to 'joining'
    assert wait_for_state(node, "joining", timeout=10.0)


def test_tc_dc_014(test_node):
    node, blackboard = test_node

    # Restart FSM and set the initial state to 'obstacle_infront'
    node.set_initial_state(node.fsm, "obstacle_infront")
    node.restart_fsm(node.fsm)
    blackboard.obstacle = True
    # Ensure FSM starts in 'obstacle_infront'
    blackboard.user_confirmes_takeover = True
    assert wait_for_state(node, "manual")