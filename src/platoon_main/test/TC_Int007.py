import pytest
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import String
from platoon_msgs.msg import LvInfo, PlatoonList, UserInputs
from communication_handler.communication_handler_node import CommunicationHandler
from platoon_server.server_node import Platoon_Server  # Import your server node


@pytest.fixture(scope="module")
def communication_handler_test_node():
    """Fixture to set up the communication handler node and the server node."""
    rclpy.init()
    
    # Start Platoon_Server node to publish LvInfo
    server_node = Platoon_Server()
    executor = SingleThreadedExecutor()
    executor.add_node(server_node)

    # Start CommunicationHandler node to subscribe to /lv_info
    test_node = CommunicationHandler()
    executor.add_node(test_node)

    def run_executor():
        while rclpy.ok():
            executor.spin_once(timeout_sec=0.1)

    # Run executor in a separate thread
    import threading
    thread = threading.Thread(target=run_executor, daemon=True)
    thread.start()

    yield test_node, server_node

    # Shutdown the nodes and executor
    executor.shutdown()
    rclpy.shutdown()


def test_communication_handler_integration(communication_handler_test_node):
    test_node, server_node = communication_handler_test_node

    # Data storage for validation
    received_numberplate = []

    # Subscriber for /expected_numberplate
    def expected_numberplate_callback(msg):
        """Callback to capture the expected numberplate."""
        received_numberplate.append(msg.data)

    test_node.create_subscription(String, '/expected_numberplate', expected_numberplate_callback, 10)

    # Helper function to spin and wait
    def spin_and_wait(timeout_sec=1.0):
        import time
        start_time = time.time()
        while time.time() - start_time < timeout_sec:
            rclpy.spin_once(test_node, timeout_sec=0.1)

    # Publish LvInfo topic manually or trigger server response (this is where the server node comes into play)
    lv_info_msg = LvInfo()
    lv_info_msg.lv_id = 5
    lv_info_msg.numberplate = "MC-KS05"
    lv_info_msg.destination = "Eastdale"
    lv_info_msg.eta = "45 min"
    lv_info_msg.distance = "39.2 km"
    lv_info_msg.answer.accept = True
    lv_info_msg.answer.deny = False
    lv_info_msg.vacant_spot.position.x = 1.0
    lv_info_msg.vacant_spot.position.y = 1.0
    lv_info_msg.vacant_spot.position.z = 0.0

    # Publish the LvInfo message using Platoon_Server's publisher
    server_node.lv_info_pub.publish(lv_info_msg)
    spin_and_wait(1.0)  # Allow time for the message to be processed by CommunicationHandler

    # Publish platoon list to the CommunicationHandler
    platoon_list_msg = PlatoonList()
    platoon_list_msg.lv_id = [5]
    platoon_list_msg.numberplate = ["MC-KS05"]
    platoon_list_msg.destination = ["Eastdale"]
    platoon_list_msg.eta = [45]  # Integer values representing minutes
    platoon_list_msg.distance_to_destination = [39.2]  # Float values
    test_node.platoon_list_pub.publish(platoon_list_msg)
    spin_and_wait(1.0)  # Allow time for platoon list to be processed

    # Publish user input
    user_input_msg = UserInputs()
    user_input_msg.selected_lv_id = 5  # Select LV ID 5
    test_node.user_inputs_sub.callback(user_input_msg)  # Trigger the callback manually
    spin_and_wait(1.0)  # Allow time for numberplate to be matched

    # Validate /expected_numberplate output
    if not received_numberplate:
        pytest.fail("No data was published to /expected_numberplate.")
    assert received_numberplate[0] == "MC-KS05", f"Expected 'MC-KS05', but got '{received_numberplate[0]}'."

    # Validate platoon list processing
    assert test_node.platoon_list is not None, "Platoon list was not processed."
    assert len(test_node.platoon_list.lv_id) == 1, "Incorrect platoon list size."
    assert test_node.platoon_list.lv_id[0] == 5, "Platoon list LV ID does not match."

