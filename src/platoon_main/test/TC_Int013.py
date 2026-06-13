import pytest
import rclpy
from rclpy.node import Node
from platoon_msgs.msg import PlatoonList  # Adjust the message type to match your /platoon_list
from std_msgs.msg import String

@pytest.mark.ros2_integration_test
def test_platoon_list_published():
    """Test that the correct platoon list data is published to /platoon_list."""
    
    rclpy.init()

    # Create a temporary ROS 2 node to test the subscription
    node = Node("test_platoon_list_subscriber")

    # Define the expected data (you should match the data structure to the message type)
    expected_platoon_data = [
        {"lv_id": 7, "numberplate": 'MC-AX 06', "destination": 'Northgate', "eta": 20, "distance_to_destination": 17.399999618530273},
        {"lv_id": 4, "numberplate": 'MC-RL 04', "destination": 'Westport', "eta": 28, "distance_to_destination": 25.799999237060547}
    ]
    
    # Create a list to store received platoon data
    received_platoon_list = []

    # Define a callback function to handle incoming /platoon_list messages
    def platoon_list_callback(msg):
        # Assuming the message contains a list of platoon vehicle information
        for lv_id, numberplate, destination, eta, distance in zip(msg.lv_id, msg.numberplate, msg.destination, msg.eta, msg.distance_to_destination):
            received_platoon_list.append({
                "lv_id": lv_id,
                "numberplate": numberplate,
                "destination": destination,
                "eta": eta,
                "distance_to_destination": distance
            })

    # Subscribe to the /platoon_list topic
    node.create_subscription(PlatoonList, '/platoon_list', platoon_list_callback, 10)

    # Give some time for the topic to receive messages and for the subscribers to process the data
    rclpy.spin_once(node, timeout_sec=2.0)

    # Verify that the received data matches the expected platoon list
    assert len(received_platoon_list) == len(expected_platoon_data), "Platoon list length mismatch"
    for expected, received in zip(expected_platoon_data, received_platoon_list):
        assert expected["lv_id"] == received["lv_id"], f"Expected lv_id {expected['lv_id']}, but got {received['lv_id']}"
        assert expected["numberplate"] == received["numberplate"], f"Expected numberplate {expected['numberplate']}, but got {received['numberplate']}"
        assert expected["destination"] == received["destination"], f"Expected destination {expected['destination']}, but got {received['destination']}"
        assert expected["eta"] == received["eta"], f"Expected eta {expected['eta']}, but got {received['eta']}"
        assert expected["distance_to_destination"] == received["distance_to_destination"], f"Expected distance_to_destination {expected['distance_to_destination']}, but got {received['distance_to_destination']}"

    # Shutdown ROS2
    rclpy.shutdown()

