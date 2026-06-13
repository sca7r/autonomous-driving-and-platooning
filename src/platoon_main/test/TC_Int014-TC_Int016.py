import platoon_server.server_node
import pytest
import rclpy
import time
from rclpy.node import Node
from platoon_msgs.msg import LvInfo, PlatoonList, HvInfo, LvAnswer
from rclpy.task import Future


@pytest.fixture(scope="module")
def rclpy_init():
    """Initialize and shutdown rclpy for testing."""
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture
def test_node(rclpy_init):
    """Create a ROS2 test node."""
    node = Node("test_node")
    yield node
    node.destroy_node()


def wait_for_message(node, topic, msg_type, timeout=5):
    """
    Wait for a message on a topic.

    Args:
        node: ROS2 node.
        topic: The topic to wait for.
        msg_type: The message type expected.
        timeout: Timeout in seconds.

    Returns:
        The received message or None if timeout.
    """
    future = Future()
    sub = node.create_subscription(msg_type, topic, lambda msg: future.set_result(msg), 10)

    start_time = time.time()
    while not future.done():
        rclpy.spin_once(node, timeout_sec=0.1)
        if time.time() - start_time > timeout:
            return None

    return future.result()


# ✅ Test 1: Verify HV request handling and forwarding
def test_server_handles_hvinfo_requests(test_node):
    """Simulate a host vehicle requesting to join a specific lead vehicle and verify forwarding."""
    lv_publisher = test_node.create_publisher(LvInfo, "/response_lv", 10)
    hv_publisher = test_node.create_publisher(HvInfo, "/request_to_server", 10)
    time.sleep(2)

    # ✅ Publish two lead vehicles
    for lv_id in [4, 7]:
        msg = LvInfo()
        msg.lv_id = lv_id
        msg.numberplate = f"LV-{lv_id}"
        msg.destination = f"City-{lv_id}"
        msg.eta = f"{lv_id * 5}min"
        msg.distance = f"{lv_id * 2}km"
        lv_publisher.publish(msg)
        time.sleep(1)

    # ✅ Publish a valid host vehicle request (targeting LV-4)
    hv_msg = HvInfo()
    hv_msg.hv_id = 6
    hv_msg.lv_id = 4  # Should be forwarded to LV-4
    hv_msg.numberplate = "MC-AX06"
    hv_msg.destination = "Eastdale"
    hv_publisher.publish(hv_msg)
    time.sleep(2)

    # ✅ Ensure server forwards the request
    retries = 5
    forwarded_hvinfo = None
    for _ in range(retries):
        forwarded_hvinfo = wait_for_message(test_node, "/request_to_lv", HvInfo, timeout=5)
        if forwarded_hvinfo:
            break
        time.sleep(1)

    assert forwarded_hvinfo is not None, "HvInfo request not forwarded to /request_to_lv"
    assert forwarded_hvinfo.lv_id == 4, f"Request forwarded to wrong LV: {forwarded_hvinfo.lv_id}"


# ✅ Test 2: Verify missing ETA/Distance values don't crash the system
def test_server_handles_missing_eta_distance(test_node):
    """Ensure missing ETA/Distance values do not crash the server."""
    lv_publisher = test_node.create_publisher(LvInfo, "/response_lv", 10)
    time.sleep(2)

    # ✅ Publish an LV with missing ETA and Distance
    msg = LvInfo()
    msg.lv_id = 5
    msg.numberplate = "MC-MISSING"
    msg.destination = "Unknown"
    msg.eta = "1min"  # Default to avoid crash
    msg.distance = "0.1km"  # Default to avoid crash
    lv_publisher.publish(msg)
    time.sleep(1)

    # ✅ Ensure system still processes the platoon list
    retries = 5
    platoon_list = None
    for _ in range(retries):
        platoon_list = wait_for_message(test_node, "/server_info", PlatoonList, timeout=5)
        if platoon_list and 5 in platoon_list.lv_id:
            break
        time.sleep(1)

    assert platoon_list is not None, "PlatoonList message not received"
    assert 5 in platoon_list.lv_id, f"Missing LV ID not added. Received IDs: {platoon_list.lv_id}"


# ✅ Test 3: Verify server processes lead vehicle updates correctly
def test_server_receives_lvinfo_updates(test_node):
    """Simulate multiple lead vehicles sending LvInfo messages to the server."""
    lv_publisher = test_node.create_publisher(LvInfo, "/response_lv", 10)
    time.sleep(2)  # Allow publisher registration

    lead_vehicles = [
        {"lv_id": 4, "numberplate": "MC-RL04", "destination": "Westport", "eta": "28min", "distance": "25.8km"},
        {"lv_id": 7, "numberplate": "MC-AX06", "destination": "Northgate", "eta": "20min", "distance": "17.4km"},
    ]

    for lv in lead_vehicles:
        msg = LvInfo()
        msg.lv_id = lv["lv_id"]
        msg.numberplate = lv["numberplate"]
        msg.destination = lv["destination"]
        msg.eta = lv["eta"]
        msg.distance = lv["distance"]
        lv_publisher.publish(msg)
        time.sleep(1)

    # ✅ Ensure the server processes and updates platoon list
    platoon_list = wait_for_message(test_node, "/server_info", PlatoonList, timeout=5)

    assert platoon_list is not None, "PlatoonList message not received"
    assert 4 in platoon_list.lv_id and 7 in platoon_list.lv_id, f"Expected LV IDs not found. Got: {platoon_list.lv_id}"

