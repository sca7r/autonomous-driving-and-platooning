import pytest
import rclpy
from platoon_msgs.msg import LvInfo, PlatoonList, HvInfo
from platoon_server.server_node import PlatoonServer
from geometry_msgs.msg import Pose

@pytest.fixture
def rclpy_init():
    """Initialize and shutdown rclpy for testing."""
    rclpy.init()
    yield
    rclpy.shutdown()

@pytest.fixture
def server_node(rclpy_init):
    """Create the PlatoonServer node."""
    node = PlatoonServer()
    yield node  # Keep the node active for testing
    node.destroy_node()  # Ensure cleanup after test execution

# Test 1: Response LV Callback with Active Platoons
def test_response_lv_callback_with_active_platoons(server_node):
    """Test response_lv_callback when active platoons exist."""
    server_node.active_platoons[2] = {
        "numberplate": "XYZ123",
        "destination": "Pune",
        "eta": "20min",
        "distance": "10km",
    }

    msg = LvInfo()
    msg.lv_id = 2
    msg.numberplate = "XYZ123"
    msg.destination = "Pune"
    msg.eta = "20min"
    msg.distance = "10km"

    server_node.response_lv_callback(msg)

    #Convert array('B', [2]) to a list before asserting
    assert list(server_node.platoon_list.lv_id) == [2]
    assert server_node.platoon_list.numberplate == ["XYZ123"]
    assert server_node.platoon_list.destination == ["Pune"]

# Test 2: Response LV Callback with Invalid ETA and Distance (Lines 44-46)
def test_response_lv_callback_invalid_eta_distance(server_node):
    """Test response_lv_callback handles invalid eta and distance values without crashing."""
    msg = LvInfo()
    msg.lv_id = 3
    msg.numberplate = "ABC123"
    msg.destination = "Goa"
    msg.eta = "invalid_eta"  # Should fail conversion
    msg.distance = "invalid_distance"  # Should fail conversion

    try:
        server_node.response_lv_callback(msg)
    except ValueError:
        pytest.fail("response_lv_callback crashed due to invalid eta/distance values")

# Test 3: Request to Server Callback with Invalid LV ID (Lines 93-94)
def test_request_to_server_callback_invalid_lv_id(server_node):
    """Test request_to_server_callback when an invalid lead vehicle ID is given."""
    msg = HvInfo()
    msg.lv_id = 250  # Invalid ID (not in active_platoons)

    server_node.request_to_server_callback(msg)

    # Ensure the request_hv_info did not change
    assert server_node.request_hv_info.lv_id != 250
    assert server_node.request_hv_info.lv_id == 0  # Default value

# Test 4: Request to Server Callback When No Active Platoons Exist
def test_request_to_server_callback_no_active_platoons(server_node):
    """Test request_to_server_callback when there are no active platoons."""
    msg = HvInfo()
    msg.lv_id = 20  # ID that does not exist

    server_node.request_to_server_callback(msg)

    assert server_node.request_hv_info.lv_id != 20  # Should remain unchanged

# Test 5: Request to Server Callback with a Valid ID
def test_request_to_server_callback_valid_id(server_node):
    """Test request_to_server_callback with a valid LV ID."""
    # Adding a valid LV ID to active_platoons
    server_node.active_platoons[10] = {
        "numberplate": "MH10XYZ",
        "destination": "Chennai",
        "eta": "35min",
        "distance": "50km",
    }

    msg = HvInfo()
    msg.lv_id = 10  # Valid ID

    server_node.request_to_server_callback(msg)

    assert server_node.request_hv_info.lv_id == 10  # Should be stored

# Test 6: Response LV Callback Ensuring HV ID and LV ID are Different
def test_response_lv_callback_different_hv_lv_id(server_node):
    """Test response_lv_callback ensuring HV ID and LV ID are different."""
    server_node.request_hv_info.lv_id = 200  # Matching LV ID in response

    msg = LvInfo()
    msg.lv_id = 200  # LV ID (Same as `request_hv_info.lv_id`)
    msg.numberplate = "MH12AB1234"
    msg.destination = "Mumbai"
    msg.eta = "30min"
    msg.distance = "15km"
    msg.answer.accept = True
    msg.answer.deny = False
    msg.vacant_spot = Pose()  # Fix: Use an empty Pose message

    server_node.response_lv_callback(msg)

    assert server_node.response_lv.lv_id == 200  
    assert server_node.request_hv_info.lv_id == 200  
    assert server_node.response_lv.answer.accept is True
    assert server_node.response_lv.answer.deny is False

# Test 7: Timer Callback Handling (Lines 101-105)
def test_timer_callback_with_no_data(server_node):
    """Test timer_callback when there is no platoon or LV info data available."""
    try:
        server_node.timer_callback()
    except Exception as e:
        pytest.fail(f"timer_callback failed unexpectedly: {e}")

# Test 8: Server Node Shutdown (Line 109)
def test_server_node_shutdown(server_node):
    """Test that the server node shuts down without errors."""
    try:
        server_node.destroy_node()
    except Exception as e:
        pytest.fail(f"Server node shutdown failed: {e}")  #

