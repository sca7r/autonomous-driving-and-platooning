#!/usr/bin/env python3
import time
import rclpy
import pytest
from rclpy.node import Node
from yasmin_msgs.msg import State as StateMsg

class StateMonitor(Node):
    def __init__(self):
        super().__init__('test_manual_decision_component')
        self.current_state = None
        self.subscription = self.create_subscription(
            StateMsg,
            '/vehicle_state',
            self.state_callback,
            10
        )

    def state_callback(self, msg):
        self.current_state = msg
        self.get_logger().info(f"Vehicle State Updated: {msg.name} (id: {msg.id})")

    def wait_for_state(self, expected_id, timeout=15.0):
        """Wait for up to timeout seconds for the state to become the expected id."""
        start = time.time()
        while time.time() - start < timeout:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.current_state and self.current_state.id == expected_id:
                return True
        return False

@pytest.fixture(scope="module")
def state_monitor():
    rclpy.init()
    node = StateMonitor()
    yield node
    node.destroy_node()
    rclpy.shutdown()

def test_manual_decision_component(state_monitor):
    """
    Manual Integration Test for the Decision Component

    Precondition:
      - The decision component, server, lead vehicle, and RViz panels (hv_panel and lv_panel)
        are running.
      - Both panels are visible in RViz2.

    Test Steps:
      1. In hv_panel, click the YES button to initiate the platooning request.
      2. In hv_panel, select the desired platoon and click the SELECT button.
      3. In lv_panel, click the ACCEPT button to accept the HV request.
      4. In hv_panel, click the YES button to confirm the handover.

    Expected Results:
      - After Step 1, the state should update from manual control (id=0) to request_initiated (id=1).
      - After Step 4 (and the LV acceptance), the state should change to joining (id=2).
    """
    print("\n--------------------------------------------------")
    print("Manual Integration Test for Decision Component")
    print("--------------------------------------------------")
    print("Ensure that the decision component, server, lead vehicle, and RViz panels are running.")
    print("Please follow the instructions below and press Enter when you have completed each step.\n")

    # Step 1: Initiate platooning request via hv_panel.
    print("Step 1: In hv_panel, click the YES button to initiate the platooning request.")
    input("Press Enter when done...")
    time.sleep(10)  # Allow time for the system to update.
    assert state_monitor.wait_for_state(expected_id=1, timeout=5.0), \
        "State did not change to 'request_initiated' (id=1) after initiating request."
    print("✔ State is now 'request_initiated' (id=1).")
    
    # Step 2: Select platoon in hv_panel.
    print("\nStep 2: In hv_panel, select the desired platoon and click the SELECT button.")
    input("Press Enter when done...")
    time.sleep(5)
    
    # Step 3: Accept the HV request in lv_panel.
    print("\nStep 3: In lv_panel, click the ACCEPT button for the HV request.")
    input("Press Enter when done...")
    time.sleep(5)
    
    # Step 4: Confirm the handover in hv_panel.
    print("\nStep 4: In hv_panel, click the YES button to confirm the handover.")
    input("Press Enter when done...")
    time.sleep(10)
    
    assert state_monitor.wait_for_state(expected_id=2, timeout=5.0), \
        "State did not change to 'joining' (id=2) after handover confirmation."
    print("✔ State is now 'joining' (id=2).")
    print("\nManual integration test finished. Verify that the state transitions occurred as expected.")
