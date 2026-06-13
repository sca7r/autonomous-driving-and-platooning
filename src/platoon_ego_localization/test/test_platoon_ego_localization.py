import rclpy
from mocap_msgs.msg import RigidBody
from unittest.mock import MagicMock
import pytest
from platoon_ego_localization import Platoon_Ego_Localization
import os
import csv


@pytest.fixture
def test_node():
    rclpy.init()
    node = Platoon_Ego_Localization()
    yield node
    node.destroy_node()
    rclpy.shutdown()

def test_initialization(test_node):
    # Test Case: TC_EL_001 - Verify node initialization
    assert test_node.publisher_ego_pose is not None
    assert test_node.publisher_twist is not None
    assert test_node.publisher_latlon is not None

def test_publish_ego_pose(test_node):
    # Test Case: TC_EL_002 - Verify ego_pose publishing functionality
    mock_publisher = MagicMock()
    test_node.publisher_ego_pose = mock_publisher

    rigid_body = RigidBody()
    rigid_body.pose.position.x = 1.0
    rigid_body.pose.position.y = 2.0
    rigid_body.pose.position.z = 3.0

    test_node.populate_and_publish_ego_pose(rigid_body)

    mock_publisher.publish.assert_called()
    published_pose = mock_publisher.publish.call_args[0][0]
    assert published_pose.pose.position.x == 1.0
    assert published_pose.pose.position.y == 2.0

def test_calc_and_publish_ego_latlon(test_node):
    # Test Case: TC_EL_003 - Verify calculation and publishing of latitude/longitude
    mock_publisher = MagicMock()
    test_node.publisher_latlon = mock_publisher

    rigid_body = RigidBody()
    rigid_body.pose.position.x = 1.0
    rigid_body.pose.position.y = 2.0

    test_node.calc_and_publish_ego_latlon(rigid_body)

    mock_publisher.publish.assert_called()
    published_latlon = mock_publisher.publish.call_args[0][0]
    assert published_latlon.latitude is not None
    assert published_latlon.longitude is not None

def test_kf_and_publish_ego_twist(test_node):
    # Test Case: TC_EL_004 - Verify Kalman filter update and publishing of twist data
    mock_publisher = MagicMock()
    test_node.publisher_twist = mock_publisher

    rigid_body = RigidBody()
    rigid_body.pose.position.x = 1.0
    rigid_body.pose.position.y = 2.0

    test_node.kf_and_publish_ego_twist(rigid_body)

    mock_publisher.publish.assert_called()
    published_twist = mock_publisher.publish.call_args[0][0]
    assert published_twist.twist.linear.x is not None
    assert published_twist.twist.linear.y is not None


def test_csv_logging(test_node, tmp_path):
    # Test Case: TC_EL_005 - Verify CSV logging functionality
    test_node.log_dir = tmp_path  # Redirect log directory to a temporary path
    test_node.filename = 'test_log.csv'

    rigid_body = RigidBody()
    rigid_body.pose.position.x = 1.0
    rigid_body.pose.position.y = 2.0

    # Simulate data publishing to trigger Kalman filter and CSV logging
    test_node.kf_and_publish_ego_twist(rigid_body)

    # Manually trigger CSV logging to ensure it writes to the file
    test_node.kf_to_file()

    # Verify the CSV file was created
    log_file = os.path.join(test_node.log_dir, test_node.filename)
    assert os.path.exists(log_file), "CSV file was not created."

    # Verify content of the CSV
    with open(log_file, 'r') as file:
        reader = csv.reader(file)
        rows = list(reader)

    # Debug output: Check rows for proper content
    print(f"Rows in CSV: {rows}")

    # Ensure there is at least one logged row (besides the header)
    assert len(rows) > 1, "CSV contains only the header row."
    assert len(rows[1]) == 7, "CSV row does not have expected number of columns."