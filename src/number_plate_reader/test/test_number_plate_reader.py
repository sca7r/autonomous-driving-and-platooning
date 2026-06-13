import pytest
from rclpy .node import Node
from rclpy.qos import QoSProfile
from unittest.mock import MagicMock, patch
from sensor_msgs.msg import Image
from std_msgs.msg import String
import numpy as np
import cv2
import pytesseract
from number_plate_reader.number_plate_reader import NumberPlateReader

@pytest.fixture
def setup_ros_node():
    """Fixture to initialize and shutdown the ROS 2 node."""
    import rclpy
    rclpy.init()
    node = NumberPlateReader()
    yield node
    node.destroy_node()
    rclpy.shutdown()

@patch('number_plate_reader.NumberPlateReader.detect_number_plate', return_value='ABC123')
@patch.object(NumberPlateReader, 'bridge', new_callable=MagicMock)
def test_image_processing(mock_bridge, mock_detect_number_plate, setup_ros_node):
    """Test the image processing and number plate detection."""

    # Simulate an image message (mock the incoming ROS image message)
    mock_image = MagicMock(spec=Image)
    mock_image.data = b'\x00' * 100  # Empty mock image data for the test

    # Mock the imgmsg_to_cv2 conversion to return a black image (100x100)
    mock_bridge.imgmsg_to_cv2.return_value = np.zeros((100, 100, 3), dtype=np.uint8)

    # Create subscription for detected number plate messages
    mock_subscriber = MagicMock()
    setup_ros_node.create_subscription(String, '/detected_number_plate', mock_subscriber, 10)

    # Call the image callback to trigger processing
    setup_ros_node.image_callback(mock_image)

    # Verify that the subscriber was called once with the expected message
    mock_subscriber.assert_called_once_with(String(data="ABC123"))



def test_empty_image(setup_ros_node):  #PASSED
    """Test the case where an empty image is received (no number plate)."""

    # Create an empty image message
    mock_empty_image = MagicMock(spec=Image)
    mock_empty_image.data = b''  # Simulating empty image data

    # Mock the CvBridge image to OpenCV conversion
    with patch.object(setup_ros_node.bridge, 'imgmsg_to_cv2', return_value=None) as mock_img_to_cv2:
        # Call the callback to simulate the image handling
        setup_ros_node.image_callback(mock_empty_image)

        # Verify that the callback exits early due to the empty image
        mock_img_to_cv2.assert_called_once()

def test_error_handling(setup_ros_node):  #PASSED
    """Test error handling in case of detection failure."""
    # Simulate an image processing error (e.g., Tesseract OCR failure)
    with patch.object(NumberPlateReader, 'detect_number_plate', side_effect=Exception("OCR failure")):
        # Create a mock image message
        mock_image = MagicMock(spec=Image)
        mock_image.data = b'\x00' * 100  # Simulated image data
        mock_image.encoding = 'bgr8'

        # Capture the logs output during error handling
        with pytest.raises(Exception, match="OCR failure"):
            setup_ros_node.image_callback(mock_image)


@patch.object(NumberPlateReader, 'bridge')  # Mock the bridge directly on the class
@patch('number_plate_reader.NumberPlateReader.detect_number_plate', return_value='ABC123')
def test_output_published(mock_detect_number_plate, mock_bridge, setup_ros_node):
    """Test that the detected number plate text is correctly published."""

    # Mock the imgmsg_to_cv2 method to return a mock image (100x100 black image)
    mock_bridge.imgmsg_to_cv2.return_value = np.zeros((100, 100, 3), dtype=np.uint8)

    # Simulate an image message (mock the incoming ROS image message)
    mock_image = MagicMock(spec=Image)
    mock_image.data = b'\x00' * 100  # Empty mock image data for the test

    # Mock the subscriber that will receive the published number plate text
    mock_subscriber = MagicMock()
    setup_ros_node.create_subscription(String, '/detected_number_plate', mock_subscriber, 10)

    # Call the image callback to trigger processing
    setup_ros_node.image_callback(mock_image)

    # Verify that the subscriber was called once with the expected message
    mock_subscriber.assert_called_once_with(String(data="ABC123"))




