import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String  # Import String message type
from cv_bridge import CvBridge, CvBridgeError
import cv2
import imutils
import pytesseract
import numpy as np

class NumberPlateReader(Node):
    def __init__(self):
        super().__init__('number_plate_reader')

        # Initialize the CvBridge for image conversion
        self.bridge = CvBridge()


        # Subscriber to raw color image topic
        self.subscription = self.create_subscription(
            Image,
            '/color/image_raw',
            self.image_callback,
            10)

        # Publisher for detected number plate text
        self.detected_number_plate_publisher = self.create_publisher(
            String,
            'detected_number_plate',
            10)


        # Tesseract path configuration
        pytesseract.pytesseract.tesseract_cmd = r"/usr/bin/tesseract"  # Adjust if necessary

        self.get_logger().info("Number plate reader node has started, listening to /color/image_raw...")

    def image_callback(self, msg):
        """Callback to process the raw color image."""
        try:
            # Convert the incoming ROS Image message to an OpenCV image
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except CvBridgeError as e:
            self.get_logger().error(f"CV Bridge error: {e}")
            return

        # Call the number plate detection and text extraction logic
        detected_text = self.detect_number_plate(cv_image)

        if detected_text:
            self.get_logger().info(f"Detected Number Plate Text: {detected_text}")

            # Publish the detected text
            detected_text_msg = String()
            detected_text_msg.data = detected_text
            self.detected_number_plate_publisher.publish(detected_text_msg)

    def detect_number_plate(self, image):
        """Detect number plate and extract text from the image."""
        try:
            if image is None:
                self.get_logger().error("Received empty image!")
                return "No Plate Found"

            # Resize the image
            image = imutils.resize(image, width=600)

            # Convert to grayscale
            gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)

            # Apply bilateral filter
            gray_filtered = cv2.bilateralFilter(gray, 11, 17, 17)

            # Perform edge detection
            edged = cv2.Canny(gray_filtered, 170, 200)

            # Find contours
            contours, _ = cv2.findContours(edged.copy(), cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE)

            # Sort contours by area and keep the 10 largest
            contours = sorted(contours, key=cv2.contourArea, reverse=True)[:10]

            # Find the contour that looks like a number plate
            number_plate_contour = None
            for contour in contours:
                perimeter = cv2.arcLength(contour, True)
                approx = cv2.approxPolyDP(contour, 0.02 * perimeter, True)

                if len(approx) == 4:  # A number plate should have 4 sides
                    number_plate_contour = approx
                    break

            if number_plate_contour is None:
                self.get_logger().warn("No number plate detected.")
                return "No Plate Found"

            # Create a mask for the detected contour
            mask = np.zeros(gray.shape, dtype=np.uint8)
            cv2.drawContours(mask, [number_plate_contour], -1, 255, -1)

            # Extract the number plate region
            number_plate_region = cv2.bitwise_and(image, image, mask=mask)

            # Get bounding box and crop the number plate area
            x, y, w, h = cv2.boundingRect(number_plate_contour)
            cropped_number_plate = gray[y:y + h, x:x + w]

            # Use Tesseract OCR to extract text
            plate_text = pytesseract.image_to_string(cropped_number_plate, config='--psm 8')
            detected_text = pytesseract.image_to_string(cv_image)
            return detected_text.strip()  # Clean up text if needed
            # Display intermediate results for debugging (optional, for local testing)
            # cv2.imshow("Number Plate Region", number_plate_region)
            # cv2.imshow("Cropped Number Plate", cropped_number_plate)
            # cv2.waitKey(0)
            # cv2.destroyAllWindows()

            return plate_text.strip()  # Return the detected text, trimmed of whitespace
        except Exception as e:
            self.get_logger().error(f"Error in number plate detection: {e}")
            return "Error in detection"


def main(args=None):
    rclpy.init(args=args)
    node = NumberPlateReader()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
