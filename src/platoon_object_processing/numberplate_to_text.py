import cv2
import imutils
import pytesseract
import numpy as np

# Tesseract path in Linux
pytesseract.pytesseract.tesseract_cmd = r"/usr/bin/tesseract"  # Path to Tesseract executable

# Function to detect number plate and extract text
def detect_number_plate(image_path):
    # Load the image from the specified file path
    image = cv2.imread(image_path)
    
    # Check for image is loaded correctly or not
    if image is None:
        print(f"Error: Could not load image from {image_path}")
        return None
    
    # Resize the image to a fixed width for easier processing
    image = imutils.resize(image, width=600)

    # Convert the image to grayscale 
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    
    # Apply a bilateral filter to reduce noise while keeping te edges of image
    gray_filtered = cv2.bilateralFilter(gray, 11, 17, 17)
    
    # Perform edge detection to highlight the contours in the image
    edged = cv2.Canny(gray_filtered, 170, 200)
    
    # Find contours in the edged image
    contours, _ = cv2.findContours(edged.copy(), cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE)
    # Sort contours by area, keeping only the 10 largest ones
    contours = sorted(contours, key=cv2.contourArea, reverse=True)[:10]

    # Initialize variable to store the contour of the number plate
    number_plate_contour = None
    for contour in contours:
        # Approximate the contour to a polygon
        perimeter = cv2.arcLength(contour, True)
        approx = cv2.approxPolyDP(contour, 0.02 * perimeter, True)

        # Check for approximated contour has 4 sides of a license plate
        if len(approx) == 4:
            number_plate_contour = approx
            break

    
    if number_plate_contour is None:
        print("No number plate detected")
        return None

    # Create a mask to isolate the number plate region
    mask = np.zeros(gray.shape, dtype=np.uint8)
    cv2.drawContours(mask, [number_plate_contour], -1, 255, -1)

    # Extract the number plate region from the original image using the mask
    number_plate_region = cv2.bitwise_and(image, image, mask=mask)

    # Get bounding box coordinates for the number plate region
    (x, y, w, h) = cv2.boundingRect(number_plate_contour)
    # Crop the grayscale number plate area for OCR
    cropped_number_plate = gray[y:y + h, x:x + w]

    # Use Tesseract OCR to extract text from the cropped number plate
    plate_text = pytesseract.image_to_string(cropped_number_plate, config='--psm 8')
    print("Detected Number Plate Text:", plate_text.strip())

    # Show intermediate results for debugging purposes
    cv2.imshow("Detected Number Plate", number_plate_region)
    cv2.imshow("Cropped Number Plate", cropped_number_plate)
    cv2.waitKey(0)  # Wait for a key press to close the images
    cv2.destroyAllWindows()  # Close all displayed windows

    # Return the detected text, with any leading/trailing whitespace removed
    return plate_text.strip()

# Example usage
image_path = '/home/user/sample_plate.jpeg'  
detected_text = detect_number_plate(image_path)
if detected_text:
    print(f"Detected number plate text: {detected_text}")