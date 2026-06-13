import cv2
import imutils
import pytesseract
import numpy as np
import os

# Set up the path to Tesseract executable if needed
pytesseract.pytesseract.tesseract_cmd = r"/usr/bin/tesseract"

# Function to detect number plate and extract text
def detect_number_plate(image_path):
    # Load the image from the specified file path
    image = cv2.imread(image_path)
    
    # Check if the image loaded correctly
    if image is None:
        print(f"Error: Could not load image from {image_path}")
        return None
    
    # Resize the image to a fixed width for easier processing
    image = imutils.resize(image, width=600)

    # Convert the image to grayscale
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    
    # Apply a bilateral filter to reduce noise while preserving edges
    gray_filtered = cv2.bilateralFilter(gray, 11, 17, 17)
    
    # Perform edge detection
    edged = cv2.Canny(gray_filtered, 170, 200)
    
    # Find contours in the edged image
    contours, _ = cv2.findContours(edged.copy(), cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE)
    contours = sorted(contours, key=cv2.contourArea, reverse=True)[:10]

    # Look for a 4-sided contour, assuming it could be the number plate
    number_plate_contour = None
    for contour in contours:
        perimeter = cv2.arcLength(contour, True)
        approx = cv2.approxPolyDP(contour, 0.02 * perimeter, True)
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
    x, y, w, h = cv2.boundingRect(number_plate_contour)
    cropped_number_plate = gray[y:y + h, x:x + w]

    # Use Tesseract OCR to extract text from the cropped number plate
    plate_text = pytesseract.image_to_string(cropped_number_plate, config='--psm 8')
    return plate_text.strip()

# Define the testing function for black-box testing
def test_detect_number_plate():
    # Define test cases
    test_cases = [
        {
            "image_path": "/home/user/sample_plate.jpeg",
            "expected_text": "MC-AX 06",
            "description": "Clear number plate while joining to lead vehicle from behind."
        },
        {
            "image_path": "/home/user/sample_plate.jpeg",
            "expected_text": "~KCeEES_",
            "description": "Number plate with slight angle and glare."
        },
        
    ]
    
    # Initialize test counters
    passed_tests = 0
    failed_tests = 0

    # Run each test case
    for case in test_cases:
        print(f"Running Test: {case['description']}")
        # Check if image file exists
        if not os.path.isfile(case["image_path"]):
            print(f"Error: Image file {case['image_path']} not found.")
            failed_tests += 1
            continue
        
        # Call the function with the test image path
        detected_text = detect_number_plate(case["image_path"])
        
        # Treat None as an empty string for comparison
        if detected_text is None:
            detected_text = ""
        
        # Check if detected text matches expected text
        if detected_text == case["expected_text"]:
            print("Test Passed")
            passed_tests += 1
        else:
            print(f"Test Failed - Expected: '{case['expected_text']}', Got: '{detected_text}'")
            failed_tests += 1

    # Print summary of test results
    print("\nTesting Summary")
    print(f"Total Tests: {len(test_cases)}")
    print(f"Passed Tests: {passed_tests}")
    print(f"Failed Tests: {failed_tests}")

# Run the black-box tests
test_detect_number_plate()
