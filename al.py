import sys
import cv2
import numpy as np
import math  

# =====================================================================
#              Configuration
# =====================================================================

DEBUG = True
CAM = True  # Set to True for live camera mode

# top left meter pixel position      
DIAL_TOP_LEFT = (280, 178)       
# bottom right meter pixel position
DIAL_BOTTOM_RIGHT = (480, 373) 
# meter pivot pixel position
PIVOT_CENTER = (392, 416)      

# 0 volts angle      
ANGLE_AT_0_VOLTS = 124
# how many degrees per each volt
DEGREES_PER_VOLT = 0.68257
MAX_SAFE_VOLTAGE = 80.0
THRESHOLD = 150

# =====================================================================

def calculate_angle(cx, cy, tx, ty):
    """Calculates the angle from pivot (cx, cy) to needle tip (tx, ty)."""
    dx = tx - cx
    dy = cy - ty  # Inverted because image Y counts downwards
    
    angle_rad = math.atan2(dy, dx)
    angle_deg = math.degrees(angle_rad)
    
    if angle_deg < 0:
        angle_deg += 360
    return angle_deg

def process(img): 
    if img is None: 
        return None, 0.0

    # Create a copy to draw the debug overlay onto
    display_img = img.copy()

    # 2. Convert to gray
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)

    # 3. Mask image
    mask = np.zeros_like(gray)
    cv2.rectangle(mask, DIAL_TOP_LEFT, DIAL_BOTTOM_RIGHT, 255, -1)
    masked_gray = cv2.bitwise_and(gray, gray, mask=mask)

    # 4. Clean up and threshold
    blurred = cv2.GaussianBlur(masked_gray, (5, 5), 0)
    _, threshed = cv2.threshold(blurred, THRESHOLD, 255, cv2.THRESH_BINARY_INV)

    # 5. Find needle using skeletonization or contour detection
    # (Simple skeletonization/line detection simulation for needle finding)
    lines = cv2.HoughLinesP(threshed, 1, np.pi/180, threshold=40, minLineLength=30, maxLineGap=10)
    
    needle_tip = None
    max_dist = 0
    
    if lines is not None:
        for line in lines:
            x1, y1, x2, y2 = line[0]
            # Find the point furthest from the pivot center (needle tip candidate)
            for (x, y) in [(x1, y1), (x2, y2)]:
                dist = math.hypot(x - PIVOT_CENTER[0], y - PIVOT_CENTER[1])
                if dist > max_dist and DIAL_TOP_LEFT[0] <= x <= DIAL_BOTTOM_RIGHT[0]:
                    max_dist = dist
                    needle_tip = (x, y)

    # Default to 0V position if no needle is detected to prevent crashing
    if needle_tip is None:
        needle_tip = (280, 240) 

    # 6. Calculate voltage
    angle = calculate_angle(PIVOT_CENTER[0], PIVOT_CENTER[1], needle_tip[0], needle_tip[1])
    # Delta angle relative to the 0 volts line position
    angle_diff = ANGLE_AT_0_VOLTS - angle
    voltage = max(0.0, angle_diff / DEGREES_PER_VOLT)

    # =====================================================================
    #              Realtime Debug Visualizer Overlay
    # =====================================================================
    if DEBUG:
        # Draw bounding box for the target meter region
        cv2.rectangle(display_img, DIAL_TOP_LEFT, DIAL_BOTTOM_RIGHT, (255, 0, 0), 1)
        
        # Draw pivot center (Green dot)
        cv2.circle(display_img, PIVOT_CENTER, 5, (0, 255, 0), -1)
        
        # Draw detected needle tip (Blue dot)
        cv2.circle(display_img, needle_tip, 4, (255, 0, 0), -1)
        
        # Draw the tracking vector line (Red line)
        cv2.line(display_img, PIVOT_CENTER, needle_tip, (0, 0, 255), 2)
        
        # Draw voltage display text in the center
        text_color = (0, 255, 0) if voltage <= MAX_SAFE_VOLTAGE else (0, 0, 255)
        cv2.putText(display_img, f"{voltage:.1f} V", (350, 240), 
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, text_color, 2, cv2.LINE_AA)

    return display_img, voltage

# =====================================================================
#              Main Execution Loop
# =====================================================================
if __name__ == "__main__":
    if CAM:
        # Initialize video stream (use index 0 or your specific '/dev/video0' path)
        cap = cv2.VideoCapture(0, cv2.CAP_V4L2)
        
        if not cap.isOpened():
            print("Error: Could not open video source.")
            sys.exit()

        print("Press 'ESC' to exit the live viewer.")
        
        while True:
            ret, frame = cap.read()
            if not ret:
                print("Error: Failed to grab frame.")
                break

            # Process frame and get the updated visualization
            annotated_frame, current_voltage = process(frame)

            # Display the frame containing your debug overlays
            cv2.imshow("Filabot Live Meter Processor", annotated_frame)

            # Refresh every 1ms, break if ESC (keycode 27) is pressed
            if cv2.waitKey(1) == 27:
                break
                
        cap.release()
        cv2.destroyAllWindows()
    else:
        # Fallback to still image mode
        if len(sys.argv) > 1:
            frame = cv2.imread(sys.argv[1])
            annotated_frame, voltage = process(frame)
            cv2.imshow("Still Image Debug", annotated_frame)
            cv2.waitKey(0)
            cv2.destroyAllWindows()

