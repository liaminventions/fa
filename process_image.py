## FILABOT AUTOMATION
## > VOLT METER PROCESSOR
##
## <PARTIALLY GENERATED>

import sys
import cv2
import numpy as np
import math  

# =====================================================================
#              configuration
# =====================================================================

# debug mode
DEBUG = False
# camera mode
CAM = False

IMAGE_PATH = None
CAMERA = None
if(DEBUG): 
    # image file (for testing with a still)
    #IMAGE_PATH = sys.argv[1]  
    if(CAM):
        CAMERA = 0
        CAP_BACKEND = cv2.CAP_V4L2

# top left meter pixel position
#DIAL_TOP_LEFT = (290, 178)       
DIAL_TOP_LEFT = (280, 178)       
# bottom right meter pixel position
DIAL_BOTTOM_RIGHT = (480, 373) 
# meter pivot pixel position (does not have to be in frame)
PIVOT_CENTER = (392, 416)      

# 0 volts angle
#ANGLE_AT_0_VOLTS = 123.35       
ANGLE_AT_0_VOLTS = 124

# how many degrees per each volt
DEGREES_PER_VOLT = 0.68257

MAX_SAFE_VOLTAGE = 80.0

# image threshold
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
    voltage = None

    if img is None: 
        print("Error: Could not open frame")
        return

    # 2. convert to gray
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)

    # 3. mask image
    mask = np.zeros_like(gray)
    cv2.rectangle(mask, DIAL_TOP_LEFT, DIAL_BOTTOM_RIGHT, 255, -1)

    masked_gray = cv2.bitwise_and(gray, gray, mask=mask)

    # 4. clean up and threshold *only* the masked region
    blurred = cv2.GaussianBlur(masked_gray, (5, 5), 0)

    # this is the threshold command
    _, thresh = cv2.threshold(blurred, THRESHOLD, 255, cv2.THRESH_BINARY)

    # invert result (white needle + black bg)
    thresh = cv2.bitwise_not(thresh)
    
    # diable all outer data
    thresh = cv2.bitwise_and(thresh, thresh, mask=mask) # Ensures areas outside the original mask are black.

    # Create a vertical structural element (1 pixel wide, 5 pixels tall)
    # this blocks out the small tick marks from being read as the needle
    vertical_kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (1, 5))
    
    # Apply an opening operation (erodes horizontal lines, keeps vertical lines)
    thresh = cv2.morphologyEx(thresh, cv2.MORPH_OPEN, vertical_kernel)
    
    # 4. Find White Shapes (Contours) inside our safely isolated black box
    contours, _ = cv2.findContours(thresh, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    
    needle_tip = None
    max_dist = 0
    cx, cy = PIVOT_CENTER
    
    if contours:
        # Sort contours to find the needle shape
        # The needle is long and thin, so it usually has a large contour perimeter/area
        largest_contour = max(contours, key=cv2.contourArea)
        
        if cv2.contourArea(largest_contour) > 30:
            for point in largest_contour:
                px, py = point[0][0], point[0][1]
                
                # Calculate distance from pivot
                dist = math.hypot(px - cx, py - cy)
                
                # --- NEW GEOMETRIC FILTER ---
                # Drop the max distance limit slightly so it never looks at the tick arc marks!
                # If your current maximum distance to the top edge is roughly 300 pixels,
                # capping it at 260 will perfectly slice off the ticks from the math.
                if dist > 260: 
                    continue
                
                # The point on the needle furthest from the pivot (but under the tick ceiling!)
                if dist > max_dist:
                    max_dist = dist
                    needle_tip = (px, py)
                    
    # 5. Output and Math Mapping
    output_canvas = img.copy()
    
    # Draw your calibrated pivot center point (Green Circle)
    cv2.circle(output_canvas, PIVOT_CENTER, 8, (0, 255, 0), -1)
    
    if needle_tip is not None:
        tx, ty = needle_tip
        
        # Draw a line from pivot center to detected needle tip (Red Line)
        cv2.line(output_canvas, PIVOT_CENTER, needle_tip, (0, 0, 255), 3)
        cv2.circle(output_canvas, needle_tip, 5, (255, 0, 0), -1)
        
        # Calculate current needle angle
        current_angle = calculate_angle(cx, cy, tx, ty)
        
        # Calculate Voltage directly based on how far it moved from 0V
        # Angle goes DOWN as voltage goes UP on this dial layout
        angle_moved = ANGLE_AT_0_VOLTS - current_angle
        voltage = angle_moved / DEGREES_PER_VOLT
        
        # Clamp bounds to handle tiny noise fluctuations at absolute zero
        voltage = max(0.0, voltage)

        if(DEBUG):
            print(f"Detected Needle Angle: {current_angle:.2f} degrees")
            print(f"Calculated Reading: {voltage:.1f} D.C. VOLTS")
            
            # Determine Display Color (Green for Safe, Amber for Warning, Red for Danger)
            if voltage >= MAX_SAFE_VOLTAGE:
                text_color = (0, 0, 255)      # Red overlay
                warning_text = "DANGER: OVER 80V!"
                cv2.putText(output_canvas, warning_text, (cx - 100, cy - 190), 
                            cv2.FONT_HERSHEY_SIMPLEX, 0.8, text_color, 2)
            elif voltage >= 70.0:
                text_color = (0, 165, 255)    # Orange/Amber overlay
            else:
                text_color = (0, 255, 0)      # Green overlay
                
            # Print reading onto the screen canvas matrix
            text = f"{voltage:.1f} V"
            cv2.putText(output_canvas, text, (cx - 40, cy - 150), 
                        cv2.FONT_HERSHEY_SIMPLEX, 1.0, text_color, 3)

            # 6. Build the Visual Debugger Stack
            # Convert grayscale debug channels to 3-channel BGR so we can glue them side-by-side
            debug_mask_bgr = cv2.cvtColor(thresh, cv2.COLOR_GRAY2BGR)
            
            #cv2.putText(debug_mask_bgr, "1. Clean Mask (No Texture)", (20, 40), 
            #            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
            #cv2.putText(output_canvas, "2. Vector Tracking", (20, 40), 
            #            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
            
            # Combined side-by-side view
            #dashboard = np.hstack((debug_mask_bgr, output_canvas))
            
            # Scale down for viewing comfort if the image is massive
            #h, w = dashboard.shape[:2]
            #resized_dashboard = cv2.resize(dashboard, (int(w * 0.7), int(h * 0.7)))
            
            #cv2.imshow("Gauge Debug Pipeline", resized_dashboard)
            cv2.imshow("Data", output_canvas)
            #cv2.waitKey(0)
            #cv2.destroyAllWindows()
    else:
        print("Error: Could not isolate the needle line. Adjust threshold or mask boundaries.")
    
    return voltage

def main():
    if CAM:
        cap = cv2.VideoCapture(CAMERA, CAP_BACKEND)
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 800)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 600)
        # Keep the driver's internal buffer small so we read fresh frames,
        # not a backlog -- matters on a Pi where processing < capture rate.
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

        if not cap.isOpened():
            print("could not open camera", args.cam)
            sys.exit(1)

        #history = deque(maxlen=7)  # rolling median smoothing

        try:
            while True:
                ok, frame = cap.read()
                if not ok:
                    print("frame grab failed")
                    continue

                value = process(frame)

                if value is not None:
                #    history.append(value)

                #smoothed = float(np.median(history)) if history else None


                #if smoothed is not None:
                #    print(f"{smoothed:3.2f} V")
                    print(f"{value:3.2f} V")
                    #if link is not None:
                    #    link.send_value(smoothed)
                else:
                    print("no reading")

                #if show:
                #    #disp = draw_debug(frame, pivot, rmax, angle, smoothed, face_rect)
                #    disp = draw_debug(frame, pivot, rmax, angle, value, face_rect)
                #    cv2.imshow("gauge_reader", disp)
                #    if cv2.waitKey(1) & 0xFF == ord('q'):
                #        break
                if cv2.waitKey(1) & 0xFF == ord('q'):
                    break

        except KeyboardInterrupt:
            pass
        finally:
            cap.release()
            cv2.destroyAllWindows()
            #if link is not None:
            #    link.close()
    else:
        img = cv2.imread(IMAGE_PATH)
        if img is None: 
            print(f"Error: Could not open image file '{IMAGE_PATH}'")
            return
        process(img)
        return

if __name__ == "__main__":
    # always debug if running standalone
    DEBUG = True
    main()

