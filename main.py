## ********************************** ##
## ******  FILABOT AUTOMATION  ****** ##
## ********************************** ##
##                     waverider 2026 ##
## - rpi side -                       ##

# This system is designed to automate a Filabot full recycling setup
## to run semi-automously; providing a more efficient and accurate process.  

## this part of the code is set of scripts running on a raspberry pi that
## * use opencv to read voltage from the EX6's analog voltmeter
## * read data from the Filameasure diameter sensor over USB
## * and relay all of this data to the Arduino over a serial port

import sys
import serial
import time
import cv2
from digimatic_decode import decode_frame
from process_image import process

s = serial.Serial('/dev/serial0', 115200)
sd = None

#print("wating for data...\n")

voltage = 0.0
diameter = 0.0

# test mode
# disables reading from real sensors for testing
# away from the actual filabot machine
test = False

# image mode
# enables processing on just one still image,
# from a path below.
# when off, it will just send dummy data if in test mode
# otherwise, it will use the full camera stream and send in the stream payload
image = False

IMAGE_PATH = None
CAMERA = None

if(image):
    IMAGE_PATH = sys.argv[1]  
if(test):
    diameter = 100.0
else:
    # if not, add sensor port / camera
    sd = serial.Serial('/dev/ttyACM0', 115200, timeout=1)
    if not image:
        CAMERA = 0
        CAP_BACKEND = cv2.CAP_V4L2

cap = None
if not test and not image:
    cap = cv2.VideoCapture(CAMERA, CAP_BACKEND)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 800)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 600)
    # Keep the driver's internal buffer small so we read fresh frames,
    # not a backlog -- matters on a Pi where processing < capture rate.
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

    if not cap.isOpened():
        print("could not open camera")
        sys.exit(1)
try:
    while True:
        # echo data *from* arduino
        #if s.in_waiting > 0:  # Check if there are bytes waiting to be read        
        #    msg = s.read(s.in_waiting).decode('ascii')  # Read all available bytes        
        #    print(msg)
    
        ## ---------- VOLTAGE ----------
        if not test: 
            # use the camera stream in headless mode
            ok, frame = cap.read()
            if not ok:
                print("frame grab failed")
                continue
    
            value = process(frame)
    
            if value is not None:
                voltage = value
            else:
                print("no reading")
        else: 
            if(image):
                # process just one still
                img = cv2.imread(IMAGE_PATH)
                voltage = process(img)
            else:
                # example voltage data
                if(voltage<100.0):
                    voltage+=1.0
                else:
                    voltage = 0.0
    
    
        # send voltage alone (off)
    
        #print(voltage)
        #s.write(f"{voltage}\n".encode("ascii"))
    
        ## ---------- DIAMETER ----------
        # only read the sensor if not in test mode
        if not test:
            if sd.in_waiting > 0:
                # Drain the buffer to get the most recent frame
                while sd.in_waiting > 0:
                    line = sd.readline().decode('ascii', errors='ignore').strip()
                if line:
                    try:
                        result = decode_frame(line)
                        diameter = result["value"]
                    except ValueError as e:
                        print("decode skip:", e)
        else:
            if(diameter>0.0):
                diameter -= 1.0
            else:
                diameter = 100.0
    
        # full voltage + diameter csv payload
        payload = f"{voltage:.2f},{diameter:.3f}\n"
        # echo
        print(payload, end="")
        # send to arduino
        s.write(payload.encode("ascii"))
    
        time.sleep(0.1)

except KeyboardInterrupt:
    pass
finally:
    if cap is not None:
        cap.release()
