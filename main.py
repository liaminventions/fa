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
#import fcntl
#import os
#import termios
#import tty
from digimatic_decode import decode_frame
from process_image import process
#import readkey as rk

s = serial.Serial('/dev/serial0', 115200)
sd = None

#print("wating for data...\n")

voltage = 0.0
diameter = 0.0

# test mode
# disables reading from real sensors for testing
# away from the actual filabot machine
test = True

# image mode
# enables processing on just one still image,
# from a path below.
# when off, it will just send dummy data if in test mode
# otherwise, it will use the full camera stream and send in the stream payload
image = False

# adjust mode
# when on (and in test mode), vars will be adjusted manually in the tty 
# instead of any other method (besides if image is on)
adjust = False

step = 0.05

IMAGE_PATH = None
CAMERA = None

if(image):
    IMAGE_PATH = sys.argv[1]  
if test == True and adjust == False:
    diameter = 100.0
elif not adjust:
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
    
#fd, old_settings, old_flags = rk.setup_nonblocking()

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
            elif not adjust: 
                # example voltage data
                if(voltage<75.0):
                    voltage += 1.0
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
            elif not adjust:
                if(diameter>0.0):
                    diameter -= 1.0
            else:
                diameter = 100.0

        #if(adjust):
        #    key = rk.get_key_nonblocking(fd)
        #    if key == "UP" and diameter < 4.0:
        #        diameter += step
        #    elif key == "DOWN" and diameter > 0.1:
        #        diameter -= step
        #    elif key == "RIGHT" and voltage <= 100.0 and not image:
        #        voltage += 1.0
        #    elif key == "LEFT" and voltage >= 0.0 and not image:
        #        voltage -= 1.0
        #    elif key == "ESC" or key == "QUIT":
        #        break
    
        # full voltage + diameter csv payload
        payload = f"{voltage:.2f},{diameter:.3f}\n"
        # echo
        sys.stdout.write(payload + "\r")
        sys.stdout.flush()
        # send to arduino
        s.write(payload.encode("ascii"))
    
        time.sleep(0.1)

except KeyboardInterrupt:
    pass
finally:
    #rk.restore_terminal(fd, old_settings, old_flags)
    if cap is not None:
        cap.release()
