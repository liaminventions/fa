## ********************************** ##
## ******  FILABOT AUTOMATION  ****** ##
## ********************************** ##
##                     waverider 2026 ##
## - rpi side -                       ##

# This system is designed to automate a Filabot full recycling setup
## to run semi-automously; providing a more efficient and accurate process.  

## this part of the code is a script running on a raspberry pi that
## * uses opencv (upcoming) to read voltage from the EX6's analog voltmeter
## * reads data from the Filameasure diameter sensor over USB
## * relays all of this data to the Arduino over a serial port

import sys
import serial
import time
from digimatic_decode import decode_frame

s = serial.Serial('/dev/serial0', 115200)
sd = None

#print("wating for data...\n")

voltage = 0.0
diameter = 0.0

# test mode
# disables reading from real sensors for testing
# away from the actual machine
test = False

# if arg, enable test mode
if(len(sys.argv) > 1):
    test = True
    diameter = 100.0
else:
    # if not, add sensor ports
    sd = serial.Serial('/dev/ttyACM0', 115200, timeout=1)

while True:
    # echo data *from* arduino
    #if s.in_waiting > 0:  # Check if there are bytes waiting to be read        
    #    msg = s.read(s.in_waiting).decode('ascii')  # Read all available bytes        
    #    print(msg)

    # example voltage data
    if(voltage<100.0):
        voltage+=1.0
    else:
        voltage = 0.0

    # send voltage alone (off)

    #print(voltage)
    #s.write(f"{voltage}\n".encode("ascii"))

    # diameter sensor
    # only if not test mode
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
