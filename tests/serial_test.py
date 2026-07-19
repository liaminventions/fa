import serial
import time

s = serial.Serial('/dev/ttyACM0', 115200)

print("wating for data...\n")

x = 0.0

while True:
    if s.in_waiting > 0:  # Check if there are bytes waiting to be read        
        msg = s.read(s.in_waiting).decode('ascii')  # Read all available bytes        
        print(msg)

    if(x<100.0):
        x+=1.0
    else:
        x = 0.0

    #print(x)

    #s.write(f"{x}\n".encode("ascii"))

    time.sleep(0.1)
