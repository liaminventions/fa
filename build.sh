#!/bin/sh
./verify.sh
arduino-cli upload -p /dev/ttyACM0 --fqbn arduino:avr:mega fa.ino 

