#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Created on Sun Nov 22 14:07:43 2026

@author: kanoa
"""

import serial
from datetime import datetime
import csv

#Open a csv file and set it up to receive comma delimited input
file_angles = open(f"EulerAngles_{datetime.now().strftime("%d-%m-%y_%H-%M")}.csv",mode="a")
writer = csv.writer(file_angles, delimiter=",", escapechar=" ", quoting=csv.QUOTE_NONE)

#Open a serial port that is connected to an Arduino (below is Linux, Windows and Mac would be "COM4" or similar)
#No timeout specified; program will wait until all serial data is received from Arduino
#Port description will vary according to operating system. Linux will be in the form /dev/ttyXXXX
#Windows and MAC will be COMX
ser = serial.Serial("/dev/ttyACM1")
ser.flushInput()

#Write out a single character encoded in utf-8; this is defalt encoding for Arduino serial comms
#This character tells the Arduino to start sending data
ser.write(bytes("x", "utf-8"))


try:
    start_time = datetime.now()
    writer.writerow(["time(s)", "pitch(deg)", "roll(deg)", "yaw(deg)"])
    while True:
        current_time = datetime.now()
        elapsed_time = datetime.now() - start_time   
        #print(elapsed_time.total_seconds())
        
        bytes_received = ser.readline()
        bytes_deconded = bytes_received[0:-1].decode("utf-8")
        #print(bytes_deconded)
        
        match bytes_deconded[0:2]:
            case "E:": #Leading E: means Euler angle
                print(bytes_deconded[2:])
                #writer.writerow([elapsed_time.total_seconds(), bytes_deconded[2:]])
                writer.writerow(bytes_deconded[2:])
            case _: # Default case
                print(f"Unsaved transmission: {bytes_deconded}") 

        

except KeyboardInterrupt: # Press ctrl+c in console to exit loop
    pass
# Close port and CSV file to exit 
ser.close()
file_angles.close()
print("logging finished")
