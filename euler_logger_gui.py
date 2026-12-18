#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Created on Tues Dec 8 18:07:43 2026

@author: kanoa
"""

import serial
from datetime import datetime
import csv
import sys
from PyQt6.QtCore import QThread, pyqtSignal
from PyQt6.QtWidgets import (QApplication, QHBoxLayout, QLabel, QLineEdit,
                             QPlainTextEdit, QPushButton, QVBoxLayout, QWidget,
                             QMainWindow, QSpinBox)
import pyqtgraph as pg
import math



class SerialReader(QThread):
    '''
        Provide a QThread to handle Serial stuff and csv writing so they are handled in background and do not freeze/crash GUI.
        First open the serial line using the default port, or a different one if later provided.
        Then create a new csv file. Warning: creating two files in the same minute may have unintended consequences. Add seconds to file name?
        Until stop button or program closed, decode serial transmissions.
        If transmission starts "E:" then three Euler angles sepearted by commas will follow
        Write such transmissions into a csv file along with the seconds since runtime start.
        Additionally emit signals to textbox and graph widgets.
    
    '''
    message_data = pyqtSignal(str) # This signal goes to MainWindow text box for showing angles
    message_info = pyqtSignal(str) # This signal goes to MainWindow text box for showing everything else

    angles = pyqtSignal(float, float, float, float, float, float)   # time (s), pitch (deg), roll (deg), yaw (deg), distance(cm), elevation(cm)
    port = "/dev/ttyACM0"  # default comm port. Check port in arduino IDE

    def run(self):
        file_angles = None
        self.ser = None # Initialize to avoid warning message
        self.talk_to_me = False # Flag to control print statements into spyder terminal
        try:
            #Open a csv file and set it up to receive comma delimited input
            file_angles = open(f"EulerAngles_{datetime.now().strftime("%d-%m-%y_%H-%M")}.csv",mode="a")
            writer = csv.writer(file_angles, delimiter=",", escapechar=" ", quoting=csv.QUOTE_NONE)

            # Open a serial port that is connected to an Arduino
            self.ser = serial.Serial(self.port, 9600)
            #self.ser.flushInput()

            # Write out a single character encoded in utf-8; this is defalt encoding for Arduino serial comms
            self.msleep(2000)   # give the Arduino time to (re)start
            # This character tells the Arduino to start sending data

            start_time = datetime.now()
            prev_time = None
            distance = 0.0
            elevation = 0.0
            plot_time = 0.0 
            speed_cm_s = 150    # assumed constant speed of the drone. Should measure velocity with motor encoder
            writer.writerow(["time(s)", "pitch(deg)", "roll(deg)", "yaw(deg)", "distance(cm)", "elevation(cm)"]) # csv header
            
            # In the background, once the thread is started, continue running until stop button or exe closed.
            # Then close serial and csv file. 
            while not self.isInterruptionRequested(): 
                elapsed_time = datetime.now() - start_time   
                
                bytes_received = self.ser.readline()
                if self.isInterruptionRequested(): # End button was pressed
                    break
                bytes_deconded = bytes_received[0:-1].decode("utf-8", errors="replace") # do not include \n at the end
                
                match bytes_deconded[0:2]:
                    
                    case "E:": #Leading E: means Euler angle follow-- E:pitch,roll,yaw
                        print(bytes_deconded[2:])
                        self.message_data.emit(bytes_deconded[2:])
                        t = elapsed_time.total_seconds()
                        try:
                            pitch, roll, yaw = [float(v) for v in bytes_deconded[2:].split(",")]
                        except ValueError:  # not exactly three numbers
                            writer.writerow([t, bytes_deconded[2:], "", ""])    # keep the row, leave distance and elevation blank
                            print("Could not plot angles")
                        else:
                            if prev_time is not None and (pitch, roll, yaw) != (0, 0, 0):   # 0,0,0 means topobot_traveling==false
                                step = speed_cm_s * (t - prev_time)
                                distance += step * math.cos(math.radians(pitch))
                                elevation += step * math.sin(math.radians(pitch))
                                dt = t - prev_time
                                plot_time += dt 
                            prev_time = t
                            # write current row into csv file
                            writer.writerow([t, bytes_deconded[2:], distance, elevation])
                            # emit signal for MainWindow.update_plot()
                            self.angles.emit(plot_time, pitch, roll, yaw, distance, elevation)

                    case _: # Default case
                        '''
                            Some default messages are actually important 
                            for tracking if the arduino & IMU started correctly.
                            Should probably put them in their own textbox, but I'm lazy.
                            Do not save such transmissions into csv. 
                        '''
                        print(f"{bytes_deconded}") 
                        self.message_info.emit(f"{bytes_deconded}")

        except Exception as error: # An uncaught error here would crash the GUI
            self.message.emit(f"Error: {error}")
        finally:
            # Close port and CSV file to exit 
            self.ser.close()
            file_angles.close()
            print("logging finished")
            self.message_info.emit("logging finished")

    def stop(self):
        self.requestInterruption() # terminates the while loop
        self.ser.cancel_read() # If stop pressed while csv line being written, toss the incomplete line out. 


class MainWindow(QMainWindow):
    def __init__(self):
        super(MainWindow, self).__init__()
        self.setWindowTitle("Euler Angle Logger")
        self.resize(900, 600)

        self.ser_reader = SerialReader()
        self.times = []     # data shown on the pitch graph
        self.pitches = []

        layout_h = QHBoxLayout()    # Holds layout_inputs on left, and layout_outputs on right. Is horizontal 
        layout_inputs = QVBoxLayout()    # Holds port textbox above buttons.
        layout_outputs = QVBoxLayout()   # Holds pitch plot above the serial data textbox.
        layout_h.addLayout(layout_inputs)      # Put user input widgets on the left...
        layout_h.addLayout(layout_outputs)     # ... and user output widgets on the right.

        # User input widgets in left QVBox
        
        layout_inputs.addWidget(QLabel("Port:")) # Determines comm port used when SerialReader.run() is called
        self.txtbox_port = QLineEdit(self.ser_reader.port)
        self.txtbox_port.setFixedWidth(150)
        layout_inputs.addWidget(self.txtbox_port)

        self.btn_start = QPushButton("Start")   # when clicked, start logging
        self.btn_start.clicked.connect(self.start_logging) # stopping mus
        layout_inputs.addWidget(self.btn_start)

        self.btn_end = QPushButton("End")       # when clicked, stop logging
        self.btn_end.clicked.connect(self.ser_reader.stop)
        self.btn_end.setEnabled(False)
        layout_inputs.addWidget(self.btn_end)
        
        self.txtbox_info = QPlainTextEdit()     # shows bytes_decoded
        self.txtbox_info.setReadOnly(True)
        self.txtbox_info.setMaximumBlockCount(20) #
        layout_inputs.addWidget(self.txtbox_info, stretch=1)
        ### MAX_PTS is no longer used to control plot window width, and so this widget is now useless
        '''
        self.spinbox_time = QSpinBox()       # when changed, update time window of pitch plot
        self.spinbox_time.setPrefix("Timesteps: ") 
        self.spinbox_time.setSuffix("s")  # somewhat misleading: this is really # timesteps, but our data is 1s spaced.
        self.spinbox_time.setRange(10, 10000)
        self.spinbox_time.setValue(self.MAX_PTS)  
        self.spinbox_time.valueChanged.connect(self.time_window_changed)
        layout_inputs.addWidget(self.spinbox_time)
        '''
        

        layout_inputs.addStretch()   # push widgets above (left verticle) together neatly
        
        # User output widgets in right QVBox
        
        self.plt = pg.plot() # Create a plot widget for pitch over time
        self.plt.setTitle('Pitch and Roll Angles')
        self.plt.setLabel('left', 'angle (deg)')
        self.plt.setLabel('bottom', 'time (s)')
        self.plt.setBackground(background=pg.mkColor(250,250,150))
        self.plt.showGrid(x=True, y=True)
        self.plt.addLegend()
        self.line_pitch = self.plt.plot(pen=pg.mkPen('b', width=3), name='pitch')
        self.line_roll = self.plt.plot(pen=pg.mkPen('r', width=3), name='roll')
        self.pitchs = []
        self.rolls = []
        layout_outputs.addWidget(self.plt, stretch=2)
        
        self.txtbox_data = QPlainTextEdit()     # shows bytes_decoded
        self.txtbox_data.setReadOnly(True)
        self.txtbox_data.setMaximumBlockCount(10) #
        layout_outputs.addWidget(self.txtbox_data, stretch=1)
        
        # Create a plot widget for elevation over distance traveled
        self.plt_elev = pg.PlotWidget()
        self.plt_elev.setTitle('Elevation Profile')
        self.plt_elev.setLabel('left', 'elevation (cm)')
        self.plt_elev.setLabel('bottom', 'distance traveled (cm)')
        self.plt_elev.setBackground(background=pg.mkColor(250,250,150))
        self.plt_elev.showGrid(x=True, y=True)
        self.line_elev = self.plt_elev.plot(pen=pg.mkPen('m', width=3))
        self.distances, self.elevations = [], []
        self.prev_time = None
        layout_outputs.addWidget(self.plt_elev, stretch=2)
        
        widget_frame = QWidget()    # holds all other widgets and is set as central widget of the window
        widget_frame.setLayout(layout_h) #layout_h holds both the other layouts side by side
        self.setCentralWidget(widget_frame)
        
        self.ser_reader.message_data.connect(self.txtbox_data.appendPlainText) # Euler angles written to data textbox
        self.ser_reader.message_info.connect(self.txtbox_info.appendPlainText) # All other messages go into info textbox
        self.ser_reader.angles.connect(self.update_plot) # when message signal received, call graphing method
        self.ser_reader.finished.connect(self.on_finished) # re-enable buttons to be pressed if the SerialReader thread finishes without program exiting

    def update_plot(self, time_s, pitch_deg, roll_deg, yaw_deg, distance, elevation):
        # Update the angles plot
        '''
        self.times = (self.times + [time_s])[-self.MAX_PTS:]
        self.pitches = (self.pitches + [pitch_deg])[-self.MAX_PTS:]
        self.rolls = (self.rolls + [roll_deg])[-self.MAX_PTS:]
        '''
        self.times.append(time_s)
        self.pitches.append(pitch_deg)
        self.rolls.append(roll_deg)
        self.line_pitch.setData(self.times, self.pitches)
        self.line_roll.setData(self.times, self.rolls)
        
        # Update the elevation plot
        # Each sample moves the drone speed_cm_s * dt along its pitch direction
        if self.prev_time is None:      # first sample is the starting point
            self.distances, self.elevations = [0.0], [0.0]
        else: 
            self.distances.append(distance)
            self.elevations.append(elevation)
        self.prev_time = time_s # still update time if 0,0,0 that way these points are not counted in travel distance
        self.line_elev.setData(self.distances, self.elevations)
            
    def time_window_changed(self, value):
        # This method erases plotted values outside window. Saved in csv but not recoverable on GUI.
        self.MAX_PTS = value # pitch plot window will be changed on next update_plot function call
        self.txtbox_data.setMaximumBlockCount(self.MAX_PTS) # change datapoints shown immedietly
        self.plt.enableAutoRange()

    def set_running(self, running): # disable/enable buttons while data is logging
        self.txtbox_port.setEnabled(not running) 
        self.btn_start.setEnabled(not running)
        self.btn_end.setEnabled(running)

    def start_logging(self):
        self.txtbox_data.clear()
        self.times, self.pitches, self.rolls = [], [], []
        self.line_pitch.setData([], []) # used to plot pitch angle vs time
        self.line_roll.setData([], [])
        self.plt.enableAutoRange()
        self.distances, self.elevations = [], []
        self.prev_time = None
        self.line_elev.setData([], [])
        self.plt_elev.enableAutoRange()
        self.set_running(True) # disable/enable buttons when data is logging
        self.ser_reader.port = self.txtbox_port.text().strip()
        # Opens Serial & reads it ; creates csv file & populates it ; emits pitch signal to be displayed in MainWindow text and graph widgets
        self.ser_reader.start()  
        
    def on_finished(self):
        self.set_running(False) # disable/enable buttons when data logging is finished
        
    def closeEvent(self, event): # overwrite the default closeEvent inheirited by QMainWindow. 
        self.ser_reader.stop() # same as pressing stop button
        self.ser_reader.wait() # Avoid fatal crash when thread is terminated while writing to csv.  


app = QApplication(sys.argv)
window = MainWindow()
window.show()

app.exec()