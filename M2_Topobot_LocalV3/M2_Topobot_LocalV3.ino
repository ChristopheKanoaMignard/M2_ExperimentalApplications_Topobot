/*
 * 1. The main loop always checks if a message has been received over xbee.
 *    If a message has arrived, store each character of the message in a buffer, 
 *    then Serial write it so it can be read either by Serial monitor or the python GUI.
 * 2. Frequently check the position of the joystick, and assign that position a value of 0-4
 *    depending on the position. If the value has changed since the last check, 
 *    transmit J:%d where %d is the value 0-4 else transmit nothing. 
 *    Transmitting too frequently results in currupted bits when ongoing read interrupted by transmit.
 * 
 * Important note: XBee shield must have switch set to USB to flash sketch to arduino,
 * then set switch to Micro during operation to allow wireless communication. 
 * 
 */
 
#include <SoftwareSerial.h>
SoftwareSerial xbee(2, 3);   // RX, TX. Wire XBee DOUT (pin1) to arduino pin 2, XBee DIN (pin2) to pin 3

// Pinouts for joystick
const byte pin_joystick_x   = A2;
const byte pin_joystick_y   = A3;
const byte pin_joystick_btn = 2; // Button no longer does anything

// Structure to bundle joystick variables
struct Joystick { 
  byte pinx, piny, pinbtn; // pins related to joystick
  int x, y;                // joystick positions
  int ax, ay;              // absolute values of joystick positions
  //bool btn_pressed;      // 1 if button pressed (software invert hardware pullup)
  byte current_direc, old_direc;
}; 

Joystick joystick{pin_joystick_x, pin_joystick_y, pin_joystick_btn}; // all others initialize to 0

void setup() {
  // Initialize Serial
  Serial.begin(9600);   // Serial serial used for displaying data via Serial Monitor or pySerial
  xbee.begin(9600);     // xbee serial used for RF communication between arduinos
  while (!Serial) {}    // Trap execution until Serial is initialized
  Serial.println("L:Local arduino power on.");
  
  // Configure joystick pins
  //pinMode(joystick.pinbtn, INPUT_PULLUP); // Pressing button causes LOW
  pinMode(joystick.pinx, INPUT); 
  pinMode(joystick.piny, INPUT); 
}

unsigned long joystick_previous_time = 0;
const int joystick_update_rate = 250;
unsigned long current_time; // 49 days before overflow for millisecond counter.

void loop() {
  current_time = millis();
  xbeeReceive();  // Always check for new transmissions
  
  if (current_time - joystick_previous_time >= joystick_update_rate) {
    joystick_previous_time = current_time;
    readJoystickInputs(joystick);
    
    // Only transmit if the current direction is different than old direction
    if (joystick.old_direc != joystick.current_direc) {
      xbeeTransmit();
      joystick.old_direc = joystick.current_direc;
    }
  }
}

void readJoystickInputs(Joystick &stick) {
  // Get joystick inputs and map it to the range -255 to 255 since
  // Joystick is 10 bit adc, and PWM for motor is an 8 bit adc.
  // Previously the sqrt(x**2 + y**2) determined PWM while relative value and sign determined HBridge inputs
  // Simplify the process now to assign the joystick 1 of 5 positions, and send that value. 
  
  stick.x = map(analogRead(stick.pinx), 0, 1023, -255, 255);
  stick.y = map(analogRead(stick.piny), 0, 1023, -255, 255);
  stick.ax = abs(stick.x);
  stick.ay = abs(stick.y);
  // stick.btn_pressed = !digitalRead(stick.pinbtn);   // button pin is internally pulled up, so invert the logic i.e. make 1 button press and 0 no press 
  
  static const int deadzone = 20;
  enum Direction { STOP = 0, FORWARD = 1, BACKWARD = 2, PIVOT_CWISE = 3, PIVOT_CCWISE = 4 }; // enum is already compile-time constant, so no need for static const
  
  if (stick.ax < deadzone && stick.ay < deadzone) { // Joystick in middle
  stick.current_direc = STOP;
  } else if (stick.ax >= stick.ay) { // Joystick forward / back
  stick.current_direc = (stick.x > 0) ? FORWARD : BACKWARD;
  } else if (stick.ax < stick.ay) {  // Joystick left / right
  stick.current_direc = (stick.y > 0) ? PIVOT_CWISE : PIVOT_CCWISE;
  }

}

void xbeeTransmit() {
  /*
   * Format transmission as "J:d\n". 
   * "J:" preffix allows remote MC to parse the transmission.
   * d is a value between 0-4 that dictates the state for topobots motors (see enum Direction)
   */
    
  char tx_buffer[18]; // Max chars in transmission is ~5(J:,\n) + 2*4(-255 is max size) + 1 = 14.
  
  sprintf(tx_buffer, "J:%d\n", joystick.current_direc);
  // Why is xbee print no longer transmitting and Serial is??? Something broken on hardware?
  //xbee.print(tx_buffer);   // send transmission to remote throgh xbee
  Serial.print(tx_buffer);   // view what was just transmitted
}

void xbeeReceive() {
    static char rx_buffer[128]; // Must be static/global or chars go missing
    static short idx = 0;       // Must be static/global or chars go missing
    while (xbee.available()) {  // receive transmission from remote through xbee
        char c = xbee.read();
        
        if (c != '\r' && idx < 128 - 1) { // Sometimes arduino transmissions end in \r\n. Ensure \r never gets included.
          rx_buffer[idx] = c;
          idx++;
          rx_buffer[idx] = '\0'; // current val is c, next one is \0. Prevents premature reads accessing invalid memory.
            
            if (c == '\n') {
              // Send complete message over Serial to python GUI in utf-8
              Serial.write(rx_buffer, idx); 
              rx_buffer[0] = '\0'; // \0 acts like endcaps that seals rx_buffer, so setting 0th element to \0 creates an "empty" buffer.
              idx = 0;
            }
        }
        else if (idx >= 128 - 1) {
            rx_buffer[0] = '\0';
            idx = 0;
            Serial.println("L:Data too long or didnt end in /n.");
            break;
        }
        else {continue;}
    }
}
