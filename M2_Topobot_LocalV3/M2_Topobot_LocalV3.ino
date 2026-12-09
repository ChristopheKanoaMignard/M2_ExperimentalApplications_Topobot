/*
  We are getting corrupted bits likely due to an xbee transmit being called when xbee receive is still reading.
  To mitigate the issue, reduce frequency and length of xbee transmits.
  Since joystick is essentially just one of four directions,
  send J:0/1/2/3/4 for stationary, forwared, back, clockwise, counterclock.
  Now, only transmit when a direction is different from the old value. 
*/
#include <SoftwareSerial.h>
SoftwareSerial xbee(2, 3);   // RX, TX. Wire XBee DOUT (pin1) to arduino pin 2, XBee DIN (pin2) to pin 3

// Pinouts for joystick
const byte pin_joystick_x   = A2;
const byte pin_joystick_y   = A3;
const byte pin_joystick_btn = 2;

// Structure to bundle joystick variables
struct Joystick { 
  byte pinx, piny, pinbtn; // pins related to joystick
  int x, y; // If need be, could change int to byte and just double speed when talking to motor
  int ax, ay; // absolute values of joystick positions
  bool btn_pressed; // 1 if button pressed
  byte current_direc, old_direc;
}; 

Joystick joystick{pin_joystick_x, pin_joystick_y, pin_joystick_btn}; // all others initialize to 0

enum Direction { STOP = 0, FORWARD = 1, BACKWARD = 2, PIVOT_CWISE = 3, PIVOT_CCWISE = 4};
unsigned long joystick_previous_time = 0;
const int joystick_update_rate = 1500;
unsigned long btn_previous_time = 0;
const unsigned short btn_debounce = 1000; // How long to ignore repeated button presses
unsigned long long current_time;

void setup() {
  // Initialize Serial
  Serial.begin(9600);   // Serial serial used for displaying data via Serial Monitor or pySerial
  xbee.begin(9600);     // xbee serial used for RF communication between arduinos
  while (!Serial) {} // Trap execution until Serial is initialized
  Serial.println("L:Local arduino power on.");
  //while (xbee.available()) { // reset both arduinos simultaneously to confirm IMU setup correctly.
  //  char c = xbee.read();
  //  Serial.write(c); 
  //}
  
  // Configure joystick pins
  pinMode(joystick.pinbtn, INPUT_PULLUP); // uno does not have internal pulldown, so must invert the logic
  pinMode(joystick.pinx, INPUT); 
  pinMode(joystick.piny, INPUT); 
}






void loop() {
  current_time = millis();
  xbeeReceive();  // Always check for new transmissions
  
  if (millis() - joystick_previous_time >= joystick_update_rate) {
    // Read joystick inputs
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
  // Get joystick inputs and map it to the range -250 to 250
  // Joystick has a 10bit adc, but motor accepts 8bits for speed, so use map
  // Joystick is too sensitive, so ignore the ones position
  
  stick.x = map(analogRead(stick.pinx), 0, 1023, -255, 255);
  stick.y = map(analogRead(stick.piny), 0, 1023, -255, 255);
  stick.ax = abs(stick.x);
  stick.ay = abs(stick.y);
  stick.btn_pressed = !digitalRead(stick.pinbtn);   // button pin is internally pulled up, so invert the logic i.e. make 1 button press and 0 no press 
  
  static const int deadzone = 20;
  if (stick.ax < deadzone && stick.ay < deadzone) {
  stick.current_direc = STOP;
  } else if (stick.ax >= stick.ay) { 
  stick.current_direc = (stick.x > 0) ? FORWARD : BACKWARD;
  } else if (stick.ax < stick.ay) {  
  stick.current_direc = (stick.y > 0) ? PIVOT_CWISE : PIVOT_CCWISE;
  }

}

void xbeeTransmit() {
  // Format transmission as "J:x,y,b/n" where x,y,b are positions and btn bool. 
  char tx_buffer[18]; //Max chars in transmission is ~5(J:,\n) + 2*4(-255 is max size) + 1 = 14.
  
  sprintf(tx_buffer, "J:%d\n", joystick.current_direc);
  //xbee.print(tx_buffer);   // send transmission to remote throgh xbee
  Serial.print(tx_buffer); // view what was just transmitted
}

void xbeeReceive() {
  static char rx_buffer[128]; // Must be static/global or chars go missing
  static short idx = 0; // Must be static/global or chars go missing
  while (xbee.available()) { // receive transmission from remote through xbee
    char c = xbee.read();
    if (c == '\n') {
      // rx_buffer has been filled with one line ending in \n
      rx_buffer[idx] = c;
      idx++;
      // First two chars indicate content of received message, thus what to do with it.
      if (rx_buffer[0] == 'E' && rx_buffer[1] == ':') { // Euler angle transmissions start with E:
        // This transmission received over RF, and must be printed to Serial to be received by pySerial
        Serial.write(rx_buffer, idx); // write to send to pySerial
      } else if (rx_buffer[0] == 'R' && rx_buffer[1] == ':') {
        Serial.write(rx_buffer, idx);
      }
      rx_buffer[0] = '\0'; // \0 acts like endcaps that seals rx_buffer, so setting 0th element to \0 creates an "empty" buffer.
      idx = 0;
    }
    else if (c != '\r' && idx < 128 - 1) { // Sometimes arduino transmissions end in \r\n. Ensure \r never gets included.
      rx_buffer[idx] = c;
      idx++;
      rx_buffer[idx] = '\0'; // If idx is last index then idx++ is \0, so that even if there is valid data waiting in memory past that, we still top at idx++
    }
  }
}
