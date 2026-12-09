// IMU should update Euler angles as fast as possible autonomously,
// and then every second or so, send the Euler angles over RF to the PC arduino.
// The motors should either run forward or backward continuously, or pivot 180 degrees.
// While pivoting, IMU should update, but transmissions should pause.
// Anything printed to Serial gets transmitted to PC arduino
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Wire.h>

Adafruit_MPU6050 mpu;

// Pinouts for motors.
const byte pin_motor1_in1   = 2;
const byte pin_motor1_speed = 5;
const byte pin_motor1_in2   = 4;
const byte pin_motor2_in1   = 3;
const byte pin_motor2_speed = 11;
const byte pin_motor2_in2   = 6;

// Pinouts for i2c communication with imu to calculate Euler angles
const byte pin_i2c_data = A4; // DO NOT CHANGE: i2c is hardwired to these pins on arduino uno
const byte pin_i2c_clck = A5;

// GLOBAL VARS
struct Motor {
  byte in1, in2, spd;
};
const Motor motor_left = {pin_motor1_in1, pin_motor1_in2, pin_motor1_speed};   // store motor pins in struct
const Motor motor_right = {pin_motor2_in1, pin_motor2_in2, pin_motor2_speed};

bool topobot_pivoting = false; // obsoleted unless I can get autopivot working
bool topobot_traveling = false; // if topoboat moving straight, transmit angles over xbee.

const int imu_update_rate = 4000;  // Microseconds between updating angles from imu. Should be as fast as possible, use find_loop_time=true to determine it.
unsigned long imu_previous_time = 0; // ulong provides 70min before overflow ulonglong is bad since micros() overflows after 70min, so would get locked out of update conditional
const unsigned long imuTx_update_rate = 1000000;  // Microseconds between transmitting current Euler angles.
unsigned long imuTx_previous_time = 0;

float imu_pitch = 0; // The measured angle after filtering. Gets updated every imu loop. (nose up/down)
float imu_roll = 0;  // The measured angle after filtering. Gets updated every imu loop. (axial rotation)
float imu_yaw = 0;   // Without magnetometer, we only have gyro, so drifts over time. (heading)
int gyro_bias_x = 0, gyro_bias_y = 0, gyro_bias_z = 0; // initialize with calibrateGyro in setup.

// Determine time for each loop. For debug purposes only.
long start = 0;
short elapsed = 0;   // Use this to find a max loop time, and imu_update_rate should always be greater
bool find_loop_time = false;

int joy_x, joy_y; // Joystick position received from xbeeReceive()
int joy_btn; // Treat this as a bool, but setting it as a bool overwrites joy_y in xbeeReceive since sscanf %d expect 2bytes but bool only 1byte. 





void setup() {
  // Initialize Serial
  Serial.begin(9600);
  while (!Serial) {} // Trap execution until Serial is initialized
  Serial.println("Remote arduino power on.");

  // Configure motor pins
  pinMode(pin_motor1_in1, OUTPUT);
  pinMode(pin_motor1_speed, OUTPUT);
  pinMode(pin_motor1_in2, OUTPUT);
  pinMode(pin_motor2_in1, OUTPUT);
  pinMode(pin_motor2_speed, OUTPUT);
  pinMode(pin_motor2_in2, OUTPUT);

  // Configure imu through i2c write commands
  Serial.println("Configuring imu...");
  if (!mpu.begin()) {
    Serial.println("Failed to find MPU6050 IMU. Connect IMU then reset."); // This error msg doesnt seem to print when it should
    while (1) {delay(10);} // Trap execution if IMU not working
  }
  mpu.setAccelerometerRange(MPU6050_RANGE_2_G); // Possible values: 2 4 8 16
  mpu.setGyroRange(MPU6050_RANGE_250_DEG); // Possible values: 250 500 1000 2000
  // Lower bandpass values results in smoother data but longer acquisition time. Low values seem negligable on acq time
  mpu.setFilterBandwidth(MPU6050_BAND_5_HZ); // Possibly values 5 10 21 44 94, higher is pointless
  Serial.println("IMU configuration complete!");
  calibrateGyro(200, true);
  Serial.println("IMU gyro calibration complete!");
}





void loop() {
  unsigned long current_time;
  current_time = micros();
  xbeeReceive(); // Check if a message has been received each loop.

  // Update IMU angle tracker every imu_update_rate microseconds without serial printing
  // add or (current_time - imu_previous_time < 0) if runtime beyond 70min desired (when micros() overflows)
  if (current_time - imu_previous_time >= imu_update_rate) {
    imu_previous_time = current_time;
    updateTopobotEulerAngles(0);
  }
  
  // Transmit Euler anlges every imuTx_update_rate microseconds, but only while traveling straight
  // add or (current_time - imuTx_previous_time < 0) if runtime beyond 70min desired (when micros() overflows)
  if (current_time - imuTx_previous_time >= imuTx_update_rate) {
    imuTx_previous_time = current_time;
    if (1) {xbeeTransmit();}// Transmit Euler angles while topobot moving straight
  }

  if (find_loop_time) {
    Serial.print((micros() - current_time)); Serial.println(" microseconds per loop");
  }
}





//////////////////////////////////////////////// START Tx and Rx Functions /////////////////////////////////////////////////////////////////////////
void xbeeReceive() {
  static char rx_buffer[128]; // Must be static/global or chars go missing
  static short idx = 0; // Must be static/global or chars go missing
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      // rx_buffer has been filled with one line, not including the final \n character
      // First two chars indicate content of received message, and what to do with it.
      if (rx_buffer[0] == 'J' && rx_buffer[1] == ':') {
        //Joystick transmission takes the form J:x,y,b where x and y are ints [-255, 255] for position of stick and b is a bool for button (1 pressed 0 not)
        sscanf(rx_buffer + 2, "%d,%d,%d", &joy_x, &joy_y, &joy_btn); //ignore leading "J:" and "," seperates the values
        // Serial.print("joy_x = " ); Serial.println(joy_x); Serial.print("joy_y = " ); Serial.println(joy_y); 
        steerManualPivot(joy_x, joy_y);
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

void xbeeTransmit() {
  // Format transmission as "E:P,R,Y/n" where P,R,Y are Euler angles rounded to 2 decimal places.
  char tx_buffer[48]; //Max chars in transmission is ~5(E:,\n)+7(-360.00 is max size)*3(3 angles) = 24 so double it to be safe.
  char p[8], r[8], y[8];
  dtostrf(imu_pitch, 0, 2, p); // convert floats to strings with 2 decimal point precision
  dtostrf(imu_roll, 0, 2, r);
  dtostrf(imu_yaw, 0, 2, y);
  sprintf(tx_buffer, "E:%s,%s,%s\n", p, r, y); //sprintf automatically writes stop char \0 at end.
  Serial.print(tx_buffer);
}
//////////////////////////////////////////////// END Tx and Rx Functions ----------------------------------------------------------------------





//////////////////////////////////////////////// START Steering Functions /////////////////////////////////////////////////////////////////////////
// If abs(x)>abs(y) and x>0 go forward or if x<0 go backward until conditions not met.
// If abs(x)<abs(y) and y>0 pivot right 180deg or if y<0 pivot left 180deg. Use IMU yaw to determine heading.


void steerManualPivot(int x, int y) {
  const int deadzone  = 20;
  const int pivot_pwm = 175;    // TUNE: must be enough to turn the bot without setpoint overshoot
  const int straight_pwm = 255; // maximum speed of motors when going straight. Forces constant velocity so distance traveled is calculable from kinematics

  // 1. Stop traveling
  if ((abs(x) < deadzone) && (abs(y) < deadzone)) {
    motorDrive(motor_left, 0);  // stop motor without brakes
    motorDrive(motor_right, 0);
    topobot_traveling = true; // Prevent transmitting euler angles
  }
  
  // 2. Travel straight forward/backward at constant velocity
  else if (abs(x) > abs(y)) { // Should maybe include a ramp up to maximum forward pwm
    int travel_dir = 1;
    if (x < 0) {travel_dir = -1;}

    motorDrive(motor_left, travel_dir * straight_pwm); // turn on motors
    motorDrive(motor_right, travel_dir * straight_pwm);
    topobot_traveling = true; // Resume RF transmission of euler angles 
  }
  
  // 3. Pivot while joystick is mostly left/right.
  else if (abs(x) < abs(y)) {
    if (y>0) {
      motorBrake(motor_right);
      motorDrive(motor_left, pivot_pwm);
    } else {
      motorBrake(motor_left);
      motorDrive(motor_right, pivot_pwm);
    }
    topobot_traveling = false; // Prevent transmitting euler angles
  }
}

void motorDrive(const Motor &m, int motor_speed) {
  // Positive speed = move topobot forward for either motor; motor_right is mounted mirrored.
  bool forward = (motor_speed >= 0);
  
  if (m.spd == motor_left.spd) { // Identify motor, and if hbridge should be configd normal or mirrored.
    digitalWrite(m.in1, forward);
    digitalWrite(m.in2, !forward);
  }
  else if (m.spd == motor_right.spd) {
    digitalWrite(m.in1, !forward);
    digitalWrite(m.in2, forward);
  }
  
  analogWrite(m.spd, abs(motor_speed));
}

void motorBrake(const Motor &m) {
  // activate dynamic braking
  digitalWrite(m.in1, HIGH);
  digitalWrite(m.in2, HIGH);
  analogWrite(m.spd, 255);
}

void motorBrake(const Motor &a, const Motor &b) {
  motorBrake(a);
  motorBrake(b);
}

//////////////////////////////////////////////// END Steering Functions ----------------------------------------------------------------------





//////////////////////////////////////////////// START IMU Functions /////////////////////////////////////////////////////////////////////////

void updateTopobotEulerAngles(bool talk_to_me) {
  // Get accel and gyro data from IMU. Calculate angles from trigonometry fo accel and integrating gyro.
  // Uses a simple complimentary filter, could maybe improve this by replacing with Kalman filter.
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);
  static const int rad_to_deg = 180/PI;

  // Loop time can vary, so record time between imu measurements
  static unsigned long last_imu_meas = micros(); // Must be saved between function instances
  unsigned long now = micros();
  float dt = (now - last_imu_meas) * 1e-6; // convert dt to seconds to convert gyro from veloctity to distance
  last_imu_meas = now;

  float ax = a.acceleration.x;
  float ay = a.acceleration.y;
  float az = a.acceleration.z;

  // Calculate Euler angle (i.e. pitch) for accel and gyro independantly
  // Define counter clockwise rotation with right hand rule as positive rotation: apply -1 to pitch after filtering
  float accel_pitch = -atan2(ay, sqrt(ax * ax + az * az)) * rad_to_deg;
  float accel_roll  = atan2(ax, sqrt(ay * ay + az * az)) * rad_to_deg;
  float gyro_pitch = -(g.gyro.x - gyro_bias_x) * dt * rad_to_deg;
  float gyro_roll  = (g.gyro.y - gyro_bias_y) * dt * rad_to_deg;
  float gyro_yaw   = (g.gyro.z - gyro_bias_z) * dt * rad_to_deg;

  // Complementary filter (alpha close to 1 trusts the gyro in the short term)
  const float alpha = 0.98;
  //gyro terms might need a - sign. Check hardware if gyro and accel agree.
  imu_pitch = ( alpha * (imu_pitch + gyro_pitch)  +  (1 - alpha) * accel_pitch );
  imu_roll  = ( alpha * (imu_roll  + gyro_roll)   +  (1 - alpha) * accel_roll  );

  // Yaw: gyro integration only. The accelerometer can't observe rotation about gravity.
  imu_yaw += gyro_yaw;
  if (imu_yaw > 180)  {imu_yaw -= 360;}      // Since yaw is only used for pivoting 180,
  else if (imu_yaw < -180) {imu_yaw += 360;} // measure yaw over [-180, 180]

  if (talk_to_me) {
    Serial.print("pitch (accel / filtered): ");
    Serial.print(accel_pitch); Serial.print(" / "); Serial.println(imu_pitch);
    Serial.print("roll  (accel / filtered): ");
    Serial.print(accel_roll);  Serial.print(" / "); Serial.println(imu_roll);
    Serial.print("yaw   (gyro only): ");
    Serial.println(imu_yaw);
    Serial.print("Loop time (dt)   : ");
    Serial.println(dt);
  }
}

// Call once at startup with topobot stationary. 
void calibrateGyro(int samples, bool talk_to_me) {
  sensors_event_t a, g, temp;
  int mod = int(samples/4);
  float sum_gx = 0, sum_gy = 0, sum_gz = 0;
  for (int i = 0; i < samples; i++) {
    mpu.getEvent(&a, &g, &temp);
    sum_gx += g.gyro.x;
    sum_gy += g.gyro.y;
    sum_gz += g.gyro.z;
    if (i % mod == 0 && talk_to_me) {
      Serial.print("Gyro calibrating: "); Serial.print(i); Serial.print("/"); Serial.print(samples); Serial.println("...");
    }
  }
  gyro_bias_x = sum_gx / samples; // Take the average of samples gyro measurements as the bias from 0
  gyro_bias_y = sum_gy / samples;
  gyro_bias_z = sum_gz / samples;
}

//////////////////////////////////////////////// END IMU Functions ----------------------------------------------------------------------



/*

  ///////////////// START DEPRICATED Motor Functions /////////////////


void steerAutoPivot(int x, int y) {
  const int   DEADZONE  = 20;
  const int   PIVOT_PWM = 120;    // TUNE: must be enough to turn the bot
  const int   STRAIGHT_PWM = 200; // maximum speed of motors when going straight. Forces constant velocity so distance traveled is calculable from kinematics
  const float PIVOT_ANGLE = 180.0;
  const float PIVOT_ANGLE_SLOW = 150.0; //TUNE: dont take too much time but take enough time
  static float yaw_start = 0;
  static int   pivot_dir;
  static byte  pivot_count = 0;
  static bool pivot_ready = true;
  static Motor motor_pivot;

  // 1. If currently pivoting, check current yaw against target, and stop once within tolerance.
  if (topobot_pivoting) {
    float turned = (imu_yaw - yaw_start) * pivot_dir;
    if (turned >= PIVOT_ANGLE_SLOW) {
      motorMirroring(motor_pivot, int(PIVOT_PWM / 3)); // Slow down pivot near setpoint

      if (turned >= PIVOT_ANGLE) { // End pivot
        motorBrake(motor_left, motor_right);
        pivot_count++;
        topobot_pivoting = false; // allow traveling straight to resume
      }
    }
    return; // Ignore other steering code while pivoting
  }
  // 2. Stop traveling and reset traveling flag
  if ((abs(x) < DEADZONE) && (abs(y) < DEADZONE)) {
    // Should maybe also set motor directions to 3 to induce dynamic braking
    motorBrake(motor_left, motor_right);
    topobot_traveling = false;
    pivot_ready = true; // must return stick to center or forward/backward to pivot again
  }
  // 3. Travel straight forward/backward at constant velocity
  else if ((abs(x) > abs(y)) && !topobot_traveling && !topobot_pivoting) { // Should maybe include a ramp up in maximum forward pwm
    int travel_dir = 1;
    if (x < 0) {
      travel_dir = -1;
    }

    motorMirroring(motor_left, travel_dir * STRAIGHT_PWM); // turn on motors
    motorMirroring(motor_right, travel_dir * STRAIGHT_PWM);
    topobot_traveling = true; // allow RF transmission of fresh IMU data to PC
    pivot_ready = true; // must return stick to center or forward/backward to pivot again
  }
  // 4. Initiate pivot if joystick is mostly left/right. Ignore joystick while pivoting.
  else if ((abs(x) < abs(y)) && !topobot_pivoting && pivot_ready) {
    motorBrake(motor_left, motor_right);
    imu_yaw = 180 * pivot_count % 2; // Mitigate yaw(gyro) drift by resetting yaw on each pivot.
    yaw_start = imu_yaw;
    if (y > 0) {
      motor_pivot = motor_left;  // Ready to pivot clockwise
      pivot_dir = 1;
    }
    else     {
      motor_pivot = motor_right;  // Ready to pivot counter-clockwise
      pivot_dir = -1;
    }

    motorMirroring(motor_pivot, PIVOT_PWM);
    topobot_traveling = false; // Autopivot prevents traveling, which prevents transmitting euler angles
    topobot_pivoting = true;
    pivot_ready = false;
  }
}

  void motorMirroring(byte pin_motorX_speed, int motor_speed) {
  // This function determines which motor is called and from sign of speed determines motor rotation direction
  // If motor1's duty cycle sign is +/- direction is 0/1
  // If motor2's duty cycle sign is +/- direction is 1/0

  byte direc = 1;  // 1 is "forward" for left motor and for drone, 0 is forward for right motor and drone
  if (pin_motorX_speed == pin_motor1_speed) {
    if (motor_speed < 0) {   // motor1: change direction when negative speed
      direc = 0;
    }
    motorChangeSpeed(motor_left.spd, abs(motor_speed));
    motorChangeDirection(motor_left.in1, motor_left.in2, direc);
  }
  else if (pin_motorX_speed == pin_motor2_speed) {
    if (motor_speed > 0) {   // motor2: change direction when positive speed
      direc = 0;
    }
    motorChangeSpeed(motor_right.spd, abs(motor_speed));
    motorChangeDirection(motor_right.in1, motor_right.in2, direc);
  }
  }

  void motorChangeSpeed(byte pin_motorX_speed, byte duty_cycle) {
  // Controls how fast motors move by using analogWrite(pin_motorX_speed, duty_cycle)
  analogWrite(pin_motorX_speed, duty_cycle);
  }

  void motorChangeDirection(byte pin_in1, byte pin_in2, byte direc) {
  // motor1 forward and motor2 backward
  if(direc==0) {
    digitalWrite(pin_in1, HIGH);
    digitalWrite(pin_in2, LOW);
  }
  // motor1 backward and motor2 forward
  else if(direc==1) { // Could simply be an else statement but might re-implement direc 2, 3,...
    digitalWrite(pin_in1, LOW);
    digitalWrite(pin_in2, HIGH);
  }
  else if(direc==3) { // Dynamic braking. Should implement to make straightaway stopping more consistent and prevent pivot overshoot.
    digitalWrite(pin_in1, HIGH);
    digitalWrite(pin_in2, HIGH);
  }
  }

  ///////////////// END Motor Functions --------------

  ///////////////// START DEPRICATED IMU Functions /////////////////

  // These function need to be updated to reflect new project.
  // Tasks to complete:
  // *** Calculate yaw and roll in addition to pitch
  // *** Update function names to represent new purpose
  // *** Improve serial statement messages
  // *** Implement Kalman filter instead of complementary (maybe)

  void updateTopobotEulerAngles(bool talk_to_me) {
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);

  // Loop time can vary wildly, so calculate time since last imu measurement
  static unsigned long last_imu_meas = micros(); // Must be saved between function instances
  unsigned long now = micros();
  float dt = (now - last_imu_meas) * 1e-6;
  last_imu_meas = now;

  float ax = a.acceleration.x;
  float ay = a.acceleration.y;
  float az = a.acceleration.z;

  // Calculate Euler angle (i.e. pitch) for accel and gyro independantly
  float accel_pitch = atan2(ay, sqrt(ax*ax + az*az));
  float accel_roll  = atan2(ax, sqrt(ay*ay + az*az));
  float gyro_pitch = (g.gyro.x - gyro_bias_x) * dt;
  float gyro_roll  = (g.gyro.y - gyro_bias_y) * dt;
  float gyro_yaw   = (g.gyro.z - gyro_bias_z) * dt;

  // Complementary filter (alpha close to 1 trusts the gyro in the short term)
  const float alpha = 0.98;
  //gyro terms might need a - sign. Check hardware if gyro and accel agree.
  imu_pitch = ( alpha * (imu_pitch + gyro_pitch)  +  (1-alpha) * accel_pitch ) * RAD_TO_DEG;
  imu_roll  = ( alpha * (imu_roll  + gyro_roll)   +  (1-alpha) * accel_roll  ) * RAD_TO_DEG;

  // Yaw: gyro integration only. The accelerometer can't observe rotation about gravity.
  imu_yaw += gyro_yaw * RAD_TO_DEG;
  if (imu_yaw > 180)  {imu_yaw -= 360;}   // Since yaw is only used for pivoting 180,
  if (imu_yaw < -180) {imu_yaw += 360;}   // measure yaw over [-180, 180]

  if (talk_to_me) {
    Serial.print("pitch (accel / filtered): ");
    Serial.print(accel_pitch); Serial.print(" / "); Serial.println(imu_pitch);
    Serial.print("roll  (accel / filtered): ");
    Serial.print(accel_roll);  Serial.print(" / "); Serial.println(imu_roll);
    Serial.print("yaw   (gyro only): ");
    Serial.println(imu_yaw);
  }
  }





  void updateBalancebotPitch(bool talk_to_me) {
  // Read accelerometer and gyrometer from imu using i2c
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp); // provide pointers to sensor variables to get filled by data from i2c
  float ax = float(a.acceleration.x);
  float ay = float(a.acceleration.y);
  float az = float(a.acceleration.z);
  float gx = float(g.gyro.x);
  float gy = float(g.gyro.y);
  float gz = float(g.gyro.z);
  if (talk_to_me){
    Serial.print("ax=");
    Serial.print(ax);
    Serial.print("   ay=");
    Serial.print(ay);
    Serial.print("   az=");
    Serial.println(az);
    Serial.print("gx=");
    Serial.print(gx);
    Serial.print("   gy=");
    Serial.println(gy);
    Serial.print("   gz=");
    Serial.println(gz);
  }

  // Calculate Euler angle (i.e. pitch) for accel and gyro independantly in degrees.
  float accel_pitch = atan2(ay, sqrt(ax * ax + az * az)) * 180 / PI; // convert from rad to deg.
  ///////////////////////////// Calculate yaw and roll from accelerometer ////////////////////////

  float gyro_pitch = gy * imu_update_rate * 0.001; // gy is in deg / sec, so convert dt to seconds
  //////////////////////////// Calculate yaw and roll from gyroscope ////////////////////////

  if (talk_to_me) {
    Serial.print("The pitch from accel is ");
    Serial.println(accel_pitch);
    ///////////////////////// Print accelerometer yaw and roll ////////////////////////
  }

  // Use Kalman filter to reduce noise by correcting erratic jumps of gyro measurements with more stable but less accurate accel measurements

  // Eventually Implement Kalman Filter ////////////////////////
  // For now, just use simplistic complementary filter. Make sure pre-factors sum to 1.
  imu_pitch = 0.4 * accel_pitch + 0.6 * (imu_pitch + gyro_pitch);
  //////////////////////////// Calculate yaw and roll using filter ////////////////////////
  if (talk_to_me) {
    Serial.print("Complementary filtered pitch is ");
    Serial.println(imu_pitch);
  }

  }

  ///////////////// END IMU Functions --------------



  //////// Depricated functions ///////////////
  int readJoystickAnalog(byte pin) {
  // Get joystick inputs and map it to the range -250 to 250
  // Joystick has a 10bit adc, but motor accepts 8bits for speed, so use map
  int val = map(analogRead(pin), 0, 1023, -250, 250);
  // Joystick is too sensitive, so ignore the ones position
  return val / 10 * 10;
  }
  bool readJoystickBtn(byte pin) {
  // button pin is internally pulled up, so invert the logic i.e. make 1 button press and 0 no press
  return !analogRead(pin);
  }

  void joystickQuadDirecMotor(int x, int y) {
  // DESCRIPTION
  // Master function that relays commands from joystick input to motor output
  int left  = x;
  int right = x;
  // pivot right
  if (y > 125) {
    left = left*-1;
  }
  // pivot left
  else if (y < -125) {
    right = right*-1;
  }

  left  = constrain(left,  -255, 255);
  right = constrain(right, -255, 255);

  if (0) {
    Serial.print("left: ");
    Serial.println(left);
    Serial.print("right: ");
    Serial.println(right);
  }
  motorMirroring(pin_motor1_speed, left);   // motor1 = left
  motorMirroring(pin_motor2_speed, right);  // motor2 = right
  }

  void joystickSteerMotor(int x, int y) {
  // DESCRIPTION
  // Master function that relays commands from joystick input to motor output
  int left  = x - y;
  int right = x + y;

  // Pivot turns: never let a wheel run against the joystick direction
  if (x >= 0) {
    left  = max(left, 0);
    right = max(right, 0);
  } else {
    left  = min(left, 0);
    right = min(right, 0);
  }

  left  = constrain(left,  -255, 255);
  right = constrain(right, -255, 255);
  if (0) {
    Serial.print("left: ");
    Serial.println(left);
    Serial.print("right: ");
    Serial.println(right);
  }
  motorMirroring(pin_motor1_speed, left);   // motor1 = left
  motorMirroring(pin_motor2_speed, right);  // motor2 = right
  }


*/
