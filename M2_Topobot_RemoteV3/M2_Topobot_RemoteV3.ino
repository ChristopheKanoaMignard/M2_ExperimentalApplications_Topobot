/*
 * 1. On each main loop, check if a wireless message has been received via Serial. 
 *    The only special message is joystick messages prefixed by "J:".
 *    Change topobot motor state in response to this message. 
 * 2. Motor can be in states 0-4. 
 *    0(Stationary) means both motor PWM (i.e. speeds) get set to 0.
 *    1(Forward)/2(Backward) means both motor PWM are set to maximum while 
 *    input 1 is opposite of input 2, and 
 *    right motors's inputs are the opposite of left motors's since it is mirrored.
 *    3(Pivot Cwise)/4(pivot CCwise) means one wheel breaks while the other drives forward.
 * 3. Euler angles should be updated as fast as possible for maximum accuracy. 
 *    Set find_loop_time = True to find this rate.
 *    Angles from accel determined via trig; angles from gyro via integration.
 *    Angles from both are combined by complimentary filter that 
 *    trusts gyro in short term and accel in long term to 
 *    benefit from strengths and mitigate weaknesses of each. 
 *    At a slower rate, the angles are transmitted over XBee, 
 *    but only if topobot is moving in a straight line. 
 * 4. When moving in a straight line, transmit Euler angles via Serial in the form of 
 *    "E:P,R,Y\n" where P,R,Y are Euler angles rounded to 2 decimal places.
 *    If topobot not traveling in a straight line, instead transmit
 *    "E:0.0,0.0,0.0\n".
 */

#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Wire.h>

Adafruit_MPU6050 mpu;

// Pinouts for motors.
const byte pin_motor1_in1   = 2;  // to HBridge input 1
const byte pin_motor1_speed = 5;  // to HBridge enable A
const byte pin_motor1_in2   = 4;  // to HBridge input 2
const byte pin_motor2_in1   = 3;  // to HBridge input 3
const byte pin_motor2_speed = 11; // to HBridge enable B
const byte pin_motor2_in2   = 6;  // to HBridge input 4

// Pinouts for i2c communication with imu to calculate Euler angles
const byte pin_i2c_data = A4; // DO NOT CHANGE: i2c is hardwired to these pins on arduino uno
const byte pin_i2c_clck = A5;

// GLOBAL VARS
struct Motor {
  byte in1, in2, spd;  
};
// store motor pins in struct. Simplifies function calls to pass all pins as a single pointer. 
const Motor motor_left = {pin_motor1_in1, pin_motor1_in2, pin_motor1_speed};   
const Motor motor_right = {pin_motor2_in1, pin_motor2_in2, pin_motor2_speed};

byte joy_direc; // Joystick position received from xbeeReceive()

bool topobot_traveling = false; // if topobot moving straight, transmit angles over xbee.

const int imu_update_rate = 4000;  // Microseconds between updating angles from imu. Should be as fast as possible, use find_loop_time=true to determine it.
unsigned long imu_previous_time = 0; // ulong provides 70min before overflow ulonglong is bad since micros() overflows after 70min, so would get locked out of update conditional
const unsigned long imuTx_update_rate = 1000000;  // Microseconds between transmitting current Euler angles.
unsigned long imuTx_previous_time = 0;

// Angles updated every imu_update_rate µs and transmited over xbee every imuTx_update_rate µs
float imu_pitch = 0; // The measured angle after filtering. (nose up/down)
float imu_roll = 0;  // The measured angle after filtering. (spinal rotation)
float imu_yaw = 0;   // Without magnetometer, we only have gyro, so drifts over time. (heading)
int gyro_bias_x = 0, gyro_bias_y = 0, gyro_bias_z = 0; // initialize with calibrateGyro in setup.

// Determine time for each loop. For debug/optimization purposes only.
long start = 0;
short elapsed = 0;   // imu_update_rate should be slightly greater than this value
bool find_loop_time = false;

void setup() {
  // Initialize Serial
  Serial.begin(9600);
  while (!Serial) {} // Trap execution until Serial is initialized
  Serial.println("R:Remote arduino power on.");

  // Configure motor pins
  pinMode(pin_motor1_in1,   OUTPUT);
  pinMode(pin_motor1_speed, OUTPUT);
  pinMode(pin_motor1_in2,   OUTPUT);
  pinMode(pin_motor2_in1,   OUTPUT);
  pinMode(pin_motor2_speed, OUTPUT);
  pinMode(pin_motor2_in2,   OUTPUT);

  // Configure imu through i2c write commands
  Serial.println("R:Configuring imu...");
  if (!mpu.begin()) {
    // Error message never prints. Seems like there is no easy way to enforce a timeout...
    Serial.println("R:Failed to find MPU6050 IMU. Connect IMU then reset."); 
    while (1) {delay(10);} // Trap execution if IMU not working
  }
  mpu.setAccelerometerRange(MPU6050_RANGE_2_G); // Possible values: 2 4 8 16
  mpu.setGyroRange(MPU6050_RANGE_250_DEG);      // Possible values: 250 500 1000 2000
  // Lower bandpass values results in smoother data but longer acquisition time. Low values seem negligable on acq time
  mpu.setFilterBandwidth(MPU6050_BAND_5_HZ);    // Possibly values 5 10 21 44 94, higher is pointless
  Serial.println("R:IMU configuration complete!");
  calibrateGyro(1000, true);
  Serial.println("R:IMU gyro calibration complete!");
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
    xbeeTransmit(); // Transmit Euler angles while topobot moving straight
  }

  if (find_loop_time) {
    Serial.print("R:"); Serial.print((micros() - current_time)); Serial.println(" µs for this loop.");
  }
}


//////////////////////////////////////////////// START Tx and Rx Functions /////////////////////////////////////////////////////////////////////////
void xbeeReceive() {
  /*
   * First two chars indicate content of received message, and what to do with it.
   * Currently only J: is a recongized transmission prefix identifying itself as a joystick transmission.
   * Change state of topobot motors in response to received joystick message. 
   */
  static char rx_buffer[128]; // Must be static/global or chars go missing
  static short idx = 0;       // Must be static/global or chars go missing
  while (Serial.available()) {
    char c = Serial.read();   // Read incoming message byte-by-byte and FIFO
    
    if (c == '\n') { // transmissions should end with "\n"
      if (rx_buffer[0] == 'J' && rx_buffer[1] == ':') {  // joystick transmission prefix
        //ignore leading two chars "J:" and trailing number fills joy_direc pointer
        sscanf(rx_buffer + 2, "%d", &joy_direc); 
        steerManualPivot(joy_direc);  // change state of topobot motors (stop, forward, backward, pivot cwise, pivot ccwise)
        //Serial.print("R:joy_direc = " ); Serial.println(joy_direc);
      }
      rx_buffer[0] = '\0'; // Prevent reads into invalid memory. \0 acts like endcaps that seals rx_buffer, so setting 0th element to \0 creates an "empty" buffer.
      idx = 0;
    }
    else if (c != '\r' && idx < 128 - 1) { // Sometimes arduino transmissions end in \r\n. Ensure \r never gets included.
      rx_buffer[idx] = c;
      idx++;
      rx_buffer[idx] = '\0'; // If idx is last index then idx++ is \0, to prevent accidental reads beyond where we've written
    }
  }
}

void xbeeTransmit() {
  /*
   * Format transmission as "E:P,R,Y/n" where P,R,Y are Euler angles rounded to 2 decimal places.
   * Unless topobot not moving linearly, then send 0.0 for all angles.
   * This makes dummy transmissions obvious.
   */
  char tx_buffer[48]; //Max chars in transmission is ~5(E:,\n) + 7(-360.00 is max size)*3(3 angles) = 24 chars so double it to be safe.
  char p[8], r[8], y[8];
  if (topobot_traveling) {
    dtostrf(imu_pitch, 0, 2, p); // convert floats to strings with 2 decimal point precision
    dtostrf(imu_roll, 0, 2, r);
    dtostrf(imu_yaw, 0, 2, y);
    sprintf(tx_buffer, "E:%s,%s,%s\n", p, r, y); // sprintf automatically writes stop char \0 at end.
  } else {sprintf(tx_buffer, "E:0.0,0.0,0.0\n");}
  Serial.print(tx_buffer);
}
//////////////////////////////////////////////// END Tx and Rx Functions ----------------------------------------------------------------------





//////////////////////////////////////////////// START Steering Functions /////////////////////////////////////////////////////////////////////////

void steerManualPivot(int joy_direc) {
  /*
   * Called when a message like "J:joy_direc" is received over xbee
   * Change topobot motor state depending on joy_direc value.
   */
  const int pivot_pwm = 175;    // pivot slower than max speed to prevent skittering
  const int straight_pwm = 255; // maximum speed of motors when going straight. Forces constant velocity so distance traveled is calculable from kinematics

  // 0. Stop traveling
  if (joy_direc == 0) {
    motorDrive(motor_left, 0, motor_right, 0);   // stop motor without brakes
    topobot_traveling = false;                   // Prevent transmitting euler angles
  }
  
  // 1-2. Travel straight forward/backward at constant velocity
  else if (joy_direc == 1 or joy_direc == 2) { // Should maybe include a ramp up to maximum forward pwm
    int motor_speed = 1 * straight_pwm;                     // Move forward...
    if (joy_direc == 2) {travel_dir = -1 * straight_pwm;}   // ... or backward

    motorDrive(motor_left, motor_speed, motor_right, motor_speed);  // turn on motors
    topobot_traveling = true;                                       // Resume transmitting euler angles
  }
  
  // 3-4. Pivot while joystick is mostly left/right.
  else if (joy_direc == 3 or joy_direc == 4) {
    if (joy_direc == 3) {
      motorBrake(motor_right);             // Brake one wheel...
      motorDrive(motor_left, pivot_pwm);   // ... and drive the other
    } else {
      motorBrake(motor_left);              // Brake one wheel...
      motorDrive(motor_right, pivot_pwm);  // ... and drive the other
    }
    topobot_traveling = false; // Prevent transmitting euler angles
  }
  Serial.print("R:Euler Transmit "); Serial.println(topobot_traveling); 
}

void motorDrive(const Motor &m, int motor_speed) {
  // Positive speed = move topobot forward for either motor; motor_right is mounted mirrored.
  bool forward = (motor_speed >= 0);
  
  // Identify motor, thus if hbridge should be configd normal or mirrored.
  if (m.spd == motor_left.spd) { 
    digitalWrite(m.in1, forward);
    digitalWrite(m.in2, !forward);
  }
  else if (m.spd == motor_right.spd) {
    digitalWrite(m.in1, !forward);
    digitalWrite(m.in2, forward);
  }
  
  analogWrite(m.spd, abs(motor_speed));
}

void motorDrive(const Motor &m1, int motor_speed1, const Motor &m2, int motor_speed2) {
  motorDrive(m1, motor_speed1);
  motorDrive(m2, motor_speed2);
}

void motorBrake(const Motor &m) {
  // activate dynamic braking
  digitalWrite(m.in1, HIGH);
  digitalWrite(m.in2, HIGH);
  analogWrite(m.spd, 255);
}

void motorBrake(const Motor &m1, const Motor &m2) {
  motorBrake(m1);
  motorBrake(m2);
}

//////////////////////////////////////////////// END Steering Functions ----------------------------------------------------------------------





//////////////////////////////////////////////// START IMU Functions /////////////////////////////////////////////////////////////////////////

void updateTopobotEulerAngles(bool talk_to_me) {
  /*
   *   Get accel and gyro data from IMU. 
   *   Calculate angles from accel using trigonometry and gyro by integrating.
   */
  // Uses a simple complimentary filter, could maybe improve this by replacing with Kalman filter.
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);
  static const int rad_to_deg = 180/PI;

  // Loop time can vary, so record time between imu measurements
  static unsigned long last_imu_meas = micros(); // Must be saved between function instances
  unsigned long now = micros();
  float dt = (now - last_imu_meas) * 1e-6; // convert dt to seconds to convert gyro from veloctity to distance
  last_imu_meas = now;

  float ax = a.acceleration.x; float ay = a.acceleration.y; float az = a.acceleration.z;

  // First calculate Euler angles for accel and gyro independantly
  // Define counter clockwise rotation as positive rotation via right hand rule
  float accel_pitch = -atan2(ay, sqrt(ax * ax + az * az)) * rad_to_deg;
  float accel_roll  =  atan2(ax, sqrt(ay * ay + az * az)) * rad_to_deg;
  float gyro_pitch = -(g.gyro.x - gyro_bias_x) * dt * rad_to_deg;
  float gyro_roll  =  (g.gyro.y - gyro_bias_y) * dt * rad_to_deg;
  float gyro_yaw   =  (g.gyro.z - gyro_bias_z) * dt * rad_to_deg;

  // Complementary filter (alpha closer to 1 trusts the gyro in the short term)
  // Should tune alpha based on error analysis of gyro vs error of accel. 0.98 is just a first guess
  const float alpha = 0.98;
  //gyro terms might need a - sign. Check hardware if gyro and accel agree.
  imu_pitch = ( alpha * (imu_pitch + gyro_pitch)  +  (1 - alpha) * accel_pitch );
  imu_roll  = ( alpha * (imu_roll  + gyro_roll)   +  (1 - alpha) * accel_roll  );

  // Yaw: gyro integration only. The accelerometer can't observe rotation about gravity.
  imu_yaw += gyro_yaw;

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

void calibrateGyro(int samples, bool talk_to_me) {
  /* 
   *  Call once at startup with topobot stationary and on level surface. 
   *  Take the average of samples gyro measurements as the bias for each axis.
   *  During runtime measurements, apply these biases to gyro results. 
   *  Give status updates every 25% of the way through calibration. 
   */
   
  sensors_event_t a, g, temp;
  int mod = int(samples/4);
  float sum_gx = 0, sum_gy = 0, sum_gz = 0;
  for (int i = 0; i < samples; i++) {
    mpu.getEvent(&a, &g, &temp);
    sum_gx += g.gyro.x;
    sum_gy += g.gyro.y;
    sum_gz += g.gyro.z;
    if (i % mod == 0 && talk_to_me) {
      Serial.print("R:Gyro calibrating: "); Serial.print(i); Serial.print("/"); Serial.print(samples); Serial.println("...");
    }
  }
  // Take the average of samples gyro measurements as the bias from true 0
  gyro_bias_x = sum_gx / samples; 
  gyro_bias_y = sum_gy / samples;
  gyro_bias_z = sum_gz / samples;
}

//////////////////////////////////////////////// END IMU Functions ----------------------------------------------------------------------




///////////////////////// YE BE HEADIN OFF THE MAP. BEWARE, HERE THERE BE BUGS. ////////////////////////////////////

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
