//Analog pins for IR sensors array

const int irLeft2 = A0;   // Far left sensor
const int irLeft1 = A1;   // Mid left sensor
const int irCenter = A2;  // Center sensor
const int irRight1 = A3;  // Mid right sensor
const int irRight2 = A4;  // Far right sensor

// Ultrasonic sensor pins

int Left_trig = 7;  // Left ultrasonic trigger
int Left_echo = 8;  // Left ultrasonic echo

int Right_trig = 12;  // Right ultrasonic trigger
int Right_echo = 13;  // Right ultrasonic echo

// Motor Driver L298N

const int motorRightIN1 = 9;   // Right motor direction pin 1 (PWM)
const int motorRightIN2 = 10;  // Right motor direction pin 2 (PWM)
const int motorRightENA = 11;  // Right motor speed control (PWM)

const int motorLeftIN3 = 5;  // Left motor direction pin 3 (PWM)
const int motorLeftIN4 = 6;  // Left motor direction pin 4 (PWM)
const int motorLeftENB = 3;  // Left motor speed control (PWM)



// ********CONFIGURATING  VARIABLES ****************
// Speed settings (0-255 range)
int baseSpeed = 180;    // Base speed for straight line
int maxSpeed = 255;     // Maximum speed
int minSpeed = 100;     // Minimum speed for turns
int tunnelSpeed = 150;  // Speed inside tunnel

// PID tuning parameters
float kp = 25.0;  // Proportional gain
float ki = 0.0;   // Integral gain
float kd = 15.0;  // Derivative gain

// **********VARIABLES FOR PID **********
float lastError = 0;      // Previous error for derivative calculation
float integralError = 0;  // Accumulated error for integral term





// ((((((((((((((((VARIABLE  OF STATE OF ))))))))))))))))

// 0 = line following, 1 = tunnel navigation, 2 = line reacquisition

int currentState = 0;


// (((((((((THE MAIN CODE )))))))))

void setup() {
  // put your setup code here, to run once:
  // Initialize serial communication for debugging
  Serial.begin(9600);

  // Configure motor pins as outputs
  pinMode(motorRightIN1, OUTPUT);
  pinMode(motorRightIN2, OUTPUT);
  pinMode(motorLeftIN3, OUTPUT);
  pinMode(motorLeftIN4, OUTPUT);
  pinMode(motorRightENA, OUTPUT);
  pinMode(motorLeftENB, OUTPUT);

  // Configure ultrasonic sensor pins
  pinMode(Left_trig, OUTPUT);
  pinMode(Left_echo, INPUT);
  pinMode(Right_trig, OUTPUT);
  pinMode(Right_echo, INPUT);

  // IR sensors are analog inputs (default mode, no pinMode needed)

  // Initial motor state - stopped
  digitalWrite(motorRightIN1, LOW);
  digitalWrite(motorRightIN2, LOW);
  digitalWrite(motorLeftIN3, LOW);
  digitalWrite(motorLeftIN4, LOW);

  Serial.println("Robot initialized and ready!");
}

void loop() {
  // put your main code here, to run repeatedly:


  // State machine - run appropriate mode based on current state

  if (currentState == 0) {
    // State 0: Line Following Mode
    lineFollowingMode();
    checkForTunnel();  // Continuously check if entering tunnel
  } else if (currentState == 1) {
    // State 1: Tunnel Navigation Mode
    tunnelNavigationMode();
    checkForTunnelExit();  // Continuously check if exiting tunnel
  } else if (currentState == 2) {
    // State 2: Line Reacquisition Mode
    lineReacquisitionMode();
  }
}

// ========== MOTOR CONTROL FUNCTIONS ==========
// Set individual motor speeds (-255 to +255)
// Positive = forward, Negative = backward


// ========== MOTOR CONTROL FUNCTIONS (CORRECTED) ==========

// Set individual motor speeds (-255 to +255)
// Positive = forward, Negative = backward
void setMotorSpeeds(int leftSpeed, int rightSpeed) {

  // ===== LEFT MOTOR CONTROL =====
  if (leftSpeed >= 0) {
    // Forward direction
    digitalWrite(motorLeftIN3, HIGH);      // Direction pin: Forward
    digitalWrite(motorLeftIN4, LOW);       // Direction pin: Forward
    analogWrite(motorLeftENB, leftSpeed);  // Speed control via PWM
  } else {
    // Backward direction
    digitalWrite(motorLeftIN3, LOW);        // Direction pin: Backward
    digitalWrite(motorLeftIN4, HIGH);       // Direction pin: Backward
    analogWrite(motorLeftENB, -leftSpeed);  // Speed control (make positive)
  }

  // ===== RIGHT MOTOR CONTROL =====
  if (rightSpeed >= 0) {
    // Forward direction
    digitalWrite(motorRightIN1, HIGH);       // Direction pin: Forward
    digitalWrite(motorRightIN2, LOW);        // Direction pin: Forward
    analogWrite(motorRightENA, rightSpeed);  // Speed control via PWM
  } else {
    // Backward direction
    digitalWrite(motorRightIN1, LOW);         // Direction pin: Backward
    digitalWrite(motorRightIN2, HIGH);        // Direction pin: Backward
    analogWrite(motorRightENA, -rightSpeed);  // Speed control (make positive)
  }
}

// Stop both motors
void stopMotors() {
  // Set both motors to zero speed
  analogWrite(motorLeftENB, 0);
  analogWrite(motorRightENA, 0);

  // Set direction pins to LOW (optional, for safety)
  digitalWrite(motorLeftIN3, LOW);
  digitalWrite(motorLeftIN4, LOW);
  digitalWrite(motorRightIN1, LOW);
  digitalWrite(motorRightIN2, LOW);
}

// Move forward at specified speed
void moveForward(int speed) {
  setMotorSpeeds(speed, speed);
}

// Move backward at specified speed (bonus function)
void moveBackward(int speed) {
  setMotorSpeeds(-speed, -speed);
}

// Turn in place - left (bonus function)
void turnLeft(int speed) {
  setMotorSpeeds(-speed, speed);  // Left backward, right forward
}

// Turn in place - right (bonus function)
void turnRight(int speed) {
  setMotorSpeeds(speed, -speed);  // Left forward, right backward
}




// ========== IR SENSOR FUNCTIONS ==========

// Read raw analog values from all 5 IR sensors
void readIRSensors(int* sensorValues) {
  sensorValues[0] = analogRead(irLeft2);   // Far left
  sensorValues[1] = analogRead(irLeft1);   // left
  sensorValues[2] = analogRead(irCenter);  // Center
  sensorValues[3] = analogRead(irRight1);  // right
  sensorValues[4] = analogRead(irRight2);  // Far right
}
// Check if line is detected by any sensor
// Returns true if at least one sensor sees black line
bool isLineDetected() {
  int sensors[5];
  readIRSensors(sensors);

  // Check each sensor (lower value = darker/black line)
  for (int i = 0; i < 5; i++) {
    if (sensors[i] < 500) {  // Threshold: adjust based on testing
      return true;           // Line found
    }
  }
  return false;  // No line detected
}
// Calculate line position using weighted average
// Returns: -2000 (far left) to +2000 (far right), 0 = centered
int getLinePosition() {
  int sensors[5];
  readIRSensors(sensors);
  // Weight for each sensor position
  int weights[5] = { -2000, -1000, 0, 1000, 2000 };

  long weightedSum = 0;
  long totalValue = 0;
  // Invert readings (higher value = more black detected)
  for (int i = 0; i < 5; i++) {
    int invertedValue = 1023 - sensors[i];  // Invert so black = high
    weightedSum += (long)invertedValue * weights[i];
    totalValue += invertedValue;
  }
  // Avoid division by zero
  if (totalValue == 0) return 0;

  // Calculate position
  return weightedSum / totalValue;
}
// ========== ULTRASONIC SENSOR FUNCTIONS ==========

// Measure distance using ultrasonic sensor
// Returns distance in centimeters
float getDistance(int trigPin, int echoPin) {
  // Send ultrasonic pulse
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  // Measure echo pulse duration (timeout after 30ms)
  long duration = pulseIn(echoPin, HIGH, 30000);

  // Calculate distance
  // Speed of sound = 343 m/s = 0.0343 cm/µs
  // Divide by 2 because sound travels to object and back
  float distance = duration * 0.0343 / 2;

  // Return 999 if no echo (no obstacle detected)
  if (duration == 0) return 999.0;

  return distance;
}
// Get distance from left wall
float getLeftDistance() {
  return getDistance(Left_trig, Left_echo);
}
// Get distance from right wall
float getRightDistance() {
  return getDistance(Right_trig, Right_echo);
}
// ========== PID CONTROL FUNCTION ==========
// Calculate PID correction based on error
// Error: negative = line is left, positive = line is right
int calculatePID(float error) {
  // P - Proportional: responds to current error
  float proportional = error * kp;

  // I - Integral: accumulates error over time (corrects persistent drift)
  integralError += error;
  // Prevent integral windup (limit accumulation)
  integralError = constrain(integralError, -1000, 1000);
  float integral = integralError * ki;

  // D - Derivative: responds to rate of change (reduces oscillation)
  float derivative = (error - lastError) * kd;
  lastError = error;

  // Total correction = sum of all three terms
  float correction = proportional + integral + derivative;

  // Scale down and limit to motor range so it fits in an int
  return (int)constrain(correction / 100.0, -255.0, 255.0);
}
// ========== LINE FOLLOWING MODE ==========
void lineFollowingMode() {
  // Get current position of line (-2000 to +2000)
  int position = getLinePosition();

  // Calculate PID correction
  int correction = calculatePID(position);

  // Adjust motor speeds based on correction
  // If line is right (+correction), slow right motor to turn right
  // If line is left (-correction), slow left motor to turn left
  int leftSpeed = baseSpeed + correction;
  int rightSpeed = baseSpeed - correction;

  // Keep speeds within valid range
  leftSpeed = constrain(leftSpeed, minSpeed, maxSpeed);
  rightSpeed = constrain(rightSpeed, minSpeed, maxSpeed);

  // Apply calculated speeds to motors
  setMotorSpeeds(leftSpeed, rightSpeed);
}
// ========== TUNNEL DETECTION ==========
// Track when line was last seen
unsigned long lastLineSeenTime = 0;
void checkForTunnel() {
  // Update last line seen time
  if (isLineDetected()) {
    lastLineSeenTime = millis();
    return;  // Line is seen, no need to check for walls
  }

  // Only check for walls if line has been lost for more than 300ms
  if (millis() - lastLineSeenTime <= 300) {
    return;
  }

  // Get distances from both walls
  float leftDist = getLeftDistance();
  float rightDist = getRightDistance();

  // Check if both walls are detected (close proximity)
  bool bothWallsDetected = (leftDist < 30 && rightDist < 30);

  // Enter tunnel mode if walls are detected and line is lost
  if (bothWallsDetected) {
    // Switch to tunnel navigation
    currentState = 1;  // 1 = tunnel mode

    // Reset PID variables for tunnel navigation
    lastError = 0;
    integralError = 0;

    Serial.println("TUNNEL DETECTED - Switching to wall following");
  }
}
// ========== TUNNEL NAVIGATION MODE ==========

void tunnelNavigationMode() {
  // Get distances from both walls
  float leftDist = getLeftDistance();
  float rightDist = getRightDistance();

  // Cap distances at 30 cm (no echo returns 999)
  if (leftDist > 30) leftDist = 30;
  if (rightDist > 30) rightDist = 30;

  // Calculate centering error
  // Positive error = too close to left wall (need to go right)
  // Negative error = too close to right wall (need to go left)
  float error = rightDist - leftDist;

  // Use PID to calculate correction for centering
  int correction = calculatePID(error * 100);  // Scale error for PID

  // Adjust motor speeds to stay centered between walls
  int leftSpeed = tunnelSpeed + correction;
  int rightSpeed = tunnelSpeed - correction;

  // Constrain speeds to safe range
  leftSpeed = constrain(leftSpeed, minSpeed, maxSpeed);
  rightSpeed = constrain(rightSpeed, minSpeed, maxSpeed);

  // Apply speeds to motors
  setMotorSpeeds(leftSpeed, rightSpeed);
}
// ========== TUNNEL EXIT DETECTION ==========
// Track when the line search started
unsigned long searchStartTime = 0;

void checkForTunnelExit() {
  // Get distances from both walls
  float leftDist = getLeftDistance();
  float rightDist = getRightDistance();

  // Tunnel exit detected when both walls disappear (far away)
  bool wallsGone = (leftDist > 30 && rightDist > 30);

  if (wallsGone) {
    // Switch to line reacquisition mode
    currentState = 2;  // 2 = line reacquisition

    // Reset PID for line following
    lastError = 0;
    integralError = 0;

    // Start the search timer
    searchStartTime = millis();

    Serial.println("TUNNEL EXIT - Searching for line");
  }
}
// ========== LINE REACQUISITION MODE ==========

void lineReacquisitionMode() {
  // Check if line is found
  if (isLineDetected()) {
    // Line found! Switch back to line following
    currentState = 0;  // 0 = line following

    // Reset PID variables
    lastError = 0;
    integralError = 0;

    // Update last line seen time
    lastLineSeenTime = millis();

    Serial.println("LINE FOUND - Resuming line following");
    return;  // Exit function
  }

  // Line not found yet - move forward slowly to search
  moveForward(minSpeed);

  // Safety timeout: stop if line not found after 3 seconds
  if (millis() - searchStartTime > 3000) {
    stopMotors();
    Serial.println("ERROR: Line not found after tunnel exit!");
    while (1)
      ;  // Stop program - manual intervention needed
  }
}