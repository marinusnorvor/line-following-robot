// IR sensor pins (left to right)

const int irLeft2 = A0;   // far left
const int irLeft1 = A1;   // left
const int irCenter = A2;  // center
const int irRight1 = A3;  // right
const int irRight2 = A4;  // far right

// Ultrasonic sensor pins

int Left_trig = 7;
int Left_echo = 8;

int Right_trig = 12;
int Right_echo = 13;

// L298N motor driver pins

const int motorRightIN1 = 9;
const int motorRightIN2 = 10;
const int motorRightENA = 11;  // right motor speed

const int motorLeftIN3 = 5;
const int motorLeftIN4 = 6;
const int motorLeftENB = 3;  // left motor speed



// Speeds (0 to 255)
int baseSpeed = 180;    // normal speed on the line
int maxSpeed = 255;
int minSpeed = 100;     // slowest a wheel can go, also used when searching for the line
int tunnelSpeed = 150;

// PID gains
float kp = 25.0;
float ki = 0.0;   // not used for now
float kd = 15.0;

// PID memory
float lastError = 0;
float integralError = 0;





// State of the car

// 0 = line following, 1 = tunnel, 2 = looking for the line after the tunnel

int currentState = 0;


// Main code

void setup() {
  // put your setup code here, to run once:
  Serial.begin(9600);

  pinMode(motorRightIN1, OUTPUT);
  pinMode(motorRightIN2, OUTPUT);
  pinMode(motorLeftIN3, OUTPUT);
  pinMode(motorLeftIN4, OUTPUT);
  pinMode(motorRightENA, OUTPUT);
  pinMode(motorLeftENB, OUTPUT);

  pinMode(Left_trig, OUTPUT);
  pinMode(Left_echo, INPUT);
  pinMode(Right_trig, OUTPUT);
  pinMode(Right_echo, INPUT);

  // IR pins are analog so they don't need pinMode

  // start with the motors off
  digitalWrite(motorRightIN1, LOW);
  digitalWrite(motorRightIN2, LOW);
  digitalWrite(motorLeftIN3, LOW);
  digitalWrite(motorLeftIN4, LOW);

  Serial.println("Robot initialized and ready!");
}

void loop() {
  // put your main code here, to run repeatedly:


  if (currentState == 0) {
    lineFollowingMode();
    checkForTunnel();
  } else if (currentState == 1) {
    tunnelNavigationMode();
    checkForTunnelExit();
  } else if (currentState == 2) {
    lineReacquisitionMode();
  }
}

// Motors

// speed goes from -255 to 255, minus means backwards
void setMotorSpeeds(int leftSpeed, int rightSpeed) {

  // left motor
  if (leftSpeed >= 0) {
    digitalWrite(motorLeftIN3, HIGH);
    digitalWrite(motorLeftIN4, LOW);
    analogWrite(motorLeftENB, leftSpeed);
  } else {
    digitalWrite(motorLeftIN3, LOW);
    digitalWrite(motorLeftIN4, HIGH);
    analogWrite(motorLeftENB, -leftSpeed);  // PWM can't be negative
  }

  // right motor
  if (rightSpeed >= 0) {
    digitalWrite(motorRightIN1, HIGH);
    digitalWrite(motorRightIN2, LOW);
    analogWrite(motorRightENA, rightSpeed);
  } else {
    digitalWrite(motorRightIN1, LOW);
    digitalWrite(motorRightIN2, HIGH);
    analogWrite(motorRightENA, -rightSpeed);
  }
}

void stopMotors() {
  analogWrite(motorLeftENB, 0);
  analogWrite(motorRightENA, 0);

  digitalWrite(motorLeftIN3, LOW);
  digitalWrite(motorLeftIN4, LOW);
  digitalWrite(motorRightIN1, LOW);
  digitalWrite(motorRightIN2, LOW);
}

void moveForward(int speed) {
  setMotorSpeeds(speed, speed);
}

void moveBackward(int speed) {
  setMotorSpeeds(-speed, -speed);
}

// spin on the spot
void turnLeft(int speed) {
  setMotorSpeeds(-speed, speed);
}

void turnRight(int speed) {
  setMotorSpeeds(speed, -speed);
}




// IR sensors

void readIRSensors(int* sensorValues) {
  sensorValues[0] = analogRead(irLeft2);
  sensorValues[1] = analogRead(irLeft1);
  sensorValues[2] = analogRead(irCenter);
  sensorValues[3] = analogRead(irRight1);
  sensorValues[4] = analogRead(irRight2);
}
// true if any sensor is on the black line
bool isLineDetected() {
  int sensors[5];
  readIRSensors(sensors);

  // black gives a low reading
  for (int i = 0; i < 5; i++) {
    if (sensors[i] < 500) {  // change 500 if the line is missed
      return true;
    }
  }
  return false;
}
// weighted average of the sensors
// -2000 = line under far left sensor, 0 = middle, 2000 = far right
int getLinePosition() {
  int sensors[5];
  readIRSensors(sensors);
  int weights[5] = { -2000, -1000, 0, 1000, 2000 };

  long weightedSum = 0;
  long totalValue = 0;
  for (int i = 0; i < 5; i++) {
    int invertedValue = 1023 - sensors[i];  // flip it so black is high
    weightedSum += (long)invertedValue * weights[i];
    totalValue += invertedValue;
  }
  if (totalValue == 0) return 0;  // don't divide by 0

  return weightedSum / totalValue;
}
// Ultrasonic sensors

// distance in cm
float getDistance(int trigPin, int echoPin) {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  // give up after 30 ms
  long duration = pulseIn(echoPin, HIGH, 30000);

  // sound moves 0.0343 cm per us, and it goes there and back so divide by 2
  float distance = duration * 0.0343 / 2;

  // no echo means nothing in range
  if (duration == 0) return 999.0;

  return distance;
}
float getLeftDistance() {
  return getDistance(Left_trig, Left_echo);
}
float getRightDistance() {
  return getDistance(Right_trig, Right_echo);
}
// PID

// error < 0 means the line is to the left, error > 0 means it is to the right
int calculatePID(float error) {
  float proportional = error * kp;

  integralError += error;
  integralError = constrain(integralError, -1000, 1000);  // stop it growing forever
  float integral = integralError * ki;

  float derivative = (error - lastError) * kd;
  lastError = error;

  float correction = proportional + integral + derivative;

  // the raw number can be too big for an int on the Nano,
  // so scale it down and keep it in the motor range first
  return (int)constrain(correction / 100.0, -255.0, 255.0);
}
// Line following

void lineFollowingMode() {
  int position = getLinePosition();

  int correction = calculatePID(position);

  // line on the right: left wheel faster, right wheel slower, so it turns right
  int leftSpeed = baseSpeed + correction;
  int rightSpeed = baseSpeed - correction;

  leftSpeed = constrain(leftSpeed, minSpeed, maxSpeed);
  rightSpeed = constrain(rightSpeed, minSpeed, maxSpeed);

  setMotorSpeeds(leftSpeed, rightSpeed);
}
// Tunnel check

unsigned long lastLineSeenTime = 0;
void checkForTunnel() {
  if (isLineDetected()) {
    lastLineSeenTime = millis();
    return;  // still on the line, no need to check walls
  }

  // a short gap in the line is not a tunnel
  if (millis() - lastLineSeenTime <= 300) {
    return;
  }

  // only read the ultrasonics now because they are slow
  float leftDist = getLeftDistance();
  float rightDist = getRightDistance();

  bool bothWallsDetected = (leftDist < 30 && rightDist < 30);

  if (bothWallsDetected) {
    currentState = 1;

    // clear the old line errors
    lastError = 0;
    integralError = 0;

    Serial.println("TUNNEL DETECTED - Switching to wall following");
  }
}
// Inside the tunnel

void tunnelNavigationMode() {
  float leftDist = getLeftDistance();
  float rightDist = getRightDistance();

  // no echo gives 999, so cap it at 30
  if (leftDist > 30) leftDist = 30;
  if (rightDist > 30) rightDist = 30;

  // error > 0 means we are closer to the left wall, so turn right
  // error < 0 means we are closer to the right wall, so turn left
  float error = rightDist - leftDist;

  int correction = calculatePID(error * 100);  // times 100 so it is on the same scale as the line

  int leftSpeed = tunnelSpeed + correction;
  int rightSpeed = tunnelSpeed - correction;

  leftSpeed = constrain(leftSpeed, minSpeed, maxSpeed);
  rightSpeed = constrain(rightSpeed, minSpeed, maxSpeed);

  setMotorSpeeds(leftSpeed, rightSpeed);
}
// Tunnel exit

unsigned long searchStartTime = 0;

void checkForTunnelExit() {
  float leftDist = getLeftDistance();
  float rightDist = getRightDistance();

  // both walls gone means we are out
  bool wallsGone = (leftDist > 30 && rightDist > 30);

  if (wallsGone) {
    currentState = 2;

    lastError = 0;
    integralError = 0;

    // start the 3 second search from now
    searchStartTime = millis();

    Serial.println("TUNNEL EXIT - Searching for line");
  }
}
// Finding the line again

void lineReacquisitionMode() {
  if (isLineDetected()) {
    currentState = 0;

    lastError = 0;
    integralError = 0;

    // so checkForTunnel doesn't think the line was lost
    lastLineSeenTime = millis();

    Serial.println("LINE FOUND - Resuming line following");
    return;
  }

  // drive forward slowly until a sensor sees the line
  moveForward(minSpeed);

  // give up after 3 seconds
  if (millis() - searchStartTime > 3000) {
    stopMotors();
    Serial.println("ERROR: Line not found after tunnel exit!");
    while (1)
      ;  // stop here until someone resets the board
  }
}
