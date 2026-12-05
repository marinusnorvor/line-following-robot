# Line Following Robot

This is the Arduino code for a line following car. We built it as a team project for the Introduction to Engineering course at Ashesi University.

## My part

I wrote the PID control code. This is the part that keeps the car on the line and centred between the walls in the tunnel.

## What the car does

The car works in three modes.

1. **Line following.** The car follows a black line using five IR sensors. A PID controller changes the speed of each motor to keep the line in the middle.
2. **Tunnel.** When the car loses the line for more than 300 ms and sees a wall on both sides closer than 30 cm, it goes into tunnel mode. In the tunnel it uses two ultrasonic sensors to stay in the middle between the walls.
3. **Finding the line again.** When both walls are further than 30 cm away, the car has left the tunnel. It moves forward slowly to look for the line. When it finds the line, it goes back to line following. If it does not find the line in 3 seconds, it stops and waits for someone to restart it.

## Parts

- Arduino Nano
- L298N motor driver
- 2 DC motors
- 5 IR sensors (analog)
- 2 ultrasonic sensors (one on the left, one on the right)

## Pins

| Pin | Connected to |
|-----|--------------|
| A0 | Far left IR sensor |
| A1 | Left IR sensor |
| A2 | Center IR sensor |
| A3 | Right IR sensor |
| A4 | Far right IR sensor |
| D7 | Left ultrasonic trigger |
| D8 | Left ultrasonic echo |
| D12 | Right ultrasonic trigger |
| D13 | Right ultrasonic echo |
| D9 | L298N IN1 (right motor) |
| D10 | L298N IN2 (right motor) |
| D11 | L298N ENA (right motor speed) |
| D5 | L298N IN3 (left motor) |
| D6 | L298N IN4 (left motor) |
| D3 | L298N ENB (left motor speed) |

## How the control works

**Line position.** Each IR sensor gives a value from 0 to 1023. A black line gives a low value. I flip the values so that black is high. Then I take a weighted average. The sensors have weights of -2000, -1000, 0, 1000 and 2000 from left to right. The result is the line position. 0 means the line is in the middle. A negative number means the line is to the left. A positive number means it is to the right.

**PID.** The position is the error. The controller works out a correction from three parts:

- P: the error times kp. The bigger the error, the bigger the turn.
- I: the sum of past errors times ki.
- D: the change in error since the last loop times kd. This slows the turn down when the car is already moving back to the line, so it wobbles less.

The gains are kp = 25, ki = 0 and kd = 15. Because ki is 0, the I part does nothing. So in practice the car uses PD control, not full PID.

The correction is divided by 100 and limited to the range -255 to 255. Then it is added to the left motor speed and taken away from the right motor speed. The base speed is 180. Each motor speed is kept between 100 and 255.

**Tunnel.** In the tunnel the error is the right distance minus the left distance, in cm. Each distance is capped at 30 cm first. The error is multiplied by 100 and goes through the same PID function. The base speed in the tunnel is 150.

## How to upload and run it

1. Install the Arduino IDE.
2. Open `robot_code/robot_code.ino`.
3. Connect the Arduino Nano with a USB cable.
4. In the Tools menu, choose the board "Arduino Nano" and the right port.
5. Click Upload.
6. Put the car on the track with the line under the centre sensor.
7. To see debug messages, open the Serial Monitor at 9600 baud.

You may need to change the IR threshold (500 in `isLineDetected`) and the speeds for your own track and lighting.

## Changes after the course project

After the course, I fixed some bugs. Each fix has its own commit.

1. **Tunnel steering.** The tunnel code turned the wrong way. When the car was close to the left wall, it turned more to the left. I swapped the signs so it now turns away from the wall. I also fixed the comment that described it the wrong way.
2. **Overflow.** On the Arduino Nano an `int` can only hold numbers up to 32767. The PID correction could be bigger than this, so the result could be wrong and the car could turn the wrong way. Now the PID function divides by 100 and limits the result to -255 to 255 before it turns it into an `int`. In the tunnel, each distance is capped at 30 cm. This stops a missing echo (which returns 999) from making a very large error.
3. **Search timer.** The 3 second timer for finding the line again only started once. After the first tunnel it was never reset. So after a second tunnel the car could stop straight away. Now the timer starts every time the car leaves the tunnel.
4. **Slow loop.** The code read both ultrasonic sensors on every loop, even when the line was in view. Each reading can take up to 30 ms, which made line following slow to react. Now the ultrasonic sensors are only read when the line has been lost for more than 300 ms.

I also tidied up some comments.

**Testing:** I have checked that the code compiles for the Arduino Nano. I have not tested these fixes on the car yet. We never tested the tunnel part on the car, either before or after these changes.

## What I would improve

- Test the tunnel mode and the new fixes on the real car.
- Try a small ki value to see if full PID helps on long curves.
- Add a calibration step for the IR sensors instead of a fixed threshold of 500.
- Make the car search for the line by turning, not only by driving forward, and not stop forever if it does not find it.
