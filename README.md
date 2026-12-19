Team 2 🤖
 
Course: TME 441 | Milestone 3: Object manipulation
 
## Who we are
 
- Isaac Waithaka
- Nestor Castro
- Markus Medina
 
## What we built
 
Our robot can pick up and move a 3-inch cardboard cube. A stepper motor uses a string and spool to lower and raise the lift, a servo opens and closes the gripper, and the ultrasonic sensor tells the robot when the cube is close enough to grab. We also use a switch to determine the required lift height and to actuate the servo to close the arms.
 
We also added a regulated 5V supply on the breadboard so the motors don't fry the Arduino.
 
## How it works
 
1. The robot drives toward the cube using the drive control from Milestone 1 (`motor_control.h`).
2. The ultrasonic sensor watches the distance to the object in front of the robot. When the cube is close enough, the robot stops.
3. The switch sets the required lift height and triggers the servo to close the gripper arms around the cube.
4. The stepper winds the string onto the spool to raise the lift, and the robot carries the cube to the drop-off spot.
5. The stepper unwinds to lower the lift, the servo opens the gripper, and the robot releases the cube.
 
## Hardware we used
 
| Part | What it does |
|---|---|
| L7805CV 5V linear regulator | Steps the battery voltage down to a steady 5V for the motors |
| 28BYJ-48 stepper motor + ULN2003 driver board | Spool |
| 5g hobby servo | Gripper |
| HC-SR04 ultrasonic sensor | Detects objects in front of the robot |
| Misc. capacitors | Smooth out the regulator's input and output |
 
## How we wired it up
 
| Thing | Arduino pin |
|---|---|
| Stepper IN1 | `[]` |
| Stepper IN2 | `[]` |
| Stepper IN3 | `[]` |
| Stepper IN4 | `[]` |
| Servo signal | `[]` |
| Ultrasonic TRIG | `[]` |
| Ultrasonic ECHO | `[]` |
 
**Pins already taken by the drive system (do not reuse):**
 
| Used for | Pins |
|---|---|
| Right motor (DIR A, DIR B, speed) | 12, 11, 10 |
| Left motor (DIR A, DIR B, speed) | 7, 8, 9 |
| Right encoder | 3, 20 |
| Left encoder | 21, 2 |
 
Pins 2, 3, 20 and 21 are the Mega's interrupt pins, which the encoders need. Pin 0 is also serial RX, so avoid it too.
 
**Power notes:**
- The stepper and servo run off the breadboard 5V supply, not the Arduino's 5V pin. This is because they pull too much current for the Arduino to handle itself.
- The ultrasonic sensor however is the exception. It's fine on the Arduino's 5V power supply.
- Tie the ground of the breadboard supply to the Arduino's GND. Without a common ground the signals have no reference and the stepper and servo will behave erratically.
- The L7805 needs its input at least about 2V above 5V (7V or more) and gets warm under load. If it is too hot to touch, check for a short or add a heat sink.
 
## Building and testing it
 
### 1. Regulated 5V supply
Build the circuit in accordance with each datasheet. Check it with a multimeter and make sure it reads a stable 5V before connecting anything else.
 
### 2. Stepper motor
1. Mount the driver board on the robot with nylon standoffs and M3 hardware (one peg is fine but we used 2).
2. Wire IN1 to IN4 to Arduino digital pins and power the driver from the new 5V supply.
3. Update the IN1 to IN4 pin numbers.
4. Uncomment `testStepperMotor();` in `main()`. The motor should spin forward and back by the set amount.
 
### 3. Servo
1. Wire the red wire (VCC) to the new 5V supply, not the Arduino's!
2. Connect the signal wire to a digital pin and update `PIN` in the sketch.
3. Uncomment `testServoMotor();`. It should sweep about 180°.
 
### 4. Ultrasonic sensor
1. Connect 5V to the Arduino's 5V, and TRIG and ECHO to two digital pins.
2. Update `TRIG` and `ECHO` in the sketch.
3. Put something in front of the robot and uncomment `testRangeSensor();`.
 
### 5. Full run
1. Re-comment the individual tests so only the full sequence runs.
2. Place the cube in front of the robot, power it on, and watch one full pick-and-place cycle.
3. If something misbehaves, go back to the single-part test for that part.
 
## Software notes
 
- **Use the polled drive library.** Milestone 3 must use the polled version of `motor_control.h`, where `updatePID()` does the math itself once every `PID_INT` ms. Do not use the Timer5 interrupt version from November: on the Mega the Servo library also runs on Timer5, and the two cannot share it.
- **Call `updatePID()` in a fast loop.** It only acts once every 20 ms. Long blocking code (stepper moves, delays) will starve it, so call it inside any long wait.
- **Call `resetPID()` before each new drive move**, so an old integral term or a long gap since the last update cannot kick the wheels.
- **Feedforward is on by default** (`USE_FEEDFORWARD = true`). Set it to `false` for plain PID, or set `USE_FEEDBACK = false` to check the motor model by itself.
 
## Troubleshooting
 
| Problem | Likely cause |
|---|---|
| Arduino resets when the servo or stepper moves | They are still powered from the Arduino's 5V pin, or the grounds are not shared |
| Servo jitters or does not move | Signal pin not updated in the sketch, or missing common ground |
| Stepper hums but does not turn | IN1 to IN4 wired in the wrong order |
| Ultrasonic always reads 0 or a huge number | TRIG and ECHO swapped, or no 5V on the sensor |
| Robot drives with a jerk at the start of a move | `resetPID()` not called before the move |
 
## Mechanical Design and Calculations
 
The structural analysis, stepper motor torque calculations, and servo gripping force calculations are documented in [Mechanical Calculations](MECHANICAL_CALCULATIONS.md).
 
## Datasheets and links used
 
- [28BYJ-48 stepper datasheet](https://www.mouser.com/datasheet/2/758/stepd-01-data-sheet-1143075.pdf)
- [HC-SR04 datasheet](https://cdn.sparkfun.com/datasheets/Sensors/Proximity/HCSR04.pdf)
- [ULN2003 stepper driver board](https://www.amazon.com/ELEGOO-28BYJ-48-ULN2003-Stepper-Arduino/dp/B01CP18J4A)
- [5g hobby servo](https://www.amazon.com/Smraza-Helicopter-Airplane-Control-Arduino/dp/B07L2SF3R4)
