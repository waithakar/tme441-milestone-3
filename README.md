# Team 2 🤖

Course: TME 441 | Milestone 3: Object manipulation

## Who we are

- Isaac Waithaka
- Nestor Castro
- Markus Medina


## What we built

Our robot can pick up and move a 3-inch cardboard cube. A stepper motor uses a string and spool to lower and raise the lift, a servo opens and closes the gripper, and the ultrasonic sensor tells the robot when the cube is close enough to grab. We also use a switch to determine the required lift height and to actuate the servo to close the arms. 

We also added a regulated 5V supply on the breadboard so the motors don't fry the Arduino.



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

**Power notes:**
- The stepper and servo run off the breadboard 5V supply, not the Arduino's 5V pin. This is because they pull too much current for the Arduino to handle itself.
- The ultrasonic sensor however is the exception. It's fine on the Arduino's 5V power supply.

## Building and testing it

### 1. Regulated 5V supply
Build the circuit iaw with each datasheet. Check it with a multimeter and make sure it reads a stable 5V before connecting anything else.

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
## Mechanical Design and Calculations

The structural analysis, stepper motor torque calculations, and servo gripping force calculations are documented in [Mechanical Calculations](MECHANICAL_CALCULATIONS.md).

## Datasheets and links used

- [28BYJ-48 stepper datasheet](https://www.mouser.com/datasheet/2/758/stepd-01-data-sheet-1143075.pdf)
- [HC-SR04 datasheet](https://cdn.sparkfun.com/datasheets/Sensors/Proximity/HCSR04.pdf)
- [ULN2003 stepper driver board](https://www.amazon.com/ELEGOO-28BYJ-48-ULN2003-Stepper-Arduino/dp/B01CP18J4A)
- [5g hobby servo](https://www.amazon.com/Smraza-Helicopter-Airplane-Control-Arduino/dp/B07L2SF3R4)

