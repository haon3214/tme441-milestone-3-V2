TME 441 – Milestone 3: Object Manipulation

Team 1: Noah Humphrey, Sarah Lord, Nick French

Arduino code for a robot that drives to a 3 inch cardboard cube, grabs it with a worm-gear claw, lifts it (the cube flips as it comes up), carries it 20 cm, and sets it down.

Files
tme441-milestone-3-V2.ino – main sketch: run sequence, claw, lift and ultrasonic functions
driving.ino – straight driving and turning with PID and encoders (from earlier milestones)
motor_control.h – course-provided motor and PID library

Keep all three in a folder named tme441-milestone-3-V2.

Libraries

Stepper.h, Servo.h, and Encoder.h (Paul Stoffregen)

How it runs

The sequence runs once when the board starts. Press reset to run it again.

Measure the distance to the block and drive to it
Lower the arm and close the claw
Lift the block with the servo
Drive 20 cm
Open the claw and lower the arm
Settings
restAngle = 125 – servo angle with the arm down
liftAngle = 35 – servo angle with the arm up
rotations = 2.35 – stepper turns to open or close the claw (negative closes)