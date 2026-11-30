from gpiozero import AngularServo
from time import sleep

ANGLE = 15             # sweep limit in degrees (each side)

# Standard servo: 0.5-2.5 ms over 180 deg, 1.5 ms = centre. +angle = left.
servo = AngularServo(18, min_angle=-10, max_angle=10,
                     min_pulse_width=0.0005, max_pulse_width=0.0025)

servo.angle = 0        # start from zero (centre)
sleep(1)

for deg in list(range(0, ANGLE + 1)) + list(range(ANGLE, -ANGLE - 1, -1)) + list(range(-ANGLE, 1)):
    servo.angle = deg
    sleep(0.03)

servo.angle = 0        # end at zero (centre)
sleep(1)
servo.detach()         # stop pulses (servo goes limp)
