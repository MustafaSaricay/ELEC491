from gpiozero import AngularServo
from time import sleep

# Standard servo: 0.5-2.5 ms over 180 deg, 1.5 ms = centre. +angle = left.
servo = AngularServo(18, min_angle=-15, max_angle=15,
                     min_pulse_width=0.0005, max_pulse_width=0.0025)

for deg in list(range(0, 16)) + list(range(15, -16, -1)) + list(range(-15, 1)):
    servo.angle = deg
    sleep(0.03)

sleep(0.3)
servo.detach()         # stop pulses (servo goes limp)
