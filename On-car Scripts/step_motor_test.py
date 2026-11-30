from gpiozero import DigitalOutputDevice
from time import sleep

step = DigitalOutputDevice(17)
direction = DigitalOutputDevice(27)
enable = DigitalOutputDevice(22)

STEPS_PER_REV = 1600   # 200 x 8 microsteps
DELAY = 0.0005         # smaller = faster

enable.off()           # LOW = driver enabled

for d in (1, 0):       # one turn forward, one turn back
    direction.value = d
    for _ in range(STEPS_PER_REV):
        step.on();  sleep(DELAY)
        step.off(); sleep(DELAY)
    sleep(0.5)

enable.on()            # disable the driver (motor turns freely)