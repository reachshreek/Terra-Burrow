"""MicroPython: two MG90S positional servos on Pico GP8 and GP9.

Wiring:
  Servo 1 signal (orange/yellow) -> GP8 (physical pin 11)
  Servo 2 signal (orange/yellow) -> GP9 (physical pin 12)
  Both red wires -> external regulated 5 V supply positive
  Both brown/black wires -> supply ground
  Pico GND (e.g. physical pin 13) -> the same supply ground
Power the Pico via USB. Do not power the servos from its 3V3 pin.
Start with the ear linkages disconnected. Ctrl+C stops the PWM.
"""

from machine import Pin, PWM
from time import sleep

# Conservative initial travel; actual angles vary between servos.
LOW_US = 1250
CENTER_US = 1500
HIGH_US = 1750
HOLD_SECONDS = 1

left = PWM(Pin(8), freq=50, duty_ns=0)
right = PWM(Pin(9), freq=50, duty_ns=0)


def move(servo, pulse_us):
    servo.duty_ns(pulse_us * 1000)


try:
    print("Centering both servos. Keep the shafts clear.")
    move(left, CENTER_US)
    move(right, CENTER_US)
    sleep(2)

    while True:
        for name, servo in (("GP8", left), ("GP9", right)):
            print("Moving", name)
            for pulse in (LOW_US, CENTER_US, HIGH_US, CENTER_US):
                move(servo, pulse)
                sleep(HOLD_SECONDS)

        print("Moving both in opposite directions")
        for a, b in ((LOW_US, HIGH_US), (HIGH_US, LOW_US),
                     (CENTER_US, CENTER_US)):
            move(left, a)
            move(right, b)
            sleep(HOLD_SECONDS)
except KeyboardInterrupt:
    print("Stopped.")
finally:
    left.deinit()
    right.deinit()
    print("PWM off. Switch off servo power when finished.")
