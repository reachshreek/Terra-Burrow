from machine import Pin, PWM
from time import sleep

servo = PWM(Pin(16), freq=50, duty_ns=1_500_000)

def command(pulse_us):
    servo.duty_ns(pulse_us * 1000)

try:
    print("Starting in 5 seconds. Keep the shaft clear.")
    command(1500)
    sleep(5)

    print("Direction 1")
    command(2000)
    sleep(2)

    print("Stop")
    command(1500)
    sleep(2)

    print("Direction 2")
    command(1000)
    sleep(2)

finally:
    command(1500)
    print("Finished. Turn off servo power.")
