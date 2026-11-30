from machine import Pin, PWM

pwm = PWM(Pin(16))
pwm.deinit()

pwm = PWM(Pin(16), freq=50, duty_u16=32768)
print("50 Hz square wave, 50% duty cycle")
