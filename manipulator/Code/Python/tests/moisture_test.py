"""Test the soil/water moisture sensor's digital output (DO).

Wiring (physical header pin numbers):
    GND -> any ground pin
    VCC -> physical pin 16 (BCM GPIO 23), driven high by this script to power the sensor
    DO  -> physical pin 18 (BCM GPIO 24)

The usual LM393 sensor board pulls DO LOW when it reads wet (above the threshold set with
the potentiometer) and leaves it HIGH when dry. If yours reads backwards, flip WET_IS_LOW.

Powered from a 3.3 V GPIO here rather than 5 V on the Arduino, so the threshold may sit a
little differently; retune the potentiometer if it does.
"""
from gpiozero import DigitalInputDevice, DigitalOutputDevice
from time import sleep, strftime

POWER_PIN = "BOARD16"  # physical pin 16 = BCM 23
DO_PIN = "BOARD18"     # physical pin 18 = BCM 24
WET_IS_LOW = True

power = DigitalOutputDevice(POWER_PIN, initial_value=False)
# The board drives DO itself, so no internal pull resistor.
sensor = DigitalInputDevice(DO_PIN, pull_up=None, active_state=not WET_IS_LOW)


def report(state):
    print(f"[{strftime('%H:%M:%S')}] {'WET' if state else 'dry'}")


try:
    power.on()
    sleep(0.5)  # let the comparator settle after power-up
    print("Sensor powered. Ctrl+C to quit.")
    last = sensor.is_active
    report(last)
    while True:
        state = sensor.is_active
        if state != last:
            report(state)
            last = state
        sleep(0.05)
except KeyboardInterrupt:
    pass
finally:
    power.off()  # unpowered probes corrode much more slowly
    sensor.close()
    power.close()
    print("Sensor powered off.")
