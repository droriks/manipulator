# NOTE: the hall effect sensor is no longer used on the robot. GPIO 23 is now the moisture
# sensor power pin (see moisture_test.py and the leak node).
from gpiozero import DigitalInputDevice
from signal import pause

sensor = DigitalInputDevice(23, pull_up=True)

sensor.when_activated = lambda: print("magnet detected")
sensor.when_deactivated = lambda: print("magnet removed")

pause()  # keep the script alive; gpiozero fires callbacks in the background