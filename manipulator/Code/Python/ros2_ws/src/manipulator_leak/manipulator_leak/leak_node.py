import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool
from gpiozero import DigitalInputDevice, DigitalOutputDevice


class LeakNode(Node):
    """Polls the moisture sensor and publishes a latched `leak` flag.

    To limit probe corrosion the sensor is only powered for `pulse_ms` once every
    `check_period` seconds. Once a wet reading is seen, `leak` stays True until the
    node is restarted. The flag is republished every `publish_period` seconds so
    subscribers (and their watchdogs) always see it.
    """

    def __init__(self):
        super().__init__('leak_node')

        self.declare_parameter('power_pin', 'BOARD16')   # physical 16 = BCM 23
        self.declare_parameter('do_pin', 'BOARD18')      # physical 18 = BCM 24
        self.declare_parameter('wet_is_low', True)
        self.declare_parameter('pulse_ms', 50.0)         # how long the sensor is powered
        self.declare_parameter('check_period', 1.0)      # seconds between pulses
        self.declare_parameter('publish_period', 0.5)    # seconds between publishes

        wet_is_low = self.get_parameter('wet_is_low').value
        self.pulse_s = self.get_parameter('pulse_ms').value / 1000.0

        self.power = DigitalOutputDevice(
            self.get_parameter('power_pin').value, initial_value=False)
        # The board drives DO itself, so no internal pull resistor.
        self.sensor = DigitalInputDevice(
            self.get_parameter('do_pin').value,
            pull_up=None, active_state=not wet_is_low)

        self.leak = False
        self.pub = self.create_publisher(Bool, 'leak', 10)
        self.create_timer(self.get_parameter('check_period').value, self.check)
        self.create_timer(self.get_parameter('publish_period').value, self.publish)

        self.get_logger().info('Leak node started')

    def check(self):
        """Power the sensor briefly, read it, and power it back off."""
        if self.leak:
            return  # latched; no reason to keep powering the probe
        self.power.on()
        time.sleep(self.pulse_s)
        wet = self.sensor.is_active
        self.power.off()
        if wet:
            self.leak = True
            self.get_logger().error('LEAK DETECTED: moisture sensor reads wet')
            self.publish()  # tell subscribers immediately

    def publish(self):
        self.pub.publish(Bool(data=self.leak))

    def destroy_node(self):
        self.power.off()
        self.sensor.close()
        self.power.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = LeakNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
