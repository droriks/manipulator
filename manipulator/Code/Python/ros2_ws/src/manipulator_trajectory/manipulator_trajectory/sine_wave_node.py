import rclpy
from rclpy.node import Node
from manipulator_interfaces.msg import Pose, HomingStatus
import math
import time


def uneven_sin(phase, fast_fraction):
    """sin(phase), but with the rising stroke (-1 to +1) taking fast_fraction of the period and
    the falling stroke the rest. 0.5 is a plain sine."""
    s = (phase / (2 * math.pi) + 0.25) % 1.0   # 0 at the bottom of the stroke
    if s < fast_fraction:
        stroke = s / fast_fraction
    else:
        stroke = 1 + (s - fast_fraction) / (1 - fast_fraction)
    return -math.cos(math.pi * stroke)


class SineWaveMotion(Node):
    def __init__(self):
        super().__init__('sine_wave_node')

        #parameters
        self.declare_parameter('height_center', 107.5)
        self.declare_parameter('height_amplitude', 0.0)
        self.declare_parameter('height_offset', 0.0)   #meaning time offset -- for out of phase motions
        self.declare_parameter('psi_center', 0.0)
        self.declare_parameter('psi_amplitude', 0.0)
        self.declare_parameter('psi_offset', 0.0)
        self.declare_parameter('theta_center', 0.0)
        self.declare_parameter('theta_amplitude', 0.0)
        self.declare_parameter('theta_offset', 0.0)
        self.declare_parameter('roll_center', 90.0)
        self.declare_parameter('roll_amplitude', 0.0)
        self.declare_parameter('roll_offset', 0.0)
        self.declare_parameter('period', 2.0)
        self.declare_parameter('fast_fraction', 0.5)   # share of the period spent on the rising stroke
        self.declare_parameter('publish_rate', .009)

        #read parameter values into local variables
        self.height_center = self.get_parameter('height_center').value
        self.height_amplitude = self.get_parameter('height_amplitude').value
        self.height_offset = self.get_parameter('height_offset').value
        self.psi_center = self.get_parameter('psi_center').value
        self.psi_amplitude = self.get_parameter('psi_amplitude').value
        self.psi_offset = self.get_parameter('psi_offset').value
        self.theta_center = self.get_parameter('theta_center').value
        self.theta_amplitude = self.get_parameter('theta_amplitude').value
        self.theta_offset = self.get_parameter('theta_offset').value
        self.roll_center = self.get_parameter('roll_center').value
        self.roll_amplitude = self.get_parameter('roll_amplitude').value
        self.roll_offset = self.get_parameter('roll_offset').value
        self.period = self.get_parameter('period').value
        self.fast_fraction = self.get_parameter('fast_fraction').value
        if not 0.2 <= self.fast_fraction <= 0.8:
            raise ValueError(f'fast_fraction must be 0.2 to 0.8, got {self.fast_fraction}')
        self.publish_rate = self.get_parameter('publish_rate').value

        #subscriber for starting
        self.homed = False
        self.homing_sub = self.create_subscription(
            HomingStatus,
            'homing_status',
            self.homing_callback,
            10
        )


        #publisher
        self.pose_pub = self.create_publisher(Pose, 'target_pose', 10)

        #time start record
        self.start_time = time.time()

        #start timer
        self.timer = self.create_timer(self.publish_rate, self.timer_callback)

        self.get_logger().info(
            f'Sine wave node start: period={self.period}s, fast_fraction={self.fast_fraction}, '
            f'height = {self.height_center} +- {self.height_amplitude}, '
            f'psi = {self.psi_center} +- {self.psi_amplitude}, '
            f'theta = {self.theta_center} +- {self.theta_amplitude}'
            f'roll = {self.roll_center} +- {self.roll_amplitude}'
        )

    def homing_callback(self, msg):
        if msg.homed and not self.homed:
            self.start_time = time.time()
        self.homed = msg.homed

    def timer_callback(self):
        if not self.homed:
            return
    
        elapsed_time = time.time() - self.start_time
        phase = 2 * math.pi * elapsed_time / self.period

        height = self.height_center + self.height_amplitude * uneven_sin(phase + self.height_offset, self.fast_fraction)
        psi = self.psi_center + self.psi_amplitude * uneven_sin(phase + self.psi_offset, self.fast_fraction)
        theta = self.theta_center + self.theta_amplitude * uneven_sin(phase + self.theta_offset, self.fast_fraction)
        roll = self.roll_center + self.roll_amplitude * uneven_sin(phase + self.roll_offset, self.fast_fraction)

        msg = Pose()
        msg.height = height
        msg.psi = psi
        msg.theta = theta
        msg.roll = roll
        self.pose_pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    sine_wave_node = SineWaveMotion()
    rclpy.spin(sine_wave_node)
    sine_wave_node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()