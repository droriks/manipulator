import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool
from manipulator_interfaces.msg import JointAngles, HomingStatus
from adafruit_pca9685 import PCA9685
import board
import busio
    
class ServoNode(Node):
    def __init__(self):
        super().__init__('servo_node')

        # --- PCA9685 setup ---
        i2c = busio.I2C(board.SCL, board.SDA)
        self.pca = PCA9685(i2c)
        self.pca.frequency = 50

        # --- Servo channels on PCA9685 ---
        self.channels = [1, 4, 7, 2]  # leg1, leg2, leg3, leg4

        # --- PWM pulse range in microseconds ---
        self.min_pulse = 500
        self.max_pulse = 2500

        # --- State ---
        self.homed = False
        # Offsets received from homing node — applied to every IK command
        # so the IK's reference frame matches the physical home position
        self.offsets = [0.0, 0.0, 0.0]

        # Leak handling: once tripped, PWM is cut and commands are ignored for good.
        # The leak node publishes continuously, so silence from it also trips this.
        self.leak_detected = False
        self.leak_timeout = 3.0         # s without a leak message, once one has arrived
        self.leak_startup_grace = 10.0  # s to wait for the first leak message
        self.last_leak_msg = None       # time of last leak message (None = none yet)
        self.start_time = self.get_clock().now()

        # --- Subscribers ---

        # Homing status: fired once when homing completes
        # Contains homed=True and the three offsets
        self.homing_sub = self.create_subscription(
            HomingStatus,
            'homing_status',
            self.homing_status_callback,
            10
        )

        # IK joint angles: only acted on after homing is complete
        self.joint_sub = self.create_subscription(
            JointAngles,
            'joint_angles',
            self.joint_callback,
            10
        )

        # Leak flag from leak_node
        self.leak_sub = self.create_subscription(
            Bool,
            'leak',
            self.leak_callback,
            10
        )
        self.create_timer(0.5, self.leak_watchdog)

        self.get_logger().info('Servo Node Started — waiting for homing')

    def homing_status_callback(self, msg):
        """Called once when homing node finishes. Store offsets and go live."""
        if msg.homed:
            self.homed = True
            self.offsets = [msg.offset1, msg.offset2, msg.offset3]
            self.get_logger().info(
                f'Homing received. Offsets: '
                f'leg1={self.offsets[0]:.1f} '
                f'leg2={self.offsets[1]:.1f} '
                f'leg3={self.offsets[2]:.1f}'
            )
            self.get_logger().info('Ready for IK commands')

    def leak_callback(self, msg):
        self.last_leak_msg = self.get_clock().now()
        if msg.data:
            self.trip('leak reported by leak_node')

    def leak_watchdog(self):
        """Treat a dead leak node as a leak (fail safe)."""
        if self.leak_detected:
            return
        now = self.get_clock().now()
        if self.last_leak_msg is None:
            silent = (now - self.start_time).nanoseconds / 1e9
            limit = self.leak_startup_grace
        else:
            silent = (now - self.last_leak_msg).nanoseconds / 1e9
            limit = self.leak_timeout
        if silent > limit:
            self.trip(f'no message from leak_node for {silent:.1f} s')

    def trip(self, reason):
        """Cut the PWM on every servo channel and ignore all further commands."""
        if self.leak_detected:
            return
        self.leak_detected = True
        for ch in self.channels:
            self.pca.channels[ch].duty_cycle = 0
        self.get_logger().error(
            f'STOPPED: {reason}. Servo PWM cut; ignoring commands until restart.')

    def joint_callback(self, msg):
        """Called for every IK command. Apply offsets before commanding servos."""
        if self.leak_detected:
            return
        if not self.homed:
            self.get_logger().warn('Not homed yet — ignoring IK command')
            return

        # Subtract offset so IK angles map correctly to physical positions
        self.set_servo_angle(self.channels[0], self.offsets[0] - msg.alpha1)
        self.set_servo_angle(self.channels[1], self.offsets[1] - msg.alpha2)
        self.set_servo_angle(self.channels[2], self.offsets[2] - msg.alpha3)
        self.set_servo_angle(self.channels[3], msg.roll)

    def set_servo_angle(self, channel, angle):
        """Convert angle in degrees to PWM and send to servo."""
        pulse_us = self.min_pulse + (angle) / 180 * (self.max_pulse - self.min_pulse)
        duty_cycle = int(pulse_us / 20000 * 65535)
        self.pca.channels[channel].duty_cycle = duty_cycle


def main(args=None):
    rclpy.init(args=args)
    servo_node = ServoNode()
    rclpy.spin(servo_node)
    servo_node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()