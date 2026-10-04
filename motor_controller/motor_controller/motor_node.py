import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import serial
import time


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def apply_deadband(v, db):
    return 0.0 if abs(v) < db else v


class MotorNode(Node):
    def __init__(self):
        super().__init__('motor_node')

        try:
            self.ser = serial.Serial('/dev/ttyACM0', 115200, timeout=1)
            self.get_logger().info("Serial connected to /dev/ttyACM0")
        except serial.SerialException as e:
            self.get_logger().error(f"Failed to open serial port: {e}")
            raise

        self.sub = self.create_subscription(
            Twist,
            'cmd_vel',
            self.cmd_vel_callback,
            10
        )

        self.timeout = 0.5
        self.last_cmd_time = time.time()
        self.timed_out = False
        self.timer = self.create_timer(0.05, self.check_timeout)

        self.max_pwm = 255
        self.max_linear = 0.5
        self.max_angular = 1.0
        self.deadband_linear = 0.02
        self.deadband_angular = 0.05

    def send_motor_cmd(self, left_pwm, right_pwm):
        left_pwm = int(clamp(left_pwm, -self.max_pwm, self.max_pwm))
        right_pwm = int(clamp(right_pwm, -self.max_pwm, self.max_pwm))
        serial_str = f"L:{left_pwm},R:{right_pwm}\n"
        self.ser.write(serial_str.encode())
        self.ser.flush()

    def cmd_vel_callback(self, msg):
        linear = apply_deadband(msg.linear.x, self.deadband_linear)
        angular = apply_deadband(msg.angular.z, self.deadband_angular)

        lin_pwm = clamp(linear / self.max_linear, -1.0, 1.0) * self.max_pwm
        ang_pwm = clamp(angular / self.max_angular, -1.0, 1.0) * self.max_pwm

        left_pwm = lin_pwm - ang_pwm
        right_pwm = lin_pwm + ang_pwm

        try:
            self.send_motor_cmd(left_pwm, right_pwm)
            self.last_cmd_time = time.time()
            self.timed_out = False
        except serial.SerialException as e:
            self.get_logger().error(f"Serial write error: {e}")

    def check_timeout(self):
        if time.time() - self.last_cmd_time > self.timeout:
            if not self.timed_out:
                try:
                    self.send_motor_cmd(0, 0)
                except serial.SerialException:
                    pass
                self.timed_out = True

    def destroy_node(self):
        try:
            self.send_motor_cmd(0, 0)
        except:
            pass
        try:
            self.ser.close()
        except:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = MotorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
