import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import serial
import time

class MotorNode(Node):
    def __init__(self):
        super().__init__('motor_node')

        # --- Serial setup ---
        try:
            self.ser = serial.Serial('/dev/ttyACM0', 115200, timeout=1)
            self.get_logger().info("Serial connected to /dev/ttyACM0")
        except serial.SerialException as e:
            self.get_logger().error(f"Failed to open serial port: {e}")
            raise

        # --- Subscriber ---
        self.sub = self.create_subscription(
            Twist,
            'cmd_vel',
            self.cmd_vel_callback,
            10
        )

        # --- Timeout safety ---
        self.last_cmd_time = time.time()
        self.timeout = 0.5  # seconds
        self.timer = self.create_timer(0.05, self.check_timeout)

        # --- Max speed scaling ---
        self.max_pwm = 255  # Arduino PWM max

    def cmd_vel_callback(self, msg):
        """Convert Twist msg to left/right motor PWM values and send over serial."""
        linear = msg.linear.x
        angular = msg.angular.z

        # Differential drive mixing
        left_speed  = linear - angular
        right_speed = linear + angular

        # Scale to PWM range
        left_pwm  = int(max(min(left_speed  * self.max_pwm, self.max_pwm), -self.max_pwm))
        right_pwm = int(max(min(right_speed * self.max_pwm, self.max_pwm), -self.max_pwm))

        # Format string: L:<value>,R:<value>\n
        serial_str = f"L:{left_pwm},R:{right_pwm}\n"
        try:
            self.ser.write(serial_str.encode())
            self.ser.flush()
        except serial.SerialException as e:
            self.get_logger().error(f"Serial write error: {e}")

        self.last_cmd_time = time.time()  # update last command timestamp

    def check_timeout(self):
        """Stop motors if no command received recently."""
        if time.time() - self.last_cmd_time > self.timeout:
            try:
                self.ser.write("L:0,R:0\n".encode())
                self.ser.flush()
            except serial.SerialException:
                pass  # ignore if serial fails during timeout

def main(args=None):
    rclpy.init(args=args)
    node = MotorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Ensure motors stop on shutdown
        try:
            node.ser.write("L:0,R:0\n".encode())
            node.ser.flush()
        except:
            pass
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

