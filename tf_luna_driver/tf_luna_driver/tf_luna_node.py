import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32
import serial
import struct

class TFLunaNode(Node):
    def __init__(self):
        super().__init__('tf_luna_node')
        self.publisher_ = self.create_publisher(Float32, 'tf_luna_distance', 10)
        self.timer = self.create_timer(0.01, self.timer_callback)  # 10 Hz

        self.ser = serial.Serial('/dev/ttyUSB0', 115200, timeout=1)
        #self.get_logger().info("TF-Luna node started on /dev/ttyUSB0")

    def timer_callback(self):
        # Read one frame of 9 bytes
        data = self.ser.read(9)
        if len(data) < 9:
            return

        # Check header
        if data[0] == 0x59 and data[1] == 0x59:
            distance = data[2] + (data[3] << 8)
            # Optional: convert to meters
            distance_m = distance / 100.0
            msg = Float32()
            msg.data = distance_m
            self.publisher_.publish(msg)
            #self.get_logger().info(f"Distance: {distance_m:.2f} m")

def main(args=None):
    rclpy.init(args=args)
    node = TFLunaNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.ser.close()
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
