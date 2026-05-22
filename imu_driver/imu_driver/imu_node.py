import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, MagneticField, FluidPressure
from std_msgs.msg import Header
from smbus2 import SMBus
import math
import board
import adafruit_bmp280

I2C_BUS = 1

ADXL345_ADDR = 0x53
ITG3205_ADDR = 0x68
VCM5883L_ADDR = 0x0C
BMP280_ADDR = 0x77

G_TO_MS2 = 9.80665
DEG_TO_RAD = math.pi / 180.0
UT_TO_T = 1e-6


class ImuDriver(Node):
    def __init__(self):
        super().__init__('imu_driver')

        self.bus = SMBus(I2C_BUS)

        # BMP280 (uses CircuitPython)
        i2c = board.I2C()
        self.bmp280 = adafruit_bmp280.Adafruit_BMP280_I2C(i2c, address=BMP280_ADDR)
        self.bmp280.sea_level_pressure = 1013.25

        self.accel_pub = self.create_publisher(Imu, '/imu/accel', 10)
        self.gyro_pub = self.create_publisher(Imu, '/imu/gyro', 10)
        self.mag_pub = self.create_publisher(MagneticField, '/imu/mag', 10)
        self.pressure_pub = self.create_publisher(FluidPressure, '/imu/pressure', 10)

        self.timer = self.create_timer(0.01, self.update)  # 100 Hz

        self.init_sensors()
        self.get_logger().info('IMU driver started at 100 Hz')

    def init_sensors(self):
        # ADXL345
        self.bus.write_byte_data(ADXL345_ADDR, 0x2D, 0x08)

        # ITG3205
        self.bus.write_byte_data(ITG3205_ADDR, 0x3E, 0x00)

    def read_word(self, addr, reg):
        hi = self.bus.read_byte_data(addr, reg)
        lo = self.bus.read_byte_data(addr, reg + 1)
        val = (hi << 8) | lo
        return val - 65536 if val & 0x8000 else val

    def update(self):
        now = self.get_clock().now().to_msg()

        # --- Accelerometer ---
        ax = self.read_word(ADXL345_ADDR, 0x32) * 0.0039 * G_TO_MS2
        ay = self.read_word(ADXL345_ADDR, 0x34) * 0.0039 * G_TO_MS2
        az = self.read_word(ADXL345_ADDR, 0x36) * 0.0039 * G_TO_MS2

        accel_msg = Imu()
        accel_msg.header = Header(stamp=now, frame_id='imu_link')
        accel_msg.linear_acceleration.x = ax
        accel_msg.linear_acceleration.y = ay
        accel_msg.linear_acceleration.z = az
        self.accel_pub.publish(accel_msg)

        # --- Gyroscope ---
        gx = self.read_word(ITG3205_ADDR, 0x1D) * DEG_TO_RAD / 14.375
        gy = self.read_word(ITG3205_ADDR, 0x1F) * DEG_TO_RAD / 14.375
        gz = self.read_word(ITG3205_ADDR, 0x21) * DEG_TO_RAD / 14.375

        gyro_msg = Imu()
        gyro_msg.header = Header(stamp=now, frame_id='imu_link')
        gyro_msg.angular_velocity.x = gx
        gyro_msg.angular_velocity.y = gy
        gyro_msg.angular_velocity.z = gz
        self.gyro_pub.publish(gyro_msg)

        # --- Magnetometer ---
        mx = self.read_word(VCM5883L_ADDR, 0x03) * UT_TO_T
        my = self.read_word(VCM5883L_ADDR, 0x05) * UT_TO_T
        mz = self.read_word(VCM5883L_ADDR, 0x07) * UT_TO_T

        mag_msg = MagneticField()
        mag_msg.header = Header(stamp=now, frame_id='imu_link')
        mag_msg.magnetic_field.x = mx
        mag_msg.magnetic_field.y = my
        mag_msg.magnetic_field.z = mz
        self.mag_pub.publish(mag_msg)

        # --- Pressure ---
        pressure_msg = FluidPressure()
        pressure_msg.header = Header(stamp=now, frame_id='imu_link')
        pressure_msg.fluid_pressure = self.bmp280.pressure * 100.0  # hPa → Pa
        self.pressure_pub.publish(pressure_msg)


def main():
    rclpy.init()
    node = ImuDriver()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
