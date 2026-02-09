import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, Bool
import serial
import struct


class IMUHardwareInterface(Node):
    def __init__(self):
        super().__init__("imu_hw_interface")

        # Configuración del puerto serie
        self.port = "/dev/imu_usb"  # Ajusta el puerto si es necesario
        self.baudrate = 9600  # Ajusta según sea necesario
        self.ser = serial.Serial(self.port, self.baudrate, timeout=1)

        # Variables para procesar datos
        self.key = 0
        self.buff = {}
        self.angle_degree = [0.0, 0.0, 0.0]

        # Publicador
        self.publisher_ = self.create_publisher(Float32, "imu_sensor/orientation", 10)
        self.subscriber_ = self.create_subscription(
            Bool, "imu_sensor/calibration", self.calibration_cb, 10
        )
        # Temporizador para publicar a 10 Hz
        self.timer = self.create_timer(0.1, self.publish_orientation)
        try:
            buff_count = self.ser.in_waiting
        except Exception as e:
            self.get_logger().error(f"Error: {e}")
            self.get_logger().error("IMU desconectado")
            self.destroy_node()
            return
        self.initial_pos = None
        self.index = 0
        self.get_logger().info("IMU Initialized successfully")
        

    def hex_to_short(self, raw_data):
        return list(struct.unpack("hhhh", bytearray(raw_data)))

    def check_sum(self, list_data, check_data):
        return sum(list_data) & 0xFF == check_data

    def handle_serial_data(self, raw_data):
        """Procesa los datos recibidos del IMU y extrae el ángulo."""
        angle_flag = False
        self.buff[self.key] = raw_data

        self.key += 1
        if self.buff[0] != 0x55:
            self.key = 0
            return angle_flag

        if self.key < 11:
            return angle_flag

        data_buff = list(self.buff.values())
        if self.buff[1] == 0x53:
            if self.check_sum(data_buff[0:10], data_buff[10]):
                self.angle_degree = [
                    self.hex_to_short(data_buff[2:10])[i] / 32768.0 * 180
                    for i in range(0, 3)
                ]
                angle_flag = True
            else:
                self.get_logger().error("0x53 Checksum fallido")

        self.buff = {}
        self.key = 0
        return angle_flag

    def calibration_cb(self, msg):
        try:
            buff_count = self.ser.in_waiting
        except Exception as e:
            self.get_logger().error(f"Error: {e}")
            self.get_logger().error("IMU desconectado")
            self.destroy_node()
            return

        if buff_count > 0:
            buff_data = self.ser.read(buff_count)
            for i in range(0, buff_count):
                tag = self.handle_serial_data(buff_data[i])
                if tag:
                    if msg.data:
                        self.initial_pos = self.angle_degree[2]

    def publish_orientation(self):
        try:
            buff_count = self.ser.in_waiting

            
        except Exception as e:
            self.get_logger().error(f"Error: {e}")
            self.get_logger().error("IMU desconectado")
            self.destroy_node()
            return

        if buff_count > 0:
            buff_data = self.ser.read(buff_count)
            for i in range(0, buff_count):
                tag = self.handle_serial_data(buff_data[i])
                if tag:
                    if self.index == 0:
                        self.initial_pos = self.angle_degree[2]
                        self.index += 1
                    else:
                        msg = Float32()
                        msg.data = (
                            self.angle_degree[2] - self.initial_pos
                        )  # Publicar solo el ángulo Z
                        self.publisher_.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    imu_hardware_interface = IMUHardwareInterface()
    rclpy.spin(imu_hardware_interface)
    imu_hardware_interface.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
