import math
import rclpy
from rclpy.node import Node
import serial
from trajectory_msgs.msg import JointTrajectory


def rad_to_clamped_deg(rad: float, min_deg: int = 0, max_deg: int = 180) -> int:
    deg = round(math.degrees(rad) + 90.0)
    return max(min_deg, min(max_deg, deg))


class ServoSerialBridge(Node):

    def __init__(self):
        super().__init__('servo_serial_bridge')
        self.declare_parameter('port', '/dev/ttyACM0')
        self.declare_parameter('baudrate', 115200)

        port = self.get_parameter('port').value
        baud = self.get_parameter('baudrate').value

        self.ser = serial.Serial(port, baud, timeout=1.0)
        self.sub = self.create_subscription(
            JointTrajectory,
            '/arm_controller/joint_trajectory',
            self.trajectory_callback,
            10,
        )
        self.get_logger().info(f'Connected to {port} at {baud} baud')

    def trajectory_callback(self, msg: JointTrajectory):
        if not msg.points:
            return
        positions = msg.points[0].positions
        angles_deg = [rad_to_clamped_deg(r) for r in positions[:4]]
        line = ','.join(str(a) for a in angles_deg) + '\n'
        self.ser.write(line.encode('utf-8'))
        self.get_logger().info(f'Sent serial command: {line.strip()}')

    def destroy_node(self):
        if hasattr(self, 'ser') and self.ser.is_open:
            self.ser.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ServoSerialBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()