import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


class ArmTrajectoryPublisher(Node):

    def __init__(self):
        super().__init__('arm_trajectory_publisher')
        self.pub = self.create_publisher(
            JointTrajectory, '/arm_controller/joint_trajectory', 10
        )
        self.joint_names = ['joint1', 'joint2', 'joint3', 'joint4']
        self.step = 0
        self.timer = self.create_timer(2.0, self.timer_callback)

    def timer_callback(self):
        msg = JointTrajectory()
        msg.joint_names = self.joint_names

        target = 0.5 if (self.step % 2 == 0) else 0.0
        point = JointTrajectoryPoint()
        point.positions = [target, 0.4, -0.3, 0.0]
        point.time_from_start.sec = 1
        point.time_from_start.nanosec = 500_000_000
        msg.points = [point]

        self.pub.publish(msg)
        self.get_logger().info(f'Published positions: {point.positions}')
        self.step += 1


def main(args=None):
    rclpy.init(args=args)
    node = ArmTrajectoryPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()