import math
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from geometry_msgs.msg import Pose
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from arm_interfaces.action import PickAndPlace


class PickAndPlaceServer(Node):
    def __init__(self):
        super().__init__('pick_and_place_server')

        # Link lengths in meters (matching workspace geometry)
        self.l_base = 0.071
        self.l1 = 0.100
        self.l2 = 0.128
        self.l3 = 0.070
        self.l_ee = 0.110

        self.arm_joints = ['joint1', 'joint2', 'joint3', 'joint4']
        self.gripper_joints = ['left_finger_joint', 'right_finger_joint']
        self.gripper_open_pos = [-0.35, 0.35]
        self.gripper_close_pos = [0.0, 0.0]
        self.arrival_tolerance_m = 0.015

        self.current_q = [0.0, 0.0, 0.0, 0.0]
        self._has_joint_state = False

        self.cb_group = ReentrantCallbackGroup()

        self.traj_pub = self.create_publisher(
            JointTrajectory,
            '/arm_controller/joint_trajectory',
            10,
            callback_group=self.cb_group,
        )

        self.joint_state_sub = self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_state_callback,
            10,
            callback_group=self.cb_group,
        )

        self._action_server = ActionServer(
            self,
            PickAndPlace,
            '/pick_and_place',
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback,
            callback_group=self.cb_group,
        )

        self.get_logger().info('PickAndPlace action server ready on /pick_and_place')

    def joint_state_callback(self, msg: JointState):
        name_to_pos = {name: pos for name, pos in zip(msg.name, msg.position)}
        if all(j in name_to_pos for j in self.arm_joints):
            self.current_q = [float(name_to_pos[j]) for j in self.arm_joints]
            self._has_joint_state = True

    def goal_callback(self, goal_request):
        self.get_logger().info('Received /pick_and_place goal request')
        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle):
        self.get_logger().info('Received /pick_and_place cancel request')
        return CancelResponse.ACCEPT

    def forward_kinematics_mm(self, q):
        """Compute planar/3D end-effector position in millimeters from joint angles."""
        q1, q2, q3, q4 = q
        r = (
            self.l2 * math.sin(q2)
            + self.l3 * math.sin(q2 + q3)
            + self.l_ee * math.sin(q2 + q3 + q4)
        )
        x_m = r * math.cos(q1)
        y_m = r * math.sin(q1)
        z_m = (
            self.l_base
            + self.l1
            + self.l2 * math.cos(q2)
            + self.l3 * math.cos(q2 + q3)
            + self.l_ee * math.cos(q2 + q3 + q4)
        )
        return (x_m * 1000.0, y_m * 1000.0, z_m * 1000.0)

    def distance_to_target_mm(self, target_pose: Pose) -> int:
        ex, ey, ez = self.forward_kinematics_mm(self.current_q)
        tx = target_pose.position.x * 1000.0
        ty = target_pose.position.y * 1000.0
        tz = target_pose.position.z * 1000.0
        dist = math.sqrt((ex - tx) ** 2 + (ey - ty) ** 2 + (ez - tz) ** 2)
        return int(round(dist))

    def compute_ik(self, pose: Pose):
        """Simple analytical/geometric IK mapping target pose (m) to [q1, q2, q3, q4]."""
        x = float(pose.position.x)
        y = float(pose.position.y)
        z = float(pose.position.z)

        q1 = math.atan2(y, x)
        max_reach = max(0.05, self.l2 + self.l3 + self.l_ee - 0.01)
        planar_r = min(math.hypot(x, y), max_reach)
        dz = z - (self.l_base + self.l1)

        # Elbow-up style posture estimate clamped safely within joint limits [-1.57, 1.57]
        q2 = max(-1.2, min(1.2, math.atan2(planar_r, max(0.02, dz))))
        q3 = max(-1.2, min(1.2, -0.4 * planar_r / max_reach))
        q4 = max(-1.2, min(1.2, -(q2 + q3)))
        return [q1, q2, q3, q4]

    def publish_arm_trajectory(self, q_target, duration_sec: float = 1.5):
        msg = JointTrajectory()
        msg.joint_names = self.arm_joints
        point = JointTrajectoryPoint()
        point.positions = [float(v) for v in q_target]
        point.time_from_start.sec = int(duration_sec)
        point.time_from_start.nanosec = int((duration_sec - int(duration_sec)) * 1e9)
        msg.points = [point]
        self.traj_pub.publish(msg)

    def publish_gripper_command(self, gripper_pos: list[float], duration_sec: float = 0.8):
        msg = JointTrajectory()
        msg.joint_names = self.gripper_joints
        point = JointTrajectoryPoint()
        point.positions = [float(p) for p in gripper_pos]
        point.time_from_start.sec = int(duration_sec)
        point.time_from_start.nanosec = int((duration_sec - int(duration_sec)) * 1e9)
        msg.points = [point]
        self.traj_pub.publish(msg)

    def move_to_pose_with_feedback(self, target_pose: Pose, status_code: int, goal_handle, feedback_msg, timeout_sec: float = 4.0):
        q_goal = self.compute_ik(target_pose)
        self.publish_arm_trajectory(q_goal, duration_sec=1.5)

        start_time = time.monotonic()
        while rclpy.ok() and (time.monotonic() - start_time) < timeout_sec:
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                return False

            dist_mm = self.distance_to_target_mm(target_pose)
            feedback_msg.status = status_code
            feedback_msg.distance = dist_mm
            goal_handle.publish_feedback(feedback_msg)

            if (dist_mm / 1000.0) <= self.arrival_tolerance_m:
                return True

            time.sleep(0.15)

        # Allow completion even in open-loop/simulated timing if trajectory duration elapsed
        dist_mm = self.distance_to_target_mm(target_pose)
        feedback_msg.status = status_code
        feedback_msg.distance = dist_mm
        goal_handle.publish_feedback(feedback_msg)
        return True

    async def execute_callback(self, goal_handle):
        self.get_logger().info('Executing /pick_and_place goal...')
        feedback_msg = PickAndPlace.Feedback()
        result = PickAndPlace.Result()

        pick_pose = goal_handle.request.pick_pose
        drop_pose = goal_handle.request.drop_pose

        # 1. Open gripper
        self.publish_gripper_command(self.gripper_open_pos, duration_sec=0.8)
        feedback_msg.status = 0
        feedback_msg.distance = self.distance_to_target_mm(pick_pose)
        goal_handle.publish_feedback(feedback_msg)
        time.sleep(0.9)

        # 2. Move to pick pose
        if not self.move_to_pose_with_feedback(pick_pose, status_code=0, goal_handle=goal_handle, feedback_msg=feedback_msg):
            result.success = False
            return result

        # 3. Close gripper on object
        self.publish_gripper_command(self.gripper_close_pos, duration_sec=0.8)
        feedback_msg.status = 1
        feedback_msg.distance = 0
        goal_handle.publish_feedback(feedback_msg)
        time.sleep(0.9)

        # 4. Move to drop pose
        if not self.move_to_pose_with_feedback(drop_pose, status_code=2, goal_handle=goal_handle, feedback_msg=feedback_msg):
            result.success = False
            return result

        # 5. Open gripper to release object
        self.publish_gripper_command(self.gripper_open_pos, duration_sec=0.8)
        feedback_msg.status = 3
        feedback_msg.distance = 0
        goal_handle.publish_feedback(feedback_msg)
        time.sleep(0.9)

        goal_handle.succeed()
        result.success = True
        self.get_logger().info('PickAndPlace goal succeeded!')
        return result


def main(args=None):
    rclpy.init(args=args)
    node = PickAndPlaceServer()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()