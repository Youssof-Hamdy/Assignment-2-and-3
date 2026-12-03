Youssof Hamdy Sayed Ahmed 9473 Moaz Yasser 9746 Ahmed Khaled 9275

1. SYSTEM INITIALIZATION & BUILD
cd ~/arm_ws
colcon build
source /opt/ros/jazzy/setup.bash
source ~/arm_ws/install/setup.bash
export ROS_DOMAIN_ID=0

2. ASSIGNMENT 2 WORKFLOW

2.1 RVIZ2
1) Launch robot state publisher / RViz display:
source /opt/ros/jazzy/setup.bash
source ~/arm_ws/install/setup.bash
export ROS_DOMAIN_ID=0
ros2 launch arm_description display.launch.py

2) Configure RViz2:
2.1) Set Fixed Frame under Global Options to world (or base_link).
2.2) Click Add -> RobotModel, then set Description Topic to /robot_description.
2.3) Optionally click Add -> TF to verify link frames from world through L1, L2, L3, end_effector, left_finger, and right_finger.
Verification: All links render in their assigned URDF colors with no No transform from [...] to [world] errors in RobotModel or TF.

2.2 GAZEBO
Terminal 1) Launch robot:
source /opt/ros/jazzy/setup.bash
source ~/arm_ws/install/setup.bash
export ROS_DOMAIN_ID=0
ros2 launch arm_description display.launch.py

Terminal 2) Open Gazebo:
source /opt/ros/jazzy/setup.bash
source ~/arm_ws/install/setup.bash
export ROS_DOMAIN_ID=0
ros2 launch ros_gz_sim gz_sim.launch.py gz_args:="empty.sdf -r"

Terminal 3) Upload robot on Gazebo:
source /opt/ros/jazzy/setup.bash
source ~/arm_ws/install/setup.bash
export ROS_DOMAIN_ID=0
URDF_FILE=$(ros2 pkg prefix arm_description)/share/arm_description/urdf/arm.urdf
ros2 run ros_gz_sim create -world empty -name four_dof_arm -file "$URDF_FILE" -z 0.0
ros2 run controller_manager spawner arm_controller

3. ASSIGNMENT 3 WORKFLOW

3.1 GAZEBO & PICK AND PLACE
Terminal 1) Launch robot:
source /opt/ros/jazzy/setup.bash
source ~/arm_ws/install/setup.bash
export ROS_DOMAIN_ID=0
ros2 launch arm_description display.launch.py

Terminal 2) Open Gazebo:
source /opt/ros/jazzy/setup.bash
source ~/arm_ws/install/setup.bash
export ROS_DOMAIN_ID=0
ros2 launch ros_gz_sim gz_sim.launch.py gz_args:="empty.sdf -r"

Terminal 3) Upload robot on Gazebo & spawn controllers:
source /opt/ros/jazzy/setup.bash
source ~/arm_ws/install/setup.bash
export ROS_DOMAIN_ID=0
URDF_FILE=$(ros2 pkg prefix arm_description)/share/arm_description/urdf/arm.urdf
ros2 run ros_gz_sim create -world empty -name four_dof_arm -file "$URDF_FILE" -z 0.0
ros2 run controller_manager spawner joint_state_broadcaster
ros2 run controller_manager spawner arm_controller

Terminal 4) Start pick and place action server:
source /opt/ros/jazzy/setup.bash
source ~/arm_ws/install/setup.bash
export ROS_DOMAIN_ID=0
ros2 run arm_control_bridge pick_and_place_server

Terminal 5) Direct joint trajectory movement command:
source /opt/ros/jazzy/setup.bash
source ~/arm_ws/install/setup.bash
export ROS_DOMAIN_ID=0
ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory "{
  joint_names: ['joint1', 'joint2', 'joint3', 'joint4', 'left_finger_joint', 'right_finger_joint'],
  points: [
    {positions: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0], time_from_start: {sec: 1, nanosec: 500000000}},
    {positions: [0.0, 0.85, 0.55, 0.0, -0.45, 0.45], time_from_start: {sec: 3, nanosec: 0}},
    {positions: [0.0, 0.85, 0.55, 0.0, 0.0, 0.0], time_from_start: {sec: 4, nanosec: 200000000}},
    {positions: [0.0, 0.55, 0.35, 0.0, 0.0, 0.0], time_from_start: {sec: 5, nanosec: 700000000}},
    {positions: [-0.75, 0.55, 0.35, 0.0, 0.0, 0.0], time_from_start: {sec: 7, nanosec: 500000000}},
    {positions: [-0.75, 0.85, 0.55, 0.0, 0.0, 0.0], time_from_start: {sec: 9, nanosec: 0}},
    {positions: [-0.75, 0.85, 0.55, 0.0, -0.45, 0.45], time_from_start: {sec: 10, nanosec: 200000000}},
    {positions: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0], time_from_start: {sec: 12, nanosec: 500000000}}
  ]
}"

Terminal 6) Send pick and place action goal (cycles through all 4 status phases: 0 -> 1 -> 2 -> 3):
source /opt/ros/jazzy/setup.bash
source ~/arm_ws/install/setup.bash
export ROS_DOMAIN_ID=0
ros2 action send_goal /pick_and_place arm_interfaces/action/PickAndPlace "{
  pick_pose: {position: {x: 0.15, y: 0.0, z: 0.05}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}},
  drop_pose: {position: {x: 0.12, y: -0.10, z: 0.05}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}
}" --feedback

3.2 SERIAL BRIDGE (ASSIGNMENT 3 HARDWARE)
source /opt/ros/jazzy/setup.bash
source ~/arm_ws/install/setup.bash
export ROS_DOMAIN_ID=0
ros2 run arm_control_bridge serial_bridge

4. GRAPHICAL OVERVIEW
source /opt/ros/jazzy/setup.bash
source ~/arm_ws/install/setup.bash
export ROS_DOMAIN_ID=0
ros2 run rqt_graph rqt_graph

5. DEPENDENCIES
- ROS 2 Jazzy (colcon, ros2_control, Gazebo / ros_gz_sim, rqt_graph)
- Workspace packages: arm_description, arm_control_bridge, arm_interfaces
- Python serial library (pyserial) and Arduino firmware (<Servo.h>)

6. TRANSPORT & MESSAGE FORMAT
- Transport: USB Serial over /dev/ttyACM0 at 115200 baud (serial_bridge)
- Outgoing format (ROS 2 -> Arduino): 4 comma-separated integer angles in degrees (0..180, clamped) terminated by '\n', e.g. 90,107,79,90\n
- Incoming responses (Arduino -> ROS 2):
  - Startup: READY: Send 4 comma-separated angles (0..180), e.g. 90,107,79,90
  - Valid command: OK: <j1>,<j2>,<j3>,<j4>
  - Invalid command: ERR: Expected 4 ints (a,b,c,d), got: <line>

7. PIN MAPPING
- Joint 1: Pin 3 (PWM)
- Joint 2: Pin 5 (PWM)
- Joint 3: Pin 6 (PWM)
- Joint 4: Pin 9 (PWM)
