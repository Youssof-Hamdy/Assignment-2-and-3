Youssof Hamdy Sayed Ahmed 9473 Moaz Yasser 9746 Ahmed Khaled 9275

1. SYSTEM INITIALIZATION
cd ~/arm_ws
colcon build
source install/setup.bash
ros2 launch arm_description display.launch.py

2. OPEN NEW TERMINAL
source install/setup.bash
2.1 TRAJECTORY PUBLISHER (ASSIGNMENT 2)
ros2 run arm_control_bridge trajectory_pub
2.2 PICK AND PLACE ACTION SERVER (ASSIGNMENT 3)
ros2 run arm_control_bridge pick_and_place_server
2.3 SEND PICK AND PLACE ACTION GOAL
ros2 action send_goal /pick_and_place arm_interfaces/action/PickAndPlace "{}"
2.4 SERIAL BRIDGE (ASSIGNMENT 3 HARDWARE)
ros2 run arm_control_bridge serial_bridge

3. GRAPHICAL OVERVIEW
ros2 run rqt_graph rqt_graph

4. DEPENDENCIES
- ROS 2 Jazzy (colcon, ros2_control, Gazebo / ros_gz_sim, rqt_graph)
- Workspace packages: arm_description, arm_control_bridge, arm_interfaces
- Python serial library (pyserial) and Arduino firmware (<Servo.h>)

5. TRANSPORT & MESSAGE FORMAT
- Transport: USB Serial over /dev/ttyACM0 at 115200 baud (serial_bridge)
- Outgoing format (ROS 2 -> Arduino): 4 comma-separated integer angles in degrees (0..180, clamped) terminated by '\n', e.g. 90,107,79,90\n
- Incoming responses (Arduino -> ROS 2):
  - Startup: READY: Send 4 comma-separated angles (0..180), e.g. 90,107,79,90
  - Valid command: OK: <j1>,<j2>,<j3>,<j4>
  - Invalid command: ERR: Expected 4 ints (a,b,c,d), got: <line>

6. PIN MAPPING
- Joint 1: Pin 3 (PWM)
- Joint 2: Pin 5 (PWM)
- Joint 3: Pin 6 (PWM)
- Joint 4: Pin 9 (PWM)
