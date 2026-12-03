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
