# RH16 ROS1 Python — Commands Quick Guide

## Build
```bash
cd <your_catkin_ws>
catkin_make
source devel/setup.bash
```

## Single hand run
Left hand on can0 (example):
```bash
rosrun rh16_ctrl_py rh16_ctrl_node.py _hand_type:=left _can_interface:=can0 _cmd_topic:=ryhand_cmd_left
# Test node (mode 0 sine)
rosrun rh16_ctrl_py test_hand_node.py _test_mode:=0 _cmd_topic:=ryhand_cmd_left
```
Right hand on can1:
```bash
rosrun rh16_ctrl_py rh16_ctrl_node.py _hand_type:=right _can_interface:=can1 _cmd_topic:=ryhand_cmd_right
rosrun rh16_ctrl_py test_hand_node.py _test_mode:=0 _cmd_topic:=ryhand_cmd_right
```

## Dual hands run (one command)
Use provided launch that fixes CAN: `dual_hands_sine.launch`
```bash
roslaunch rh16_ctrl_py dual_hands_sine.launch
```
This launches:
- Left controller on can0, topic ryhand_cmd_left
- Right controller on can1, topic ryhand_cmd_right
- Dual sine test publisher to both topics

## Notes
- If you see `/usr/bin/env: 'python3\r'`, convert line endings and set exec:
```bash
dos2unix ~/rh16py_ws/src/rh16_ctrl_py/scripts/dual_hand_test_node.py
chmod +x  ~/rh16py_ws/src/rh16_ctrl_py/scripts/dual_hand_test_node.py
```
- Bring up CAN:
```bash
sudo ip link set can0 up type can bitrate 1000000
sudo ip link set can1 up type can bitrate 1000000
```