# RH16 ROS1 C++ — Commands Quick Guide

## Build
```bash
cd <your_catkin_ws>
catkin_make
source devel/setup.bash
```

## Single hand run
- Left hand on can0, right hand on can1 (adjust as needed)
```bash
# Controller (binary names from this repo)
rosrun rh16_ctrl rh_ctrl can0          # left
# Test publisher
rosrun rh16_ctrl rh_test _mode:=0 _lr:=0
```

## Dual hands run (one command)
Use provided launch: `rh16_both_hands_sine.launch`
```bash
roslaunch rh16_ctrl rh16_both_hands_sine.launch
```
This launches:
- rh16_ctrl_left on can0 with force_lr=0
- rh16_ctrl_right on can1 with force_lr=1
- Single test publisher driving both hands on /rh16/ryhand_cmd

## Useful notes
- Bring up CAN:
```bash
sudo ip link set can0 up type can bitrate 1000000
sudo ip link set can1 up type can bitrate 1000000
```
- To change interfaces, edit launch args or node args accordingly.