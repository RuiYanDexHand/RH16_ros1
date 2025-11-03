#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
RH16 Test Node (ROS1) - 完全对齐ROS2版本 rh16_test_cpp_aligned.py
- 模式0：原始电机命令（正弦波），大拇指根部侧摆固定
- 模式1：关节角命令（按C++同样幅值/相位）
- 模式2：末端位姿命令（ROS2里未实现，这里保持空实现）
参数与ROS2一致：~test_mode, ~hand_type, ~cmd_topic
"""
from __future__ import annotations
import math
import rospy
from rh16_cmd_py.msg import Rh16Cmd

# 可调整的默认参数（无需命令行传参）
DEFAULT_TEST_MODE = 1  # 0/1/2，默认改为模式1
# 模式0（原始电机）幅度与中心
RAW_POS_CENTER = 2048
RAW_POS_AMP = 800     # 位置幅度（原 1600 -> 改小 600）
RAW_SPD_BASE = 1000
RAW_SPD_AMP = 1000     # 速度幅度（原 1000 -> 改小 400）
# 模式1（关节角）每关节偏置与幅度（单位：度）
ANGLE_OFFSETS = [0, 15, 20, 20]  # j0/j1/j2/j3 基础偏置
ANGLE_AMPS    = [5, 10, 15, 15]  # j0/j1/j2/j3 正弦幅度（更小更安全）


def deg_to_rad(deg):
    return deg * math.pi / 180.0


def main():
    # 节点名与ROS2一致
    rospy.init_node('rh16_test')

    # 参数与ROS2一致（默认模式使用 DEFAULT_TEST_MODE，可在本文件顶部调整）
    test_mode = int(rospy.get_param('~test_mode', DEFAULT_TEST_MODE))      # 0/1/2
    hand_type = str(rospy.get_param('~hand_type', 'left')) # 'left' or 'right'
    cmd_topic = rospy.get_param('~cmd_topic', 'ryhand_cmd')

    pub = rospy.Publisher(cmd_topic, Rh16Cmd, queue_size=1)

    # 初始化消息，与ROS2一致的初始值
    cmd = Rh16Cmd()
    cmd.mode = test_mode
    cmd.lr = (hand_type == 'right')  # False=左手, True=右手
    cmd.m_pos = [4095] * 16
    cmd.m_spd = [1000] * 16
    cmd.m_curlimit = [80] * 16
    cmd.j_ang = [0.0] * 20

    rospy.loginfo('测试参数: 模式=%d, 手部=%s, 话题=%s', cmd.mode, '右手' if cmd.lr else '左手', cmd_topic)

    # 与ROS2相同的时基：5ms 定时，tick按毫秒累加
    tspan_ms = 5
    rate = rospy.Rate(1000.0 / tspan_ms)  # 200Hz
    tick = 0

    while not rospy.is_shutdown():
        # 与ROS2完全一致的正弦/余弦计算
        fs = math.sin(2.0 * math.pi * tick / 4000.0)
        fc = math.cos(2.0 * math.pi * tick / 4000.0)

        if cmd.mode == 0:
            # raw cmd - 模式0：原始命令（幅度调小、更安全）
            for i in range(16):
                p1 = RAW_POS_CENTER + RAW_POS_AMP * fs
                p2 = abs(RAW_SPD_AMP * fc) + RAW_SPD_BASE
                if i == 0:  # 电机1（索引0）大拇指根部侧摆固定
                    p1 = 0
                    p2 = 0
                cmd.m_pos[i] = int(max(0, min(4095, p1)))
                cmd.m_spd[i] = int(max(0, min(65535, p2)))
            # 电流沿用初始化80

        elif cmd.mode == 1:
            # angle cmd - 模式1：更小幅度 + 偏置校准；右手的j0（外展/内收）取反以镜像
            for finger in range(5):
                base = finger * 4
                sign_j0 = -1.0 if cmd.lr else 1.0  # 右手镜像
                j0 = deg_to_rad( (ANGLE_OFFSETS[0] + ANGLE_AMPS[0] * fs) * sign_j0 )
                j1 = deg_to_rad( ANGLE_OFFSETS[1] + ANGLE_AMPS[1] * fs )
                j2 = deg_to_rad( ANGLE_OFFSETS[2] + ANGLE_AMPS[2] * fs )
                j3 = deg_to_rad( ANGLE_OFFSETS[3] + ANGLE_AMPS[3] * fs )
                cmd.j_ang[base + 0] = j0
                cmd.j_ang[base + 1] = j1
                cmd.j_ang[base + 2] = j2
                cmd.j_ang[base + 3] = j3

        elif cmd.mode == 2:
            # end pos cmd - 模式2：末端位置命令（ROS2里未实现，这里保持一致）
            pass
        else:
            rospy.logwarn('未知模式: %s', str(cmd.mode))

        # 与ROS2一致：tick累加5ms并取模
        tick = (tick + tspan_ms) % 100000

        pub.publish(cmd)
        rate.sleep()


if __name__ == '__main__':
    main()