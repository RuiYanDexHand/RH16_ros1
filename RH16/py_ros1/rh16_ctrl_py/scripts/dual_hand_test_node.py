#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Dual-hand RH16 Test Node (ROS1) - 对齐ROS2波形
- 左右手分别以相同正弦策略生成模式0原始电机命令
- 参数最少化：直接在代码里设置模式与话题
"""
from __future__ import annotations
import math
import rospy
from rh16_cmd_py.msg import Rh16Cmd


def make_cmd(lr: bool, tick: int) -> Rh16Cmd:
    cmd = Rh16Cmd()
    cmd.lr = lr
    cmd.mode = 0  # 模式0：原始电机命令
    # 初始化数组
    cmd.m_pos = [0] * 16
    cmd.m_spd = [0] * 16
    cmd.m_curlimit = [80] * 16

    fs = math.sin(2.0 * math.pi * (tick % 4000) / 4000.0)
    fc = math.cos(2.0 * math.pi * (tick % 4000) / 4000.0)

    for i in range(16):
        p1 = 1600 + 1600 * fs + 1000
        p2 = abs(1000 * fc) + 500
        if i == 0:  # 大拇指根部侧摆固定
            p1 = 0
            p2 = 0
        cmd.m_pos[i] = int(p1)
        cmd.m_spd[i] = int(p2)
    return cmd


def main():
    rospy.init_node('rh16_dual_test')
    # 话题固定，分别发左右手
    left_pub = rospy.Publisher('ryhand_cmd_left', Rh16Cmd, queue_size=1)
    right_pub = rospy.Publisher('ryhand_cmd_right', Rh16Cmd, queue_size=1)

    # 控制节点请分别订阅 ryhand_cmd_left / ryhand_cmd_right

    tspan_ms = 5
    rate = rospy.Rate(1000.0 / tspan_ms)
    tick = 0

    while not rospy.is_shutdown():
        left_pub.publish(make_cmd(False, tick))
        right_pub.publish(make_cmd(True, tick))
        tick = (tick + tspan_ms) % 100000
        rate.sleep()


if __name__ == '__main__':
    main()