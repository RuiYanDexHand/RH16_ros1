#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
ROS1 version of RH16 main control node.
Mirrors ROS2 rh16_ctrl_node.py behavior with rospy.
"""
from __future__ import annotations
import rospy
import struct
import threading
import time
from std_msgs.msg import Int32MultiArray
from rh16_msg_py.msg import Rh16Msg
from rh16_cmd_py.msg import Rh16Cmd
from rh16_msg_py.srv import Rh16Fk, Rh16Ik
from rh16_ctrl_py.utils import (
    joints_to_motors,
    motors_to_joints,
    POLY_COEFF,
)
from rh16_ctrl_py.can_socket import CANSocket  # use local reusable CAN socket


class RH16CtrlNode(object):
    def __init__(self):
        self.publish_rate = float(rospy.get_param("~publish_rate", 100.0))
        self.hand_type = rospy.get_param("~hand_type", "left")
        can_param = rospy.get_param("~can_interface", "auto")
        can_candidates = rospy.get_param("~can_candidates", ["can0", "can1", "slcan0", "can2", "slcan1", "vcan0"])

        # 自动选择CAN接口
        selected_can = None
        if can_param and can_param != "auto":
            selected_can = can_param
        else:
            for name in can_candidates:
                try:
                    test = CANSocket(name)
                    if test.open():
                        test.close()
                        selected_can = name
                        rospy.loginfo("自动检测到可用CAN接口: %s", name)
                        break
                except Exception:
                    pass
        if not selected_can:
            rospy.logwarn("未检测到可用CAN接口，默认使用can0")
            selected_can = "can0"
        self.can_interface = selected_can

        self.cmd_topic = rospy.get_param("~cmd_topic", "ryhand_cmd")
        self.status_topic = rospy.get_param("~status_topic", "ryhand_status")
        # 可选：左右手独立话题（默认关闭，保持简单用法）
        self.use_split_topics = rospy.get_param("~use_split_topics", False)
        if self.use_split_topics:
            if self.hand_type == 'left':
                self.cmd_topic = rospy.get_param("~cmd_topic", "ryhand_cmd_left")
                self.status_topic = rospy.get_param("~status_topic", "ryhand_status_left")
            elif self.hand_type == 'right':
                self.cmd_topic = rospy.get_param("~cmd_topic", "ryhand_cmd_right")
                self.status_topic = rospy.get_param("~status_topic", "ryhand_status_right")

        self.left_hand_enabled = (self.hand_type == 'left')
        self.right_hand_enabled = (self.hand_type == 'right')

        rospy.loginfo("控制器启动: CAN接口='%s' (参数=%s), 手部='%s'", self.can_interface, str(can_param), self.hand_type)

        # CAN
        self.can_socket = CANSocket(self.can_interface)
        if not self.can_socket.open():
            rospy.logerr("CAN通信初始化失败！程序无法继续运行")
            raise RuntimeError("CAN接口初始化失败")
        rospy.loginfo("CAN通信初始化完成，等待命令...")
        self.fault_cleared = False

        # State
        self.current_cmd = Rh16Cmd()
        self.current_msg = Rh16Msg()
        self.motor_positions = [0] * 16
        self.motor_currents = [0] * 16
        self.motor_status = [0] * 16

        # Pub/Sub
        self.status_pub = rospy.Publisher(self.status_topic, Rh16Msg, queue_size=10)
        self.motor_cmd_pub = rospy.Publisher('motor_commands', Int32MultiArray, queue_size=10)

        self.cmd_sub = rospy.Subscriber(self.cmd_topic, Rh16Cmd, self.command_callback, queue_size=10)
        self.has_cmd = False
        self.motor_pos_sub = rospy.Subscriber('motor_positions', Int32MultiArray, self.motor_positions_callback, queue_size=10)
        self.motor_cur_sub = rospy.Subscriber('motor_currents', Int32MultiArray, self.motor_currents_callback, queue_size=10)
        self.motor_status_sub = rospy.Subscriber('motor_status', Int32MultiArray, self.motor_status_callback, queue_size=10)

        # Services
        self.fk_client = rospy.ServiceProxy('rh16_forward_kinematics', Rh16Fk)
        self.ik_client = rospy.ServiceProxy('rh16_inverse_kinematics', Rh16Ik)

        # Timer: 用于发布状态 + 以固定频率下发电机命令，避免过载
        self.timer = rospy.Timer(rospy.Duration(1.0 / self.publish_rate), self._timer_cb)

        # CAN rx thread
        self.thread_go = True
        self.can_thread = threading.Thread(target=self._can_rx_thread)
        self.can_thread.daemon = True
        self.can_thread.start()
        rospy.loginfo("CAN接收和时间节拍线程已启动")

        rospy.loginfo("RH16主控制器初始化完成")

    def _timer_cb(self, event):
        self.publish_status()
        # 以固定频率发送命令，避免一次订阅回调触发多次发送
        if self.has_cmd:
            try:
                self._process_command(self.current_cmd)
            except Exception as e:
                rospy.logwarn("处理命令失败: %s", e)

    def _can_rx_thread(self):
        r = rospy.Rate(10000)
        while not rospy.is_shutdown() and self.thread_go:
            ok, can_id, data = self.can_socket.receive_message()
            if ok:
                self.process_received_can_message(can_id, data)
            r.sleep()

    def clear_motor_fault(self, motor_id):
        if not self.can_socket or not self.can_socket.is_connected:
            rospy.logerr("CAN未连接，无法清除电机%d故障", motor_id)
            return False
        try:
            can_id = int(motor_id)
            data = struct.pack('<B', 0xA1)
            return self.can_socket.send_message(can_id, data)
        except Exception as e:
            rospy.logerr("清除电机%d故障失败: %s", motor_id, e)
            return False

    def servo_move_mix(self, motor_id, pos, spd, cur):
        if not self.can_socket or not self.can_socket.is_connected:
            rospy.logerr("CAN未连接，无法控制电机%d", motor_id)
            return False
        try:
            pos = max(0, min(4095, int(pos)))
            spd = max(0, min(65535, int(spd)))
            cur = max(-1000, min(1000, int(cur)))
            can_id = int(motor_id)
            data = struct.pack('<BHHH', 0xAA, pos, spd, cur & 0xFFFF)
            return self.can_socket.send_message(can_id, data)
        except Exception as e:
            rospy.logerr("电机%d控制失败: %s", motor_id, e)
            return False

    def _send_can_commands(self, motor_cmd_data):
        if not self.can_socket or not self.can_socket.is_connected:
            return
        try:
            for i in range(0, len(motor_cmd_data), 3):
                if i + 2 < len(motor_cmd_data):
                    motor_id = (i // 3) + 1
                    position = motor_cmd_data[i]
                    speed = motor_cmd_data[i + 1]
                    current_limit = motor_cmd_data[i + 2]
                    self.servo_move_mix(motor_id, position, speed, current_limit)
        except Exception as e:
            rospy.logerr("CAN命令发送失败: %s", e)

    def process_received_can_message(self, can_id, data):
        if len(data) < 1:
            return
        try:
            cmd = data[0]
            if 1 <= can_id <= 16:
                motor_id = can_id - 1
                if cmd in (0xA0, 0xA1, 0xA6, 0xA9, 0xAA) and len(data) >= 8:
                    self.motor_status[motor_id] = data[1]
                    self.motor_positions[motor_id] = struct.unpack('<H', data[2:4])[0]
                    speed = struct.unpack('<h', data[4:6])[0]
                    current = struct.unpack('<h', data[6:8])[0]
                    if speed > 2047:
                        speed -= 4096
                    if current > 2047:
                        current -= 4096
                    self.motor_currents[motor_id] = current
        except Exception as e:
            rospy.logerr("CAN消息处理错误: %s", e)

    def command_callback(self, msg):
        rospy.loginfo("收到命令: 模式=%d, LR=%s", msg.mode, str(msg.lr))
        self.current_cmd = msg
        self.has_cmd = True
        # 不在回调里直接大量下发，改为在定时器节拍中处理，避免总线拥塞

    def _process_command(self, cmd):
        if cmd.mode == 0:
            self._handle_raw_motor_command(cmd)
        elif cmd.mode == 1:
            self._handle_joint_angle_command(cmd)
        elif cmd.mode == 2:
            self._handle_end_position_command(cmd)
        else:
            rospy.logwarn("未知命令模式: %s", str(cmd.mode))

    def _handle_raw_motor_command(self, cmd):
        if not self.fault_cleared:
            rospy.loginfo("首次收到命令，清除电机故障...")
            any_ok = False
            for mid in range(1, 17):
                try:
                    ok = self.can_socket.send_message(mid, struct.pack('<B', 0xA1))
                    any_ok = any_ok or ok
                    time.sleep(0.001)
                except Exception:
                    pass
            if any_ok:
                rospy.loginfo("电机故障清除完成")
                self.fault_cleared = True
            else:
                rospy.logwarn("电机故障清除失败")
            time.sleep(0.005)

        for i in range(16):
            motor_id = i + 1
            pos = cmd.m_pos[i]
            spd = cmd.m_spd[i]
            cur = cmd.m_curlimit[i]
            if not self.servo_move_mix(motor_id, pos, spd, cur):
                rospy.logwarn("电机%d命令发送失败", motor_id)

        try:
            motor_cmd_msg = Int32MultiArray()
            motor_cmd_data = []
            for i in range(16):
                motor_cmd_data.extend([
                    int(i + 1),
                    int(cmd.m_pos[i]),
                    int(cmd.m_spd[i]),
                    int(cmd.m_curlimit[i])
                ])
            motor_cmd_msg.data = motor_cmd_data
            self.motor_cmd_pub.publish(motor_cmd_msg)
        except Exception as e:
            rospy.logerr("发布电机命令消息失败: %s", e)

    def _handle_joint_angle_command(self, cmd):
        # 关闭镜像：统一按左手映射，确保先把左手调通
        lr_effective = False
        motor_positions = joints_to_motors(cmd.j_ang, POLY_COEFF, lr=lr_effective)
        # 调试：打印前几路电机位置，便于确认方向/范围
        try:
            rospy.loginfo("模式1: mpos[1..6]=%s (lr_effective=%s)", str(motor_positions[:6]), str(lr_effective))
        except Exception:
            pass
        motor_cmd_msg = Int32MultiArray()
        motor_cmd_data_msg = []  # for topic: [id,pos,spd,cur] x16
        motor_cmd_data_can = []  # for CAN send: [pos,spd,cur] x16 (no id)
        for i in range(16):
            motor_cmd_data_msg.extend([
                i + 1,
                motor_positions[i],
                cmd.m_spd[i],
                cmd.m_curlimit[i]
            ])
            motor_cmd_data_can.extend([
                motor_positions[i],
                cmd.m_spd[i],
                cmd.m_curlimit[i]
            ])
        motor_cmd_msg.data = motor_cmd_data_msg
        self.motor_cmd_pub.publish(motor_cmd_msg)
        # 发送到CAN总线使用不含id的三元组序列
        self._send_can_commands(motor_cmd_data_can)

    def _handle_end_position_command(self, cmd):
        try:
            # Wait for IK service and call
            self.ik_client.wait_for_service(timeout=1.0)
            req = Rh16Ik._request_class()
            req.lr = cmd.lr
            req.x_base = cmd.x_base
            req.y_base = cmd.y_base
            req.z_base = cmd.z_base
            req.roll_base = cmd.roll_base
            req.pitch_base = cmd.pitch_base
            req.yaw_base = cmd.yaw_base
            for i in range(5):
                req.x[i] = cmd.x[i]
                req.y[i] = cmd.y[i]
                req.z[i] = cmd.z[i]
                req.roll[i] = cmd.roll[i]
                req.pitch[i] = cmd.pitch[i]
                req.yaw[i] = cmd.yaw[i]
            res = self.ik_client.call(req)
            joint_cmd = Rh16Cmd()
            joint_cmd.lr = cmd.lr
            joint_cmd.mode = 1
            joint_cmd.j_ang = list(res.j_ang)
            joint_cmd.m_spd = cmd.m_spd
            joint_cmd.m_curlimit = cmd.m_curlimit
            self._handle_joint_angle_command(joint_cmd)
        except Exception as e:
            rospy.logwarn("逆运动学服务调用失败: %s", e)

    def motor_positions_callback(self, msg):
        if len(msg.data) >= 16:
            self.motor_positions = list(msg.data[:16])

    def motor_currents_callback(self, msg):
        if len(msg.data) >= 16:
            self.motor_currents = list(msg.data[:16])

    def motor_status_callback(self, msg):
        if len(msg.data) >= 16:
            self.motor_status = list(msg.data[:16])

    def publish_status(self):
        status = Rh16Msg()
        status.lr = (self.hand_type == 'right')
        status.status = self.motor_status
        status.m_pos = self.motor_positions
        status.m_spd = [0]*16
        status.m_cur = self.motor_currents
        status.m_force = [0]*16
        status.j_ang = motors_to_joints(self.motor_positions, POLY_COEFF, lr=(self.hand_type=='right'))
        self.status_pub.publish(status)


def main():
    rospy.init_node('rh16_ctrl_node')
    RH16CtrlNode()
    rospy.spin()


if __name__ == '__main__':
    main()