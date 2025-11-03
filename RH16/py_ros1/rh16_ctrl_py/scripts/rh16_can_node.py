#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
ROS1 version of RH16 CAN communication node.
Converted from ROS2 to rospy with the same topic/service/message names.
"""
from __future__ import annotations
import rospy
from std_msgs.msg import Int32MultiArray
from rh16_cmd_py.msg import Rh16Cmd
import socket
import struct
import threading
import time


class CANSocket(object):
    def __init__(self, interface="can0"):
        self.interface = interface
        self.socket = None
        self.is_connected = False

    def open(self):
        try:
            rospy.loginfo("创建CAN套接字，接口: %s", self.interface)
            self.socket = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
            self.socket.bind((self.interface,))
            rospy.loginfo("CAN套接字绑定成功: %s, fd=%s", self.interface, self.socket.fileno())
            self.is_connected = True
            return True
        except Exception as e:
            rospy.logerr("CAN接口打开失败: %s", e)
            self.is_connected = False
            return False

    def close(self):
        if self.socket:
            self.socket.close()
            self.socket = None
        self.is_connected = False

    def send_message(self, can_id, data):
        if not self.is_connected or not self.socket:
            rospy.logwarn("CAN未连接，无法发送消息: ID=0x%02X", can_id)
            return False
        try:
            self.socket.settimeout(None)
            can_frame = struct.pack("=IBBBB8s", can_id, len(data), 0, 0, 0, data.ljust(8, b"\x00"))
            self.socket.send(can_frame)
            return True
        except Exception as e:
            rospy.logerr("CAN发送失败: ID=0x%02X, 错误=%s", can_id, e)
            return False

    def receive_message(self):
        if not self.is_connected or not self.socket:
            return False, 0, b""
        try:
            self.socket.settimeout(0.001)
            can_frame = self.socket.recv(16)
            can_id, length = struct.unpack("=IB3x", can_frame[:8])
            data = can_frame[8:8+length]
            return True, can_id, data
        except socket.timeout:
            return False, 0, b""
        except Exception:
            return False, 0, b""


class ServoData(object):
    def __init__(self):
        self.pos = 0
        self.spd = 0
        self.cur = 0
        self.force = 0
        self.status = 0


class RH16CANNode(object):
    def __init__(self):
        self.node_name = "rh16_can_node"
        self.can_interface = rospy.get_param("~can_interface", "can0")
        self.publish_rate = float(rospy.get_param("~publish_rate", 100.0))

        rospy.loginfo("RH16 CAN节点启动，接口: %s", self.can_interface)
        self.can_socket = CANSocket(self.can_interface)

        self.servo_data_w = [ServoData() for _ in range(16)]
        self.servo_data_r = [ServoData() for _ in range(16)]
        for i in range(16):
            self.servo_data_w[i].pos = 2048
            self.servo_data_w[i].spd = 1000
            self.servo_data_w[i].cur = 80

        self.motor_status_pub = rospy.Publisher("motor_status", Int32MultiArray, queue_size=10)
        self.motor_positions_pub = rospy.Publisher("motor_positions", Int32MultiArray, queue_size=10)
        self.motor_currents_pub = rospy.Publisher("motor_currents", Int32MultiArray, queue_size=10)

        self.motor_cmd_sub = rospy.Subscriber("motor_commands", Int32MultiArray, self.motor_cmd_callback, queue_size=10)

        self.thread_go = True
        self.can_thread = None

        if self.start_can():
            self.timer = rospy.Timer(rospy.Duration(1.0 / self.publish_rate), self._timer_cb)

    def start_can(self):
        if not self.can_socket.open():
            rospy.logerr("CAN接口打开失败")
            return False
        for i in range(1, 16):
            self.clear_fault(i)
            time.sleep(0.001)
        self.thread_go = True
        self.can_thread = threading.Thread(target=self._can_rx_thread)
        self.can_thread.daemon = True
        self.can_thread.start()
        rospy.loginfo("CAN通信启动成功")
        return True

    def stop_can(self):
        self.thread_go = False
        if self.can_thread:
            self.can_thread.join(timeout=1.0)
        self.can_socket.close()
        rospy.loginfo("CAN通信已停止")

    def _can_rx_thread(self):
        rospy.loginfo("CAN接收线程启动")
        r = rospy.Rate(10000)  # sleep ~100us
        while not rospy.is_shutdown() and self.thread_go:
            ok, can_id, data = self.can_socket.receive_message()
            if ok:
                self.process_received_message(can_id, data)
            r.sleep()
        rospy.loginfo("CAN接收线程结束")

    def servo_move_mix(self, motor_id, pos, spd, cur):
        if not self.can_socket.is_connected:
            return False
        pos = max(0, min(4095, int(pos)))
        spd = max(0, min(65535, int(spd)))
        cur = max(-1000, min(1000, int(cur)))
        data = struct.pack('<BHHH', 0xAA, pos, spd, cur & 0xFFFF)
        return self.can_socket.send_message(int(motor_id), data)

    def clear_fault(self, motor_id):
        if not self.can_socket.is_connected:
            return False
        data = struct.pack('<B', 0xA1)
        return self.can_socket.send_message(int(motor_id), data)

    def process_received_message(self, can_id, data):
        if len(data) < 1:
            return
        cmd = data[0]
        motor_idx = can_id - 1
        if 0 <= motor_idx < 16:
            if cmd in (0xA0, 0xA1, 0xA6, 0xA9, 0xAA) and len(data) >= 8:
                self.servo_data_r[motor_idx].status = data[1]
                self.servo_data_r[motor_idx].pos = struct.unpack('<H', data[2:4])[0]
                self.servo_data_r[motor_idx].spd = struct.unpack('<h', data[4:6])[0]
                self.servo_data_r[motor_idx].cur = struct.unpack('<h', data[6:8])[0]
                if self.servo_data_r[motor_idx].spd > 2047:
                    self.servo_data_r[motor_idx].spd -= 4096
                if self.servo_data_r[motor_idx].cur > 2047:
                    self.servo_data_r[motor_idx].cur -= 4096

    def motor_cmd_callback(self, msg):
        data = msg.data
        for i in range(0, len(data), 4):
            if i + 3 < len(data):
                motor_id = data[i]
                pos = data[i + 1]
                spd = data[i + 2]
                cur = data[i + 3]
                if 1 <= motor_id <= 16:
                    self.servo_move_mix(motor_id, pos, spd, cur)
                    idx = motor_id - 1
                    self.servo_data_w[idx].pos = pos
                    self.servo_data_w[idx].spd = spd
                    self.servo_data_w[idx].cur = cur

    def _timer_cb(self, event):
        self.publish_status()

    def publish_status(self):
        status_msg = Int32MultiArray()
        status_msg.data = [s.status for s in self.servo_data_r]
        self.motor_status_pub.publish(status_msg)

        pos_msg = Int32MultiArray()
        pos_msg.data = [s.pos for s in self.servo_data_r]
        self.motor_positions_pub.publish(pos_msg)

        cur_msg = Int32MultiArray()
        cur_msg.data = [s.cur for s in self.servo_data_r]
        self.motor_currents_pub.publish(cur_msg)


def main():
    rospy.init_node('rh16_can_node')
    node = RH16CANNode()
    try:
        rospy.spin()
    finally:
        node.stop_can()


if __name__ == '__main__':
    main()