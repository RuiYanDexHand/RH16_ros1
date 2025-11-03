# -*- coding: utf-8 -*-
"""
Reusable CAN socket helper for ROS1 Python nodes.
Uses Linux SocketCAN (e.g., can0). No external node is required.
"""
from __future__ import annotations
import socket
import struct


class CANSocket(object):
    def __init__(self, interface="can0"):
        self.interface = interface
        self.socket = None
        self.is_connected = False

    def open(self):
        try:
            self.socket = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
            self.socket.bind((self.interface,))
            self.is_connected = True
            return True
        except Exception:
            self.is_connected = False
            return False

    def close(self):
        if self.socket:
            try:
                self.socket.close()
            finally:
                self.socket = None
        self.is_connected = False

    def send_message(self, can_id, data):
        if not self.is_connected or not self.socket:
            return False
        try:
            self.socket.settimeout(None)
            # 16-byte classic CAN frame (SocketCAN). pack: can_id (uint32), dlc (uint8), padding 3 bytes, payload 8 bytes
            dlc = max(0, min(8, len(data)))
            payload = data[:dlc].ljust(8, b"\x00")
            can_frame = struct.pack("=IB3x8s", int(can_id), dlc, payload)
            self.socket.send(can_frame)
            return True
        except Exception as e:
            # 可在此加入详细日志（由上层打印）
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