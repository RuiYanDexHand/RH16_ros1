#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
ROS1 version of RH16 kinematics node.
Provides Rh16Fk and Rh16Ik services using rospy, mirroring ROS2 behavior.
"""
from __future__ import annotations
import rospy
import numpy as np
from pathlib import Path

from rh16_msg_py.srv import Rh16Fk, Rh16FkResponse, Rh16Ik, Rh16IkResponse
from rh16_ctrl_py.utils import (
    euler_to_rotation_matrix,
    rotation_matrix_to_euler,
    rotation_matrix_to_quaternion,
    FINGERTIP_NAMES_LEFT,
    FINGERTIP_NAMES_RIGHT,
)

# Try pinocchio
try:
    import pinocchio as pin
    PINOCCHIO_AVAILABLE = True
    rospy.loginfo("使用系统Pinocchio库")
except Exception:
    try:
        # Local fallback
        from rh16_ctrl_py.pinocchio_local import *  # noqa: F401,F403
        import rh16_ctrl_py.pinocchio_local as pin
        PINOCCHIO_AVAILABLE = True
        rospy.logwarn("使用本地Pinocchio库")
    except Exception:
        PINOCCHIO_AVAILABLE = False
        rospy.logwarn("Pinocchio库不可用")


class RH16KinematicsNode(object):
    def __init__(self):
        self.urdf_path_left = rospy.get_param("~urdf_path_left", "")
        self.urdf_path_right = rospy.get_param("~urdf_path_right", "")
        self.use_pinocchio = bool(rospy.get_param("~use_pinocchio", True))

        if not self.urdf_path_left:
            package_path = Path(__file__).parent.parent
            self.urdf_path_left = str(package_path / "urdf" / "rh1621hand_z.urdf")
        if not self.urdf_path_right:
            package_path = Path(__file__).parent.parent
            self.urdf_path_right = str(package_path / "urdf" / "rh1621hand_y.urdf")

        self.model_l = None
        self.data_l = None
        self.model_r = None
        self.data_r = None

        if PINOCCHIO_AVAILABLE and self.use_pinocchio:
            self._load_pinocchio_models()
        else:
            rospy.logwarn("Pinocchio不可用，运动学功能将受限")

        self.fk_srv = rospy.Service("rh16_forward_kinematics", Rh16Fk, self.forward_kinematics_cb)
        self.ik_srv = rospy.Service("rh16_inverse_kinematics", Rh16Ik, self.inverse_kinematics_cb)
        rospy.loginfo("运动学服务已启动")

    def _load_pinocchio_models(self):
        try:
            if Path(self.urdf_path_left).exists():
                self.model_l = pin.buildModelFromUrdf(self.urdf_path_left)
                self.data_l = self.model_l.createData()
                rospy.loginfo("左手模型加载成功: %s", self.urdf_path_left)
            else:
                rospy.logwarn("左手URDF文件不存在: %s", self.urdf_path_left)
                self.model_l = pin.buildModelFromUrdf("dummy_path")
                self.data_l = self.model_l.createData()

            if Path(self.urdf_path_right).exists():
                self.model_r = pin.buildModelFromUrdf(self.urdf_path_right)
                self.data_r = self.model_r.createData()
                rospy.loginfo("右手模型加载成功: %s", self.urdf_path_right)
            else:
                rospy.logwarn("右手URDF文件不存在，使用左手模型")
                self.model_r = self.model_l
                self.data_r = self.data_l if self.model_l else None

            if self.model_l:
                rospy.loginfo("模型加载完成 - 关节数: %d, 自由度: %d", self.model_l.njoints, self.model_l.nq)
        except Exception as e:
            rospy.logerr("Pinocchio模型加载失败: %s", e)
            self.model_l = self.data_l = self.model_r = self.data_r = None

    def forward_kinematics_cb(self, req):
        res = Rh16FkResponse()
        if not PINOCCHIO_AVAILABLE or not self.model_l:
            rospy.logerr("Pinocchio不可用，无法执行正向运动学")
            return res
        try:
            if req.lr:
                model = self.model_r if self.model_r else self.model_l
                data = self.data_r if self.data_r else self.data_l
                fingertip_names = FINGERTIP_NAMES_RIGHT
            else:
                model = self.model_l
                data = self.data_l
                fingertip_names = FINGERTIP_NAMES_LEFT

            q = np.zeros(model.nq)
            for i in range(0, min(20, len(req.j_ang)), 4):
                finger_idx = i // 4
                if finger_idx * 5 + 3 < len(q):
                    q[finger_idx * 5 + 0] = req.j_ang[i + 0]
                    q[finger_idx * 5 + 1] = req.j_ang[i + 1]
                    q[finger_idx * 5 + 2] = req.j_ang[i + 2]
                    q[finger_idx * 5 + 3] = req.j_ang[i + 3]

            pin.forwardKinematics(model, data, q)

            end_effector_poses = []
            for i in range(5):
                try:
                    jid = model.getJointId(fingertip_names[i])
                    end_effector_poses.append(data.oMi[jid])
                except Exception:
                    end_effector_poses.append(pin.SE3.Identity())

            translation = np.array([req.x_base, req.y_base, req.z_base])
            rotation_matrix = euler_to_rotation_matrix(req.roll_base, req.pitch_base, req.yaw_base)
            base_to_world = pin.SE3(rotation_matrix, translation)

            for i in range(5):
                pose = end_effector_poses[i]
                world_pose = base_to_world * pose
                res.x[i] = world_pose.translation[0]
                res.y[i] = world_pose.translation[1]
                res.z[i] = world_pose.translation[2]
                quat = rotation_matrix_to_quaternion(world_pose.rotation)
                res.w[i] = quat[3]
                res.i[i] = quat[0]
                res.j[i] = quat[1]
                res.k[i] = quat[2]
                euler = rotation_matrix_to_euler(world_pose.rotation)
                res.roll[i] = euler[0]
                res.pitch[i] = euler[1]
                res.yaw[i] = euler[2]
        except Exception as e:
            rospy.logerr("正向运动学计算失败: %s", e)
        return res

    def inverse_kinematics_cb(self, req):
        res = Rh16IkResponse()
        if not PINOCCHIO_AVAILABLE or not self.model_l:
            rospy.logerr("Pinocchio不可用，无法执行逆向运动学")
            return res
        try:
            if req.lr:
                model = self.model_r if self.model_r else self.model_l
                data = self.data_r if self.data_r else self.data_l
                fingertip_names = FINGERTIP_NAMES_RIGHT
            else:
                model = self.model_l
                data = self.data_l
                fingertip_names = FINGERTIP_NAMES_LEFT

            q = self._solve_inverse_kinematics(model, data, fingertip_names, req)
            for i in range(min(20, len(q))):
                res.j_ang[i] = float(q[i])
        except Exception as e:
            rospy.logerr("逆向运动学计算失败: %s", e)
        return res

    def _solve_inverse_kinematics(self, model, data, fingertip_names, req):
        # Placeholder IK: return neutral configuration
        return pin.neutral(model)


def main():
    rospy.init_node('rh16_kinematics_node')
    RH16KinematicsNode()
    rospy.loginfo("RH16运动学节点已启动")
    rospy.spin()


if __name__ == '__main__':
    main()