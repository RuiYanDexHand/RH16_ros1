"""
Utility functions for RH16 hand controller (ROS1). Same as ROS2 utils to ensure consistent behavior.
"""
import math
import numpy as np
from typing import List


def rad_to_deg(rad: float) -> float:
    return rad * 180.0 / math.pi


def deg_to_rad(deg: float) -> float:
    return deg * math.pi / 180.0


def map_rad90_to_value(rad: float) -> int:
    if rad < 0:
        rad = 0
    elif rad > math.pi / 2:
        rad = math.pi / 2
    return int(4095 - (rad / (math.pi / 2)) * 4095)


def map_rad75_to_value(rad: float) -> int:
    if rad < 0:
        rad = 0
    elif rad > math.pi * 75 / 180:
        rad = math.pi * 75 / 180
    return int(4095 - (rad / (math.pi * 75 / 180)) * 4095)


def map_rad_to_value_full_range(rad: float) -> int:
    if rad < -math.pi / 2:
        rad = -math.pi / 2
    elif rad > math.pi / 2:
        rad = math.pi / 2
    return int((rad / (math.pi / 2)) * 4095)


def value_to_rad90(value: int) -> float:
    if value < 0:
        value = 0
    elif value > 4095:
        value = 4095
    return (math.pi / 2) * (4095 - value) / 4095


def value_to_rad75(value: int) -> float:
    if value < 0:
        value = 0
    elif value > 4095:
        value = 4095
    return (math.pi * 75 / 180) * (4095 - value) / 4095


def value_to_rad_full_range(value: int) -> float:
    if value < -4095:
        value = -4095
    elif value > 4095:
        value = 4095
    return float(value) / 4095 * (math.pi / 2)


def evaluate_polynomial(coefficients: List[float], degree: int, x: float) -> float:
    result = 0.0
    for i in range(degree + 1):
        result += coefficients[degree - i] * (x ** i)
    return result


def euler_to_rotation_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    R_x = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    R_y = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    R_z = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return R_z @ R_y @ R_x


def rotation_matrix_to_euler(R: np.ndarray) -> np.ndarray:
    sy = np.sqrt(R[0, 0] * R[0, 0] + R[1, 0] * R[1, 0])
    singular = sy < 1e-6
    if not singular:
        x = np.arctan2(R[2, 1], R[2, 2])
        y = np.arctan2(-R[2, 0], sy)
        z = np.arctan2(R[1, 0], R[0, 0])
    else:
        x = np.arctan2(-R[1, 2], R[1, 1])
        y = np.arctan2(-R[2, 0], sy)
        z = 0
    return np.array([x, y, z])


def rotation_matrix_to_quaternion(R: np.ndarray) -> np.ndarray:
    trace = np.trace(R)
    if trace > 0:
        s = np.sqrt(trace + 1.0) * 2
        w = 0.25 * s
        x = (R[2, 1] - R[1, 2]) / s
        y = (R[0, 2] - R[2, 0]) / s
        z = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s
    return np.array([x, y, z, w])


def joints_to_motors(j_ang: List[float], poly_coeff: np.ndarray, lr: bool = False) -> List[int]:
    """
    Map 5-finger x 4-joint angles to 16 motor positions.
    - j0 splits to two tendons (p5/p6) around p2 center
    - For right hand (lr=True), swap p5/p6 to mirror wiring and avoid antagonistic commands
    """
    m_pos = [0] * 16
    for i in range(20):
        if i % 4 == 3:
            finger_idx = i // 4
            # j0/j1/j2 from input array
            j0 = j_ang[finger_idx * 4 + 0]
            j1 = j_ang[finger_idx * 4 + 1]
            j2 = j_ang[finger_idx * 4 + 2]

            p1 = map_rad_to_value_full_range(j0)
            p2 = map_rad90_to_value(j1)
            p3 = map_rad75_to_value(j2)

            # Limit j0 effect to avoid fighting
            p1 = max(-4095//4, min(4095//4, p1))

            p5 = p2 - p1 // 2
            p6 = p2 + p1 // 2

            # Mirror for right hand
            if lr:
                p5, p6 = p6, p5

            # Clamp ranges
            p5 = max(0, min(4095, p5))
            p6 = max(0, min(4095, p6))
            p3 = max(0, min(4095, p3))

            motor_base = finger_idx * 3
            if motor_base + 2 < 16:
                m_pos[motor_base + 0] = p5
                m_pos[motor_base + 1] = p6
                m_pos[motor_base + 2] = p3
    return m_pos


def motors_to_joints(m_pos: List[int], poly_coeff: np.ndarray, lr: bool = False) -> List[float]:
    j_ang = [0.0] * 20
    for i in range(16):
        if i % 3 == 2:
            finger_idx = i // 3
            pos_1 = m_pos[i-2]
            pos_2 = m_pos[i-1]
            pos_3 = m_pos[i]
            if lr:
                pos_1, pos_2 = pos_2, pos_1
            pcom = (pos_1 + pos_2) // 2
            perr = (pos_1 - pos_2)
            j_ang[finger_idx * 4 + 0] = value_to_rad_full_range(perr)
            j_ang[finger_idx * 4 + 1] = value_to_rad90(pcom)
            j_ang[finger_idx * 4 + 2] = value_to_rad75(pos_3)
            if finger_idx < len(poly_coeff):
                rad75_deg = rad_to_deg(value_to_rad75(pos_3))
                poly_result = evaluate_polynomial(poly_coeff[finger_idx].tolist(), 3, rad75_deg)
                j_ang[finger_idx * 4 + 3] = deg_to_rad(poly_result)
    return j_ang

POLY_COEFF = np.array([
    [-9.0538e-05, 0.0089736, 0.836899, 0.288791],
    [-9.0538e-05, 0.0089736, 0.836899, 0.288791],
    [-7.0777e-05, 0.0061727, 0.882956, 0.207410],
    [-9.0538e-05, 0.0089736, 0.836899, 0.288791],
    [-0.00011031, 0.011289, 0.801033, 0.363636],
])

FINGERTIP_NAMES_LEFT = ["fz1616", "fz1625", "fz1635", "fz1645", "fz1655"]
FINGERTIP_NAMES_RIGHT = ["fy1616", "fy1625", "fy1635", "fy1645", "fy1655"]