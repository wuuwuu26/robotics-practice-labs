# -*- coding: utf-8 -*-
"""fk_kinematics.py —— 欧拉角提取与坐标系换算（纯数学，不依赖 CoppeliaSim）"""
import math

from fk_config import M, T


def xyzp_euler(R):
    """旋转矩阵 -> XY'Z' 欧拉角（度），R = Rx(a)·Ry(b)·Rz(c)
    b = asin(R13), c = atan2(-R12, R11), a = atan2(-R23, R33)"""
    b = math.asin(max(-1.0, min(1.0, R[0][2])))
    c = math.atan2(-R[0][1], R[0][0])
    a = math.atan2(-R[1][2], R[2][2])
    return [math.degrees(a), math.degrees(b), math.degrees(c)]


def sim_to_dh_pos(p_sim):
    """仿真基系位置 -> DH 基系位置：p_dh = Mᵀ·(p_sim − T)"""
    q = [p_sim[i] - T[i] for i in range(3)]
    return [sum(M[j][i] * q[j] for j in range(3)) for i in range(3)]


def sim_to_dh_rot(R_sim):
    """仿真基系姿态 -> DH 基系姿态：R_dh = Mᵀ·R_sim"""
    Mt = [[M[j][i] for j in range(3)] for i in range(3)]
    return [[sum(Mt[i][k] * R_sim[k][j] for k in range(3)) for j in range(3)]
            for i in range(3)]
