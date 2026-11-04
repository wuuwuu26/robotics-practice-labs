# -*- coding: utf-8 -*-
"""ik_group2.py —— 第 2 组目标位姿的逆解仿真验证

用法: python ik_group2.py
流程: 表6位姿2 -> 解析逆解(限位筛选,取运动量最小) -> 驱动机械臂 ->
     读回末端位姿与目标比对。结果打印在控制台和 CoppeliaSim 底部状态栏。
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from ik_simlink import run_one_ik_group

if __name__ == '__main__':
    run_one_ik_group(2)
