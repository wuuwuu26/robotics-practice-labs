# -*- coding: utf-8 -*-
"""group4.py —— 第 4 组关节角 [-30, -30, -60, 0, 15, 90] (deg) 的仿真运行

用法: python group4.py
运行后机械臂摆出该组姿态并保持，末端位姿显示在控制台和
CoppeliaSim 底部状态栏。
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from fk_simlink import run_one_group

if __name__ == '__main__':
    run_one_group(4)
