# -*- coding: utf-8 -*-
"""ik_simlink.py —— 逆运动学解析解的 CoppeliaSim 仿真验证

流程：表6目标位姿 → 解析解(ik_analytic) → 限位筛选+取关节运动量最小
     → 驱动机械臂到该组关节角 → 读回末端位姿(DH系) → 与目标位姿比对

界面显示两路输出：控制台 print + sim.addLog(CoppeliaSim 底部状态栏)
"""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from ik_analytic import ik_analytic, POSE, LIM, REF, Rx, Ry, Rz
from fk_simlink import SimLink


def feasible_solutions(g):
    """第 g 组目标位姿的全部解析解 → 关节限位筛选 → 去重，返回 (可行解deg列表, 目标位姿)"""
    P = POSE[g - 1]
    R = Rx(P[3]) @ Ry(P[4]) @ Rz(P[5])
    sols = ik_analytic(P[:3], R)
    uniq = []
    for q in sols:
        qd = [math.degrees(x) for x in q]
        if all(LIM[i][0] - 1e-6 <= qd[i] <= LIM[i][1] + 1e-6 for i in range(6)):
            if not any(max(abs(a - b) for a, b in zip(qd, u)) < 1e-3 for u in uniq):
                uniq.append(qd)
    uniq.sort(key=lambda q: sum(x * x for x in q))   # 关节运动量最小优先
    return uniq, P


def fmt(q):
    return ', '.join('%+8.3f' % v for v in q)


def run_one_ik_group(g):
    """验证第 g 组（1~5）目标位姿：解析解求逆解并驱动机械臂，读回末端位姿比对，
    结束后保持姿态（仿真不停止），便于在界面观察/截图"""
    if not 1 <= g <= len(POSE):
        raise ValueError('组号必须在 1~%d' % len(POSE))
    uniq, P = feasible_solutions(g)
    if not uniq:
        raise RuntimeError('第 %d 组目标位姿在关节限位内无解析解' % g)
    best = uniq[0]                                   # 已按运动量最小排序

    link = SimLink()
    link.ensure_scene()
    link.find_objects()
    link.start_sim()

    t_abc = [math.degrees(a) for a in P[3:6]]        # 目标 XY'Z' 欧拉角(deg)

    link.ui('-------- 逆解仿真验证 第 %d 组 --------' % g)
    link.ui('  目标位姿(DH系):  x=%+.5f  y=%+.5f  z=%+.5f  (m)' % P[:3])
    link.ui("  目标姿态 XY'Z':  a=%+8.2f  b=%+8.2f  c=%+8.2f  (deg)" % tuple(t_abc))
    link.ui('  限位内可行解 %d 组:' % len(uniq))
    for k, q in enumerate(uniq):
        tag = '  ←选用(运动量最小)' if k == 0 else ''
        link.ui('    解%d: [%s]%s' % (k + 1, fmt(q), tag))
    ref = REF[g - 1]
    match = max(abs(a - b) for a, b in zip(best, ref)) < 1e-2
    link.ui('  与表7数值解%s' % ('一致' if match else '不同(分支不同)'))

    link.drive_group(best)
    pos_dh, abc_dh, _ = link.read_tip_pose()

    link.ui('  仿真末端位置:    x=%+.5f  y=%+.5f  z=%+.5f  (m)' % tuple(pos_dh))
    link.ui("  仿真姿态 XY'Z':  a=%+8.2f  b=%+8.2f  c=%+8.2f  (deg)" % tuple(abc_dh))

    print('')
    print('机械臂保持在第 %d 组逆解姿态，可在 CoppeliaSim 界面观察/截图。' % g)
    print('观察完毕请手动点击 CoppeliaSim 工具栏的仿真停止按钮。')
    return link
