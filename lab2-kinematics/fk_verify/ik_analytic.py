# -*- coding: utf-8 -*-
"""ik_analytic.py —— ZJU-I 机械臂逆运动学解析解推导验证
解析法 6 步求全部分支（q1 两支 × c5 正负 × q3 肘上肘下 = 最多 8 组解），
经关节限位筛选后与数值解(表7)对比，并用正运动学闭环校验。
用法: python ik_analytic.py
"""
import math
import numpy as np

# ---- 改进 DH 参数 (d_i, a_i, alpha_i, offset_i) ----
DH = [(0.230, 0.000, 0.0, 0.0),
      (-0.054, 0.000, -math.pi / 2, -math.pi / 2),
      (0.000, 0.185, 0.0, 0.0),
      (0.077, 0.170, 0.0, math.pi / 2),
      (0.077, 0.000, math.pi / 2, math.pi / 2),
      (0.0855, 0.000, math.pi / 2, 0.0)]

# ---- 关节限位 (deg) ----
LIM = [(-200, 200), (-90, 90), (-120, 120), (-150, 150), (-150, 150), (-180, 180)]

# ---- 5 组末端位姿 [x,y,z, alpha,beta,gamma]  (m, rad, DH 基系, XY'Z') ----
POSE = [(0.117, 0.334, 0.499, -2.019, -0.058, -2.190),
        (-0.066, 0.339, 0.444, -2.618, -0.524, -3.141),
        (0.300, 0.250, 0.260, -2.640, 0.590, -2.350),
        (0.420, 0.000, 0.360, 3.140, 1.000, -1.570),
        (0.320, -0.250, 0.160, 3.000, 0.265, -0.840)]

# ---- 数值解(表7)用于对比 ----
REF = [(59.984, 31.125, 30.450, -31.599, 30.018, 40.023),
       (90.042, 26.386, 37.863, -4.269, 30.002, 0.076),
       (36.561, 45.264, 76.963, -75.456, -0.601, 0.580),
       (-3.777, 47.404, 47.242, -61.887, 3.128, -2.074),
       (-42.150, 63.169, 60.344, -50.155, 4.289, -0.734)]


def Rx(t):
    c, s = math.cos(t), math.sin(t)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def Ry(t):
    c, s = math.cos(t), math.sin(t)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def Rz(t):
    c, s = math.cos(t), math.sin(t)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def A(d, a, al, th):
    cT, sT = math.cos(th), math.sin(th)
    cA, sA = math.cos(al), math.sin(al)
    return np.array([[cT, -sT, 0, a],
                     [cA * sT, cA * cT, -sA, -d * sA],
                     [sA * sT, sA * cT, cA, d * cA],
                     [0, 0, 0, 1]])


def fk(q, n=6):
    """前 n 个关节的正运动学"""
    T = np.eye(4)
    for i in range(n):
        d, a, al, off = DH[i]
        T = T @ A(d, a, al, q[i] + off)
    return T


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def ik_analytic(p, R):
    """解析逆解: 输入位置 p(3,) 姿态 R(3,3)，返回全部实数解（弧度）"""
    p = np.asarray(p, float)
    z6 = R[:, 2]          # 工具 z 轴
    y5 = -z6              # y5 = -z6（关键关系）
    ez = np.array([0.0, 0.0, 1.0])
    p5 = p - 0.0855 * z6  # 关节5/6轴交点: p5 = p6 - d6·z6

    sols = []
    r5 = math.hypot(p5[0], p5[1])
    phi = math.atan2(p5[1], p5[0])
    dlt = math.asin(max(-1.0, min(1.0, 0.023 / r5)))   # 0.023 = d2+d4

    for q1 in (phi - dlt, phi + dlt - math.pi):        # ① q1 两分支
        s1, c1 = math.sin(q1), math.cos(q1)
        t = np.array([-s1, c1, 0.0])                   # 关节2/3/4轴方向
        u = np.array([c1, s1, 0.0])                    # 臂平面内径向
        s5 = float(z6 @ t)                             # ② s5 = z6·t
        for c5 in (math.sqrt(max(0.0, 1 - s5 * s5)), -math.sqrt(max(0.0, 1 - s5 * s5))):
            # ③ q2+q3+q4
            s234 = float(y5 @ ez) / c5
            c234 = -float(y5 @ u) / c5
            q234 = math.atan2(s234, c234)
            w = np.array([c1 * s234, s1 * s234, c234])
            p4 = p5 - 0.077 * w                        # p4 = p5 - d5·w(q234)
            xi, ze = float(p4 @ u), p4[2] - 0.230      # 平面内坐标
            cq = (xi * xi + ze * ze - 0.185 ** 2 - 0.170 ** 2) / (2 * 0.185 * 0.170)
            cq = max(-1.0, min(1.0, cq))
            for q3 in (math.acos(cq), -math.acos(cq)):  # ④ q3 肘上/肘下
                # ⑤ q2
                q2 = math.atan2(xi, ze) - math.atan2(0.170 * math.sin(q3),
                                                     0.185 + 0.170 * math.cos(q3))
                q4 = q234 - q2 - q3                    # ⑥ q4
                q = [q1, q2, q3, q4, math.atan2(s5, c5), 0.0]
                R04 = fk(q, 4)[:3, :3]
                Rs = R04.T @ R
                q6 = math.atan2(-Rs[1, 0], -Rs[1, 1])  # ⑦ q6
                q[5] = q6
                # 闭环校验（表6位姿为3位小数舍入值，阈值与之匹配）
                T = fk(q)
                pos_ok = np.linalg.norm(T[:3, 3] - p) < 1e-4
                rot_ok = np.linalg.norm(T[:3, :3] - R) < 1e-3
                if pos_ok and rot_ok:
                    sols.append([wrap(x) for x in q])
    return sols


def main():
    print('=' * 78)
    print('%-4s %-46s %-6s %s' % ('组', '解析解全部分支 (deg, 限位内)', '数量', '表7数值解复现'))
    print('-' * 78)
    for k, (P, ref) in enumerate(zip(POSE, REF), 1):
        R = Rx(P[3]) @ Ry(P[4]) @ Rz(P[5])
        sols = ik_analytic(P[:3], R)
        # 限位筛选 + 去重
        uniq = []
        for q in sols:
            qd = [math.degrees(x) for x in q]
            if all(LIM[i][0] - 1e-6 <= qd[i] <= LIM[i][1] + 1e-6 for i in range(6)):
                if not any(max(abs(a - b) for a, b in zip(qd, u)) < 1e-3 for u in uniq):
                    uniq.append(qd)
        uniq.sort()
        # 与表7对比
        hit = any(max(abs(a - b) for a, b in zip(u, ref)) < 1e-3 for u in uniq)
        err = None
        for u in uniq:
            e = np.linalg.norm(fk([math.radians(x) for x in u])[:3, 3] - np.array(P[:3]))
            err = e if err is None else min(err, e)
        s = '; '.join('[%s]' % ', '.join('%7.3f' % v for v in u) for u in uniq)
        print('%-4d %s' % (k, s))
        print('%-4s 分支限位内 %d 组, 表7解复现: %s, FK闭环位置误差 %.2e m'
              % ('', len(uniq), '是' if hit else '否', err))
    print('=' * 78)


if __name__ == '__main__':
    main()
