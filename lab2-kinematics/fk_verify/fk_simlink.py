# -*- coding: utf-8 -*-
"""fk_simlink.py —— CoppeliaSim 连接、对象查找、关节驱动、位姿读取与界面显示

界面显示两路输出：
  1. 控制台 print
  2. sim.addLog -> CoppeliaSim 主窗口底部状态栏
"""
import math
import time

from coppeliasim_zmqremoteapi_client import RemoteAPIClient

from fk_config import SCENE_PATH, HOST, PORT, LOG_LEVEL, Q_GROUPS_DEG
from fk_kinematics import sim_to_dh_pos, sim_to_dh_rot, xyzp_euler


class SimLink:
    CONNECT_TIMEOUT = 15000   # 毫秒，服务器无响应时快速报错而不是无限等待

    def __init__(self):
        print('连接 CoppeliaSim (%s:%d)...' % (HOST, PORT))
        self.client = RemoteAPIClient(HOST, PORT)
        import zmq
        try:
            self.client.socket.setsockopt(zmq.RCVTIMEO, self.CONNECT_TIMEOUT)
            self.client.socket.setsockopt(zmq.SNDTIMEO, self.CONNECT_TIMEOUT)
        except Exception:
            pass
        try:
            self.sim = self.client.require('sim')
        except Exception:
            raise RuntimeError(
                'CoppeliaSim 的 ZMQ 服务器无响应！请检查：\n'
                '  1. CoppeliaSim 是否开着（端口 %d）？\n'
                '  2. 界面上是否有弹窗/对话框没关（如"是否保存场景"）？\n'
                '  3. 实在不行请重启 CoppeliaSim 后再运行本脚本。' % PORT)
        print('已连接。')
        self.tip = -1
        self.base = -1
        self.joints = []

    # ---------- 场景与对象 ----------
    def ensure_scene(self):
        """若 /Robot 不存在则加载场景"""
        sim = self.sim
        ok = True
        try:
            sim.getObject('/Robot')
        except Exception:
            ok = False
        if not ok:
            try:
                sim.stopSimulation()
                time.sleep(0.3)
            except Exception:
                pass
            sim.loadScene(SCENE_PATH)
            print('场景已加载:', SCENE_PATH)
        else:
            print('使用当前已打开的场景。')

    def find_objects(self):
        """找 tip、基座和 6 个转动关节（本版本 getObject 只支持完整路径，
        关节用树遍历发现：对象类型 1=joint，关节子类型 10=revolute）"""
        sim = self.sim
        self.tip = self._get('/Robot/SuctionCup_end')
        self.base = self._get('/Robot')
        all_j = sim.getObjectsInTree(self.base, 1, 0)
        rev = [h for h in all_j if sim.getJointType(h) == 10]
        rev.sort(key=lambda h: self._natkey(sim.getObjectAlias(h, 2)))
        self.joints = rev[:6]
        print('tip  =', sim.getObjectAlias(self.tip, 2))
        print('base =', sim.getObjectAlias(self.base, 2))
        print('joints =', [sim.getObjectAlias(h, 2) for h in self.joints])
        if self.tip == -1 or self.base == -1 or len(self.joints) < 6:
            raise RuntimeError('对象查找失败（tip/base/关节不足 6 个）')
        return self.tip, self.base, self.joints

    def _get(self, path):
        try:
            return self.sim.getObject(path)
        except Exception:
            return -1

    @staticmethod
    def _natkey(s):
        parts, i = [], 0
        while i < len(s):
            if s[i].isdigit():
                j = i
                while j < len(s) and s[j].isdigit():
                    j += 1
                parts.append((0, int(s[i:j]), ''))
                i = j
            else:
                j = i
                while j < len(s) and not s[j].isdigit():
                    j += 1
                parts.append((1, 0, s[i:j].lower()))
                i = j
        return parts

    # ---------- 仿真控制与关节驱动 ----------
    # 仿真状态码（实测本版本）：0=停止, 8=暂停, 17=运行
    STATE_STOPPED = 0
    STATE_PAUSED = 8
    STATE_RUNNING = 17

    def start_sim(self):
        sim = self.sim
        # 先彻底停止，并等待状态真正回到 0（避免上一次仿真还没停完就启动）
        try:
            sim.stopSimulation()
        except Exception:
            pass
        t0 = time.time()
        while time.time() - t0 < 3.0:
            try:
                if sim.getSimulationState() == self.STATE_STOPPED:
                    break
            except Exception:
                pass
            time.sleep(0.1)
        if sim.getSimulationState() != self.STATE_STOPPED:
            raise RuntimeError('仿真无法停止（可能界面有弹窗），请检查 CoppeliaSim 窗口')

        sim.startSimulation()
        t0 = time.time()
        while time.time() - t0 < 3.0:
            try:
                if sim.getSimulationState() == self.STATE_RUNNING:
                    break
            except Exception:
                pass
            time.sleep(0.1)
        if sim.getSimulationState() != self.STATE_RUNNING:
            raise RuntimeError('仿真未能启动，请检查 CoppeliaSim 窗口')
        time.sleep(0.3)

    def stop_sim(self):
        try:
            self.sim.stopSimulation()
        except Exception:
            pass

    def drive_group(self, qdeg, timeout=4.0):
        """把 6 个关节驱动到目标角度（运动学置位 + 目标位置双保险），
        等待到位；超时则报出未到位的关节"""
        sim = self.sim
        for i, h in enumerate(self.joints):
            qr = math.radians(qdeg[i])
            try:
                sim.setJointPosition(h, qr)
            except Exception:
                pass
            try:
                sim.setJointTargetPosition(h, qr)
            except Exception:
                pass
        t0 = time.time()
        while time.time() - t0 < timeout:
            ok = True
            for i, h in enumerate(self.joints):
                if abs(sim.getJointPosition(h) - math.radians(qdeg[i])) > 1e-3:
                    ok = False
                    break
            if ok and time.time() - t0 > 0.3:
                return
            time.sleep(0.05)

        # 超时诊断：列出未到位的关节
        stuck = []
        for i, h in enumerate(self.joints):
            try:
                cur = math.degrees(sim.getJointPosition(h))
                if abs(cur - qdeg[i]) > 0.1:
                    stuck.append('Joint%d(当前%+.1f°, 目标%+.1f°)'
                                 % (i + 1, cur, qdeg[i]))
            except Exception:
                pass
        state = sim.getSimulationState()
        print('  [警告] 关节 %.1fs 内未全部到位：' % timeout)
        for s in stuck:
            print('    - ' + s)
        if state == self.STATE_STOPPED:
            print('    仿真处于停止状态！机械臂在停止状态下不会运动，请重新运行脚本。')
        elif state == self.STATE_PAUSED:
            print('    仿真处于暂停状态！请点击 CoppeliaSim 工具栏恢复运行。')
        else:
            print('    可能原因：关节电机未启用 / 控制模式不是 Position / 目标超限位。')

    # ---------- 位姿读取 ----------
    def read_tip_pose(self):
        """返回 (DH系位置, DH系XY'Z'欧拉角(度), 仿真原始位置)"""
        sim = self.sim
        pos_sim = sim.getObjectPosition(self.tip, self.base)
        m = sim.getObjectMatrix(self.tip, self.base)
        R_sim = [[m[0], m[1], m[2]], [m[4], m[5], m[6]], [m[8], m[9], m[10]]]
        pos_dh = sim_to_dh_pos(pos_sim)
        abc_dh = xyzp_euler(sim_to_dh_rot(R_sim))
        return pos_dh, abc_dh, pos_sim

    # ---------- 界面显示 ----------
    def ui(self, msg):
        """控制台 + CoppeliaSim 底部状态栏"""
        print(msg)
        try:
            self.sim.addLog(LOG_LEVEL, msg)
        except Exception:
            pass


def run_one_group(g):
    """运行第 g 组（1~5）关节角：机械臂摆出该组姿态，读取并显示末端位姿，
    结束后保持姿态（仿真不停止），便于在界面观察/截图"""
    if not 1 <= g <= len(Q_GROUPS_DEG):
        raise ValueError('组号必须在 1~%d' % len(Q_GROUPS_DEG))
    qdeg = Q_GROUPS_DEG[g - 1]

    link = SimLink()
    link.ensure_scene()
    link.find_objects()
    link.start_sim()

    link.ui('-------- 第 %d 组: %s (deg) --------' % (g, str(qdeg)))
    link.drive_group(qdeg)
    pos_dh, abc_dh, pos_sim = link.read_tip_pose()

    link.ui('  末端位置(DH系): x=%+.5f  y=%+.5f  z=%+.5f  (m)' % tuple(pos_dh))
    link.ui("  末端姿态 XY'Z': a=%+8.2f  b=%+8.2f  c=%+8.2f  (deg)" % tuple(abc_dh))

    print('')
    print('机械臂保持在第 %d 组姿态，可在 CoppeliaSim 界面观察/截图。' % g)
    print('观察完毕请手动点击 CoppeliaSim 工具栏的仿真停止按钮。')
    return link
