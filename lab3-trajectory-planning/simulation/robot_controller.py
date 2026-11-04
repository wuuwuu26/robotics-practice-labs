import sys
import getpass
from pathlib import Path

import numpy as np


class RobotController:
    def __init__(self, sim, robot_path='/Robot', enable_graphs=True, ik_dir=None):
        self.sim = sim
        self.robot_path = robot_path
        self.enable_graphs = bool(enable_graphs)
        self.ik_dir = Path(ik_dir) if ik_dir else Path(f"C:/Users/{getpass.getuser()}/Documents/IK")

        self.robotHandle = None
        self.suctionHandle = None
        self.jointHandles = []

        self.graphPos = None
        self.graphVel = None
        self.graphAcc = None
        self.dataPos = []
        self.dataVel = []
        self.dataAcc = []

        self.Joint_limits = None
        self.Vel_limits = None
        self.Acc_limits = None

        self.lastPos = np.zeros(6, dtype=float)
        self.lastVel = np.zeros(6, dtype=float)
        self.sensorVel = np.zeros(6, dtype=float)
        self.error = False

        self.q0 = np.zeros(6, dtype=float)
        self.q1 = None
        self.q2 = None

    def _get_handle(self, path: str) -> int:
        return self.sim.getObject(path)

    def setup_handles(self):
        self.robotHandle = self._get_handle(self.robot_path)
        self.suctionHandle = self._get_handle(f'{self.robot_path}/SuctionCup')
        self.jointHandles = [self._get_handle(f'{self.robot_path}/Joint{i+1}') for i in range(6)]

        if self.enable_graphs:
            try:
                self.graphPos = self._get_handle(f'{self.robot_path}/DataPos')
                self.graphVel = self._get_handle(f'{self.robot_path}/DataVel')
                self.graphAcc = self._get_handle(f'{self.robot_path}/DataAcc')
            except Exception as e:
                print(f'[WARN] 机器人图表对象不存在，自动关闭图表输出: {e}')
                self.enable_graphs = False

    def init_state(self):
        self.Joint_limits = np.array([
            [-200, -90, -120, -150, -150, -180],
            [200, 90, 120, 150, 150, 180]
        ], dtype=float).T / 180.0 * np.pi

        self.Vel_limits = np.array([100, 100, 100, 100, 100, 100], dtype=float) / 180.0 * np.pi
        self.Acc_limits = np.array([500, 500, 500, 500, 500, 500], dtype=float) / 180.0 * np.pi

        self.lastPos[:] = 0.0
        self.lastVel[:] = 0.0
        self.sensorVel[:] = 0.0
        self.error = False

        if self.enable_graphs:
            colors = [
                [1, 0, 0], [0, 1, 0], [0, 0, 1],
                [1, 1, 0], [1, 0, 1], [0, 1, 1]
            ]
            self.dataPos = []
            self.dataVel = []
            self.dataAcc = []
            for i in range(6):
                self.dataPos.append(self.sim.addGraphStream(self.graphPos, f'Joint{i+1}', 'deg', 0, colors[i]))
                self.dataVel.append(self.sim.addGraphStream(self.graphVel, f'Joint{i+1}', 'deg/s', 0, colors[i]))
                self.dataAcc.append(self.sim.addGraphStream(self.graphAcc, f'Joint{i+1}', 'deg/s2', 0, colors[i]))

    def _try_import_ik(self):
        if not self.ik_dir.exists():
            return None
        if str(self.ik_dir) not in sys.path:
            sys.path.append(str(self.ik_dir))
        try:
            import IK  # type: ignore
            return IK
        except Exception as e:
            print(f'[WARN] IK 模块导入失败，将继续使用固定 q1/q2 演示轨迹: {e}')
            return None

    def prepare_task_targets(self, point_handles):
        print('=== 4 个 SuckPoint 的世界位姿 ===')
        for i, h in enumerate(point_handles):
            pose = self.sim.getObjectPose(h, -1)
            print(f'SuckPoint[{i}] = {pose}')

        ik_mod = self._try_import_ik()
        if ik_mod is not None:
            try:
                iks = ik_mod.IKSolver()
                angles = iks.solve(np.array([0.4, 0.12, 0.15, -np.pi, 0.0, -np.pi / 2.0]))
                print('IK demo angles =', angles)
            except Exception as e:
                print(f'[WARN] IK 求解器调用失败，继续使用固定 q1/q2: {e}')

        self.q0 = np.zeros(6, dtype=float)
        self.q1 = np.array([
            1.35420811e+01,
            7.29236025e+01,
            3.34154795e+01,
            -1.63390821e+01,
            6.82163217e-15,
            1.35420811e+01,
        ], dtype=float) / 180.0 * np.pi
        self.q2 = np.array([
            1.35420811e+01,
            6.73350208e+01,
            2.79938488e+01,
            -5.32886951e+00,
            6.82163217e-15,
            1.35420811e+01,
        ], dtype=float) / 180.0 * np.pi

    @staticmethod
    def traj_planning_demo(start: np.ndarray, end: np.ndarray, t: float, duration: float) -> np.ndarray:
        start = np.asarray(start, dtype=float)
        end = np.asarray(end, dtype=float)

        if t >= duration:
            return end.copy()
        if t <= 0:
            return start.copy()

        t_matrix = np.array([
            [0, 0, 0, 0, 0, 1],
            [duration**5, duration**4, duration**3, duration**2, duration, 1],
            [0, 0, 0, 0, 1, 0],
            [5 * duration**4, 4 * duration**3, 3 * duration**2, 2 * duration, 1, 0],
            [0, 0, 0, 2, 0, 0],
            [20 * duration**3, 12 * duration**2, 6 * duration, 2, 0, 0],
        ], dtype=float)

        x_matrix = np.column_stack([
            start,
            end,
            np.zeros_like(start),
            np.zeros_like(start),
            np.zeros_like(start),
            np.zeros_like(start),
        ]).T

        k_matrix = np.linalg.solve(t_matrix, x_matrix)
        time_vector = np.array([t**5, t**4, t**3, t**2, t, 1], dtype=float)
        x = time_vector @ k_matrix
        return np.asarray(x, dtype=float)

    def compute_command(self, sim_time: float):
        if sim_time < 5.2:
            q = self.traj_planning_demo(self.q0, self.q1, sim_time, 5.0)
            suction_on = False
        elif sim_time < 5.5:
            q = self.q1.copy()
            suction_on = True
        elif sim_time < 8.7:
            q = self.traj_planning_demo(self.q1, self.q2, sim_time - 5.5, 3.0)
            suction_on = True
        elif sim_time < 9.0:
            q = self.q2.copy()
            suction_on = False
        else:
            q = self.traj_planning_demo(self.q2, self.q0, sim_time - 9.0, 5.0)
            suction_on = False
        return q, suction_on

    def move(self, q: np.ndarray) -> bool:
        q = np.asarray(q, dtype=float)
        dt = float(self.sim.getSimulationTimeStep())
        if dt <= 0:
            dt = 0.05

        cmd_vel = (q - self.lastPos) / dt
        cmd_acc = (cmd_vel - self.lastVel) / dt

        for i in range(6):
            if q[i] < self.Joint_limits[i, 0] or q[i] > self.Joint_limits[i, 1]:
                print(f'[ERROR] move(): Joint{i+1} Position Out of Range!')
                return False
            if abs(cmd_vel[i]) > self.Vel_limits[i]:
                print(f'[ERROR] move(): Joint{i+1} Velocity Out of Range!')
                return False
            if abs(cmd_acc[i]) > self.Acc_limits[i]:
                print(f'[ERROR] move(): Joint{i+1} Acceleration Out of Range!')
                return False

        for i in range(6):
            self.sim.setJointTargetPosition(self.jointHandles[i], float(q[i]))

        self.lastPos = q.copy()
        self.lastVel = cmd_vel.copy()
        return True

    def sensing(self):
        if self.error:
            return

        dt = float(self.sim.getSimulationTimeStep())
        if dt <= 0:
            dt = 0.05

        for i in range(6):
            pos = float(self.sim.getJointPosition(self.jointHandles[i]))
            if i == 0 and pos < -160.0 / 180.0 * np.pi:
                pos += 2.0 * np.pi

            vel = float(self.sim.getJointVelocity(self.jointHandles[i]))
            acc = (vel - self.sensorVel[i]) / dt

            if pos < self.Joint_limits[i, 0] or pos > self.Joint_limits[i, 1]:
                print(f'[ERROR] Joint{i+1} Position Out of Range!')
                self.error = True
                return
            if abs(vel) > self.Vel_limits[i]:
                print(f'[ERROR] Joint{i+1} Velocity Out of Range!')
                self.error = True
                return
            if abs(acc) > self.Acc_limits[i]:
                print(f'[ERROR] Joint{i+1} Acceleration Out of Range!')
                self.error = True
                return

            if self.enable_graphs:
                self.sim.setGraphStreamValue(self.graphPos, self.dataPos[i], pos * 180.0 / np.pi)
                self.sim.setGraphStreamValue(self.graphVel, self.dataVel[i], vel * 180.0 / np.pi)
                self.sim.setGraphStreamValue(self.graphAcc, self.dataAcc[i], acc * 180.0 / np.pi)

            self.sensorVel[i] = vel

    def cleanup(self):
        self.error = False
