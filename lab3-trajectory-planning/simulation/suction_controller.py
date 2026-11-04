import numpy as np


class SuctionController:
    def __init__(self, sim, robot_path='/Robot', platform_path='/Platform1', enable_graphs=True):
        self.sim = sim
        self.robot_path = robot_path
        self.platform_path = platform_path
        self.enable_graphs = bool(enable_graphs)

        self.suctionHandle = None
        self.suctionEnd = None
        self.suctionConnect = None
        self.blockHandles = []
        self.pointHandles = []
        # snake_case aliases for external main program
        self.block_handles = self.blockHandles
        self.point_handles = self.pointHandles

        self.graphSuction = None
        self.dataSuction = None
        self.attached_block_index = None

    def _get_handle(self, path: str) -> int:
        return self.sim.getObject(path)

    def setup_handles(self):
        self.suctionHandle = self._get_handle(f'{self.robot_path}/SuctionCup')
        self.suctionEnd = self._get_handle(f'{self.robot_path}/SuctionCup_end')
        self.suctionConnect = self._get_handle(f'{self.robot_path}/SuctionCup_connect')

        self.blockHandles = []
        self.pointHandles = []
        # snake_case aliases for external main program
        self.block_handles = self.blockHandles
        self.point_handles = self.pointHandles
        for i in range(2):
            self.blockHandles.append(self._get_handle(f'{self.platform_path}/Cuboid{i+1}'))
            self.pointHandles.append(self._get_handle(f'{self.platform_path}/Cuboid{i+1}/SuckPoint'))
        for i in range(2):
            self.blockHandles.append(self._get_handle(f'{self.platform_path}/Prism{i+1}'))
            self.pointHandles.append(self._get_handle(f'{self.platform_path}/Prism{i+1}/SuckPoint'))

        # refresh snake_case aliases after handle setup
        self.block_handles = self.blockHandles
        self.point_handles = self.pointHandles

        if self.enable_graphs:
            try:
                self.graphSuction = self._get_handle(f'{self.robot_path}/DataSuction')
            except Exception as e:
                print(f'[WARN] 吸盘图表对象不存在，自动关闭图表输出: {e}')
                self.enable_graphs = False

    def init_state(self):
        self.attached_block_index = None
        if self.enable_graphs:
            self.dataSuction = self.sim.addGraphStream(self.graphSuction, 'Suction', 'On/Off', 0, [1, 0, 0])

    def update_suction_logic(self, suction_on: bool):
        if suction_on:
            if self.sim.getObjectParent(self.suctionConnect) == self.suctionHandle:
                d_min = float('inf')
                d_min_index = None

                for i, point_h in enumerate(self.pointHandles):
                    d = np.array(self.sim.getObjectPosition(point_h, self.suctionConnect), dtype=float)
                    dist = float(np.linalg.norm(d))
                    if dist < d_min:
                        d_min = dist
                        d_min_index = i

                if d_min_index is None:
                    return

                block_pose = np.array(
                    self.sim.getObjectPose(self.pointHandles[d_min_index], self.suctionConnect),
                    dtype=float,
                )

                axis = block_pose[3:6].copy()
                norm_axis = float(np.linalg.norm(axis))
                if norm_axis > 1e-12:
                    axis /= norm_axis

                ok_xy = np.linalg.norm(block_pose[0:2]) < 0.02
                ok_z = block_pose[2] < 0.005
                ok_ori = (abs(axis[2]) > 0.995) or (abs(block_pose[6]) > 0.9995)

                if ok_xy and ok_z and ok_ori:
                    self.sim.setObjectParent(self.suctionConnect, self.blockHandles[d_min_index], True)
                    self.sim.setLinkDummy(self.suctionEnd, self.suctionConnect)
                    self.attached_block_index = d_min_index
        else:
            if self.sim.getObjectParent(self.suctionConnect) != self.suctionHandle:
                self.sim.setObjectParent(self.suctionConnect, self.suctionHandle, True)
                self.sim.setLinkDummy(self.suctionConnect, -1)
                self.sim.setObjectPose(self.suctionConnect, self.suctionEnd, [0, 0, 0, 0, 0, 0, 1])
                self.attached_block_index = None

    def sensing(self, suction_on: bool):
        if self.enable_graphs and self.dataSuction is not None:
            self.sim.setGraphStreamValue(self.graphSuction, self.dataSuction, 1 if suction_on else 0)

    def cleanup(self):
        try:
            self.sim.setObjectParent(self.suctionConnect, self.suctionHandle, True)
            self.sim.setLinkDummy(self.suctionConnect, -1)
            self.sim.setObjectPose(self.suctionConnect, self.suctionEnd, [0, 0, 0, 0, 0, 0, 1])
        except Exception as e:
            print(f'[WARN] cleanup release suction failed: {e}')
