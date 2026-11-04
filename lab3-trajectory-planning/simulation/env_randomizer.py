import random
import numpy as np


def randomize_environment(sim, group=0, platform_path='/Platform1',
                          design_poses=None):
    """按 group 确定性地把 4 个物块绕各自父系 Z 轴旋转。

    design_poses: 可选，长度 4 的列表，给出每个物块相对其父体的设计位姿
    (由调用方在场景刚加载、尚未被随机化时捕获)。若提供，则在施加 group
    偏移前先把物块复位到设计位姿，使本函数幂等、可复现，避免多次调用时
    相对旋转在已有偏移上累加导致场景漂移、进而抓取不可行。
    """
    if group < 0:
        return

    block_handles = []
    for i in range(2):
        block_handles.append(sim.getObject(f'{platform_path}/Cuboid{i+1}'))
    for i in range(2):
        block_handles.append(sim.getObject(f'{platform_path}/Prism{i+1}'))

    # 复位到设计位姿（若有），杜绝相对旋转的累积漂移
    if design_poses is not None:
        for h, dp in zip(block_handles, design_poses):
            try:
                parent = sim.getObjectParent(h)
                sim.setObjectPose(h, parent, dp)
            except Exception:
                pass

    random.seed(group)
    num = random.random()

    for i in range(2):
        offset = (int(num ** (i + 1) * 202402) % 90 - 45) / 180.0 * np.pi
        sim.setObjectPose(
            block_handles[i],
            block_handles[i],
            [0, 0, 0, 0, 0, np.sin(offset / 2.0), np.cos(offset / 2.0)],
        )

    offset = (int(num ** 3 * 202402) % 120 - 60) / 180.0 * np.pi
    flag = -1 if offset < 0 else 1

    sim.setObjectPose(
        block_handles[2],
        block_handles[2],
        [0, 0, 0, 0, 0,
         np.sin((offset + flag * np.pi / 6.0) / 2.0),
         np.cos((offset + flag * np.pi / 6.0) / 2.0)],
    )

    sim.setObjectPose(
        block_handles[3],
        block_handles[3],
        [0, 0, 0, 0, 0,
         np.sin(-(offset / 2.0 + flag * np.pi / 6.0) / 2.0),
         np.cos(-(offset / 2.0 + flag * np.pi / 6.0) / 2.0)],
    )
