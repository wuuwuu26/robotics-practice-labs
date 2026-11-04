# Lab 3 — Pick-and-Place Trajectory Planning

[English](#english) · [中文](#中文)

## English

Carry four blocks (two cubes, two triangular prisms) from the start platform, through a dye pond where the motion must be a straight line, onto the goal platform, and stack them.

The program runs as an external Python scheduler connected to CoppeliaSim through the **ZeroMQ remote API** in stepping mode. Free-space segments use **quintic polynomial** trajectories; the pond segment uses **Cartesian linear interpolation**. Inverse kinematics is solved numerically with **damped least squares (DLS)**, multi-start seeds, joint-limit filtering and solution continuity. Environment randomization is deterministic by group, and planning results are cached per group.

**Contents**

| Path | Description |
| --- | --- |
| `simulation/main.py` | External scheduler: connect, build controllers, step the simulation |
| `simulation/robot_controller.py` | Robot state, joint limits, graphs |
| `simulation/suction_controller.py` | Suction-cup attach/detach logic |
| `simulation/env_randomizer.py` | Group-based deterministic block randomization |
| `simulation/task23_pick_place.py` | Task planner: IK, trajectory generation, pick-and-place flow |
| `simulation/lab2_2.ttt` | CoppeliaSim scene |
| `simulation/scene_scripts/` | Lua scripts extracted from the scene |
| `lab2_2.mp4` | Simulation recording |
| `report/` | Report in PDF and DOCX |

**Run**

1. Open `simulation/lab2_2.ttt` and start the ZeroMQ remote API server on port `23000`.
2. Install `numpy` and `coppeliasim-zmqremoteapi-client`.
3. From `simulation/`:

```bash
python task23_pick_place.py        # random group
python task23_pick_place.py 3      # fixed group
python task23_pick_place.py --replan
python task23_pick_place.py --dry-run
```

## 中文

将起点平台的四个物块（两个立方体、两个三棱柱）依次吸取，经过**必须直线运动**的染色池，搬运到终点平台并堆叠摆放。

程序采用外部 Python 主循环 + 分模块控制器，通过 **ZeroMQ 远程 API** 以 stepping 模式与 CoppeliaSim 联合仿真。自由空间段采用**五次多项式**轨迹，池内采用**笛卡尔直线插补**；逆解采用 **DLS（阻尼最小二乘）** 数值法，配合多初值、关节限位筛选与路径点解连续性。环境按组号确定性随机化，并按组缓存规划结果。

**目录说明**

| 路径 | 内容 |
| --- | --- |
| `simulation/main.py` | 外部调度器：连接、创建控制器、推进仿真 |
| `simulation/robot_controller.py` | 机械臂状态、关节限位、曲线记录 |
| `simulation/suction_controller.py` | 吸盘吸附/释放逻辑 |
| `simulation/env_randomizer.py` | 按组号的确定性物块随机化 |
| `simulation/task23_pick_place.py` | 任务规划：逆解、轨迹生成、抓取搬运流程 |
| `simulation/lab2_2.ttt` | CoppeliaSim 场景 |
| `simulation/scene_scripts/` | 场景中提取的 Lua 脚本 |
| `lab2_2.mp4` | 仿真录屏 |
| `report/` | PDF 与 DOCX 报告 |

**运行**

1. 打开 `simulation/lab2_2.ttt`，启动 ZeroMQ remote API 服务（端口 `23000`）。
2. 安装 `numpy` 与 `coppeliasim-zmqremoteapi-client`。
3. 在 `simulation/` 目录下执行：

```bash
python task23_pick_place.py        # 随机组
python task23_pick_place.py 3      # 固定第 3 组
python task23_pick_place.py --replan
python task23_pick_place.py --dry-run
```
