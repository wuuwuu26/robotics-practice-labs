# 机器人学Ⅰ强化训练实验合集

[English](README.md) | **简体中文**

浙江大学《机器人学Ⅰ强化训练》课程实验汇总。本仓库完整收录了课程的技术链路：从三维 CAD 建模与 URDF 描述，到 CoppeliaSim 中的运动学与轨迹规划仿真，最后到真实桌面机械臂的抓取搬运控制。

> 实验报告为中文；代码注释保留原始的中英文混排风格。

## 效果截图

<p align="center">
  <img src="docs/images/lab1_workspace_scan.jpg" alt="SCARA 机械臂在 CoppeliaSim 中扫描可达工作空间" width="49%">
  <img src="docs/images/lab3_pick.jpg" alt="ZJU-I 机械臂在抓取搬运仿真中吸取物块" width="49%">
</p>
<p align="center"><sub>左：SCARA 机械臂绘制可达工作空间（实验一）。右：六自由度机械臂在抓取搬运任务中吸取物块（实验三）。</sub></p>

<p align="center">
  <img src="docs/images/lab2_fk_verify.jpg" alt="六自由度机械臂正运动学在 CoppeliaSim 中的验证" width="60%">
</p>
<p align="center"><sub>ZJU-I 机械臂正运动学在 CoppeliaSim 中验证，控制台显示关节角与解算出的末端位姿（实验二）。</sub></p>

## 实验一览

| 实验 | 内容 | 主要工具 | 报告 |
| --- | --- | --- | --- |
| [实验一](lab1-urdf-and-workspace/) | SCARA 建模、URDF 导出、工作空间可视化 | SolidWorks、SW2URDF、CoppeliaSim（Lua）、Python | [PDF](lab1-urdf-and-workspace/report/lab1.pdf) |
| [实验二](lab2-kinematics/) | 六自由度机械臂正逆运动学求解 | 改进 DH、Python、CoppeliaSim + ZeroMQ | [PDF](lab2-kinematics/report/lab2_1.pdf) |
| [实验三](lab3-trajectory-planning/) | 经染色池的四物块抓取搬运轨迹规划 | 五次多项式、笛卡尔直线插补、DLS 逆解 | [PDF](lab3-trajectory-planning/report/lab2_2.pdf) |
| [实验四](lab4-real-robot/) | ZJU-I 实物机械臂抓取搬运 | Python、Feetech 舵机 SDK、实物硬件 | [实验说明](lab4-real-robot/Tutorial.pdf) |

## 仓库结构

```text
robotics-practice-labs/
├── lab1-urdf-and-workspace/
│   ├── solidworks/                  # SLDPRT 零件与装配体
│   │   └── urdf/                    # scara（初版）与 scara2（最终版）ROS 功能包
│   ├── coppeliasim/                 # lab1.ttt 场景、演示视频、结果图
│   └── report/                      # PDF / DOCX / Markdown 报告
├── lab2-kinematics/
│   ├── fk_verify/                   # 正逆运动学验证脚本
│   ├── lab2_1.ttt                   # CoppeliaSim 场景
│   └── report/
├── lab3-trajectory-planning/
│   ├── simulation/                  # ZeroMQ 联合仿真框架与任务规划器
│   │   └── scene_scripts/           # 场景内嵌 Lua 脚本
│   ├── lab2_2.mp4                   # 仿真录屏
│   └── report/
└── lab4-real-robot/
    ├── Tutorial.pdf                 # 硬件接线、环境配置与安全须知
    └── demo/                        # goHome.py、test.py、until.py、Robot/、scservo_sdk/
```

## 实验一 —— SCARA 的 URDF 建模与工作空间可视化

* 在 SolidWorks 中完成四关节 SCARA 机械臂建模（基座、大臂、小臂、升降轴、夹爪共 5 个连杆）。
* 使用 **SolidWorks to URDF Exporter** 导出 catkin 功能包：`scara`（初版）与 `scara2`（最终版）。
* 关节配置：`joint1`/`joint2` 转动（±1.57 rad），`joint3` 移动（0–0.15 m），`joint4` 转动（±1.57 rad），effort 限值 10。
* 在 CoppeliaSim 中编写 Lua 脚本，按关节空间边界扫描（共 1122 个路径点）绘制可达工作空间：外径 **0.800 m**、内径 **0.566 m**、张角 **180°** 的环带，高度范围 **0.20–0.35 m**。
* 用 Python / NumPy / Matplotlib 复算工作空间，与仿真结果交叉校核。

**运行 ROS 可视化**

```bash
# 将功能包复制到 catkin 工作空间的 src/ 后
catkin_make
source devel/setup.bash
roslaunch scara2 display.launch   # RViz
roslaunch scara2 gazebo.launch    # Gazebo
```

**运行 CoppeliaSim 部分：** 打开 `coppeliasim/lab1.ttt`，点击 *Run*，内嵌 Lua 子脚本会驱动机械臂并绘制末端轨迹。

![SCARA 机械臂扫描可达工作空间，右下为关节速度曲线](docs/images/lab1_workspace_scan.jpg)

## 实验二 —— 正逆运动学求解

* 对 ZJU-I 六自由度桌面机械臂建立**改进 DH** 模型（含工具坐标系共 7 个坐标系）。
* 正运动学：计算 5 组关节角对应的末端位置与 **XY'Z' 欧拉角**。
* 逆运动学：解析法枚举最多 8 组分支，按关节限位筛选，再按关节运动量最小原则选取最终解。
* 通过 ZeroMQ 远程 API 以 stepping 模式在 CoppeliaSim 中逐组验证。

<p align="center">
  <img src="docs/images/lab2_fk_verify.jpg" alt="CoppeliaSim 中的正运动学验证" width="60%">
  <img src="docs/images/lab2_dh_frames.png" alt="改进 DH 坐标系分配图" width="36%">
</p>
<p align="center"><sub>左：在 CoppeliaSim 中验证的正运动学结果。右：建模所用的改进 DH 坐标系分配图。</sub></p>

**运行**

1. 在 CoppeliaSim 中打开 `lab2_1.ttt`，启动 ZeroMQ remote API 服务（端口 `23000`）。
2. 将 `fk_verify/fk_config.py` 中的 `SCENE_PATH` 改为本地场景路径。
3. 执行：

```bash
cd fk_verify
python group1.py        # 正运动学第 1 组 …… group5.py
python ik_group1.py     # 逆运动学位姿 1 …… ik_group5.py
python ik_analytic.py   # 纯数学解析逆解校核（无需仿真器）
```

## 实验三 —— 抓取搬运轨迹规划仿真

任务：将起点平台的四个物块（两个立方体、两个三棱柱）依次吸取，经过**必须直线运动**的染色池，搬运到终点平台并摆放成形。

* 外部 Python 主循环 + 分模块控制器，通过 **ZeroMQ 远程 API** 以 stepping 模式联合仿真。
* **DLS（阻尼最小二乘）** 数值逆解，配合多初值、关节限位筛选与路径点解连续性。
* 自由空间段采用**五次多项式**轨迹，染色池内采用**笛卡尔直线插补**。
* 按组号进行确定性环境随机化，并按组缓存规划结果（`.npz`），支持快速复现。

<p align="center">
  <img src="docs/images/lab3_pick.jpg" alt="吸盘在起点平台吸取物块" width="49%">
  <img src="docs/images/lab3_place.jpg" alt="机械臂把物块搬运到终点平台" width="49%">
</p>
<p align="center"><sub>左：在起点平台吸取物块。右：把物块搬运到终点平台。均为 20 Hz stepping + ZMQ 远程 API 实时仿真。</sub></p>

CoppeliaSim 中连续的抓取搬运过程（ZJU-I 槽位类任务，仿真录屏）：

<p align="center">
  <img src="docs/images/lab3_traj_sim.gif" alt="CoppeliaSim 中的抓取搬运轨迹规划" width="68%">
</p>

**运行**

1. 打开 `simulation/lab2_2.ttt`，启动 ZeroMQ remote API 服务（端口 `23000`）。
2. `cd simulation && python task23_pick_place.py [group]`

常用参数：`--dry-run`（仅规划）、`--replan`（忽略缓存重新规划）、`--pond-slow=K`（池内减速倍数）。

## 实验四 —— 实物机械臂抓取搬运

通过 `Robot` Python 绑定与 Feetech `scservo_sdk` 控制 ZJU-I 实物机械臂。

1. 阅读 [`Tutorial.pdf`](lab4-real-robot/Tutorial.pdf)，了解接线、COM 口确认与安全注意事项。
2. 将脚本中的 `com` 改为实际串口（波特率保持 `250000`）。
3. 先运行 `goHome.py`，再运行 `test.py`。

> **安全提示：** 操作时须有人在急停按钮旁、有人在旁扶住机械臂。按下急停会立刻断电并释放舵机抱闸，机械臂可能在重力作用下下坠。

## 环境要求

| 环节 | 要求 |
| --- | --- |
| 三维建模 | SolidWorks（零件/装配体）；URDF 功能包由 SW2URDF 导出 |
| 仿真平台 | CoppeliaSim EDU |
| Python（实验二、三） | Python 3.10+，需 `numpy` 与 `coppeliasim-zmqremoteapi-client` |
| Python（实验四） | CPython 3.8–3.12（仓库提供对应版本的 `Robot` 预编译绑定） |
| ROS（可选） | catkin，用于 `display.launch` / `gazebo.launch` |

## 说明

* 实验报告为中文，源码保留原始文件名与注释。
* `lab1/solidworks/urdf/scara` 为较早的导出结果，`scara2` 为报告采用的最终版本。
* 发布版本已清理大体积压缩包与构建缓存（`.rar`、`__pycache__`、`build/`、Office 临时文件）。
* 本仓库仅供学习与参考，请遵守课程的学术诚信要求。
