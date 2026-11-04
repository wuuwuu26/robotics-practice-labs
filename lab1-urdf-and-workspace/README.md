# Lab 1 — SCARA URDF & Workspace Visualization

[English](#english) · [中文](#中文)

## English

Model a 4-joint SCARA arm in SolidWorks, export it as a URDF package with SW2URDF, then visualize its reachable workspace in CoppeliaSim.

**Contents**

| Path | Description |
| --- | --- |
| `solidworks/` | `base`, `arm1`, `arm2`, `link`, `gripper` parts + `装配体1.SLDASM` assembly |
| `solidworks/urdf/scara/` | First URDF export (reference) |
| `solidworks/urdf/scara2/` | Final catkin package used in the report |
| `coppeliasim/lab1.ttt` | Scene with the embedded Lua controller |
| `coppeliasim/figures/` | Workspace and joint-space plots |
| `report/` | Report in PDF, DOCX and Markdown |

**Model facts**

* 5 links, 4 joints: `joint1`/`joint2` revolute ±1.57 rad, `joint3` prismatic 0–0.15 m, `joint4` revolute ±1.57 rad; effort limit 10.
* Reachable workspace from the boundary scan (1122 points): outer radius 0.800 m, inner radius 0.566 m, 180° sector, z ∈ [0.20, 0.35] m.

**Run**

```bash
# ROS visualization (catkin workspace)
catkin_make && source devel/setup.bash
roslaunch scara2 display.launch
```

Open `coppeliasim/lab1.ttt` in CoppeliaSim and press *Run* to replay the boundary scan.

## 中文

在 SolidWorks 中完成四关节 SCARA 机械臂建模，用 SW2URDF 导出 URDF 功能包，并在 CoppeliaSim 中可视化其可达工作空间。

**目录说明**

| 路径 | 内容 |
| --- | --- |
| `solidworks/` | `base`、`arm1`、`arm2`、`link`、`gripper` 零件与 `装配体1.SLDASM` 装配体 |
| `solidworks/urdf/scara/` | 较早的 URDF 导出（参考） |
| `solidworks/urdf/scara2/` | 报告采用的最终 catkin 功能包 |
| `coppeliasim/lab1.ttt` | 含内嵌 Lua 控制脚本的场景 |
| `coppeliasim/figures/` | 工作空间与关节空间结果图 |
| `report/` | PDF、DOCX 与 Markdown 报告 |

**模型参数**

* 5 个连杆、4 个关节：`joint1`/`joint2` 转动 ±1.57 rad，`joint3` 移动 0–0.15 m，`joint4` 转动 ±1.57 rad；effort 限值 10。
* 边界扫描（1122 个路径点）得到的工作空间：外径 0.800 m、内径 0.566 m、张角 180°，高度 z ∈ [0.20, 0.35] m。

**运行**

```bash
# ROS 可视化（catkin 工作空间）
catkin_make && source devel/setup.bash
roslaunch scara2 display.launch
```

在 CoppeliaSim 中打开 `coppeliasim/lab1.ttt` 并点击 *Run* 即可复现边界扫描。
