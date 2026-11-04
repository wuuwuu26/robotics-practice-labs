# Lab 2 — Forward & Inverse Kinematics

[English](#english) · [中文](#中文)

## English

Kinematics of the ZJU-I 6-DOF desktop arm using a modified DH model. The end-effector orientation is expressed as **XY'Z' Euler angles**. The analytic inverse kinematics enumerates up to 8 branches; branches that violate joint limits are discarded, and the remaining branch with the smallest total joint motion is selected. Every group is verified in CoppeliaSim through the ZeroMQ remote API.

**Contents**

| Path | Description |
| --- | --- |
| `fk_verify/fk_config.py` | Scene path, connection settings, 5 joint-angle groups, base-frame transform |
| `fk_verify/fk_kinematics.py` | Euler-angle extraction and frame conversion |
| `fk_verify/fk_simlink.py` | CoppeliaSim link for forward-kinematics verification |
| `fk_verify/ik_analytic.py` | Analytic IK (up to 8 branches, limit filtering) |
| `fk_verify/ik_simlink.py` | CoppeliaSim link for inverse-kinematics verification |
| `fk_verify/group1.py … group5.py` | Forward-kinematics runs |
| `fk_verify/ik_group1.py … ik_group5.py` | Inverse-kinematics runs |
| `lab2_1.ttt` | CoppeliaSim scene |
| `report/` | Report in PDF and DOCX |

**Run**

1. Open `lab2_1.ttt` in CoppeliaSim and start the ZeroMQ remote API server on port `23000`.
2. Set `SCENE_PATH` in `fk_verify/fk_config.py` to your local scene path.
3. From `fk_verify/`:

```bash
python group1.py        # forward kinematics
python ik_group1.py     # inverse kinematics
python ik_analytic.py   # pure-math check, no simulator required
```

## 中文

针对 ZJU-I 六自由度桌面机械臂，采用改进 DH 法建立运动学模型，末端姿态用 **XY'Z' 欧拉角**表示。逆运动学采用解析法，最多枚举 8 组分支，剔除超出关节限位的解后，按关节运动量最小原则选取最终解。各组结果均通过 ZeroMQ 远程 API 在 CoppeliaSim 中验证。

**目录说明**

| 路径 | 内容 |
| --- | --- |
| `fk_verify/fk_config.py` | 场景路径、连接参数、5 组关节角、基座标系变换 |
| `fk_verify/fk_kinematics.py` | 欧拉角提取与坐标系换算 |
| `fk_verify/fk_simlink.py` | 正运动学仿真验证接口 |
| `fk_verify/ik_analytic.py` | 解析逆解（最多 8 分支、限位筛选） |
| `fk_verify/ik_simlink.py` | 逆运动学仿真验证接口 |
| `fk_verify/group1.py … group5.py` | 正运动学运行脚本 |
| `fk_verify/ik_group1.py … ik_group5.py` | 逆运动学运行脚本 |
| `lab2_1.ttt` | CoppeliaSim 场景 |
| `report/` | PDF 与 DOCX 报告 |

**运行**

1. 在 CoppeliaSim 中打开 `lab2_1.ttt`，启动 ZeroMQ remote API 服务（端口 `23000`）。
2. 将 `fk_verify/fk_config.py` 中的 `SCENE_PATH` 改为本地场景路径。
3. 在 `fk_verify/` 目录下执行：

```bash
python group1.py        # 正运动学
python ik_group1.py     # 逆运动学
python ik_analytic.py   # 纯数学校核，无需仿真器
```
