# Lab 4 — Real Robot Pick-and-Place

[English](#english) · [中文](#中文)

## English

Control of the physical ZJU-I desktop arm with Python. The `Robot` package contains prebuilt bindings (`Robot.cp*.pyd`) for CPython 3.8–3.12, and `scservo_sdk` is the Feetech servo communication library.

**Contents**

| Path | Description |
| --- | --- |
| `Tutorial.pdf` | Wiring, COM-port discovery, environment setup and safety rules |
| `demo/goHome.py` | Move the arm to its home pose |
| `demo/test.py` | Example trajectory planning and control |
| `demo/until.py` | Quintic curve planning helpers (two-point and via-point) |
| `demo/Robot/` | Prebuilt `Robot` Python bindings |
| `demo/scservo_sdk/` | Feetech servo SDK |

**Run**

1. Read `Tutorial.pdf` first.
2. Set `com` in the script to the actual port (e.g. `COM5`); keep the baud rate at `250000`.
3. Run `goHome.py` before `test.py`.

```bash
cd demo
python goHome.py
python test.py
```

> **Safety:** keep one person at the emergency stop and one person supporting the arm. The emergency stop cuts power and releases the servo brakes, so the arm can fall under gravity.

## 中文

使用 Python 控制 ZJU-I 实物桌面机械臂。`Robot` 包提供 CPython 3.8–3.12 的预编译绑定（`Robot.cp*.pyd`），`scservo_sdk` 为 Feetech 舵机通信库。

**目录说明**

| 路径 | 内容 |
| --- | --- |
| `Tutorial.pdf` | 接线、COM 口确认、环境配置与安全须知 |
| `demo/goHome.py` | 机械臂回零位 |
| `demo/test.py` | 轨迹规划与控制示例 |
| `demo/until.py` | 五次曲线规划工具（两点、过中间点） |
| `demo/Robot/` | `Robot` 预编译绑定 |
| `demo/scservo_sdk/` | Feetech 舵机 SDK |

**运行**

1. 先阅读 `Tutorial.pdf`。
2. 将脚本中的 `com` 改为实际串口（如 `COM5`），波特率保持 `250000`。
3. 先运行 `goHome.py`，再运行 `test.py`。

```bash
cd demo
python goHome.py
python test.py
```

> **安全提示：** 操作时须有人在急停按钮旁、有人在旁扶住机械臂。急停会断电并释放舵机抱闸，机械臂可能在重力作用下下坠。
