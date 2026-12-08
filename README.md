# Robotics Practice Labs

**English** | [简体中文](README.zh-CN.md)

Course projects for **Robotics I Intensive Training** at Zhejiang University. This repository collects the complete workflow of the course: from 3D CAD modeling and URDF description, to kinematics and trajectory-planning simulation in CoppeliaSim, and finally to pick-and-place control of a real desktop manipulator.

> The lab reports are written in Chinese. Code comments mix Chinese and English as in the originals.

## Screenshots

<p align="center">
  <img src="docs/images/lab1_workspace_scan.jpg" alt="SCARA arm scanning its reachable workspace in CoppeliaSim" width="49%">
  <img src="docs/images/lab3_pick.jpg" alt="ZJU-I arm picking a block in the pick-and-place simulation" width="49%">
</p>
<p align="center"><sub>Left: the SCARA arm tracing its reachable workspace (Lab 1). Right: the 6-DOF arm picking a block in the pick-and-place task (Lab 3).</sub></p>

<p align="center">
  <img src="docs/images/lab2_fk_verify.jpg" alt="Forward-kinematics verification of the 6-DOF arm in CoppeliaSim" width="60%">
</p>
<p align="center"><sub>Forward-kinematics verification of the ZJU-I arm in CoppeliaSim, with the joint angles and computed end-effector pose in the console (Lab 2).</sub></p>

## Labs at a glance

| Lab | Topic | Key tools | Report |
| --- | --- | --- | --- |
| [Lab 1](lab1-urdf-and-workspace/) | SCARA modeling, URDF export, workspace visualization | SolidWorks, SW2URDF, CoppeliaSim (Lua), Python | [PDF](lab1-urdf-and-workspace/report/lab1.pdf) |
| [Lab 2](lab2-kinematics/) | Forward / inverse kinematics of a 6-DOF arm | Modified DH, Python, CoppeliaSim + ZeroMQ | [PDF](lab2-kinematics/report/lab2_1.pdf) |
| [Lab 3](lab3-trajectory-planning/) | Pick-and-place trajectory planning through a dye pond | Quintic polynomial, Cartesian interpolation, DLS IK | [PDF](lab3-trajectory-planning/report/lab2_2.pdf) |
| [Lab 4](lab4-real-robot/) | Pick-and-place on a real ZJU-I manipulator | Python, Feetech servo SDK, real hardware | [Tutorial](lab4-real-robot/Tutorial.pdf) |

## Repository layout

```text
robotics-practice-labs/
├── lab1-urdf-and-workspace/
│   ├── solidworks/                  # SLDPRT parts + assembly
│   │   └── urdf/                    # scara (draft) and scara2 (final) ROS packages
│   ├── coppeliasim/                 # lab1.ttt scene, demo video, result figures
│   └── report/                      # PDF / DOCX / Markdown report
├── lab2-kinematics/
│   ├── fk_verify/                   # FK/IK verification scripts
│   ├── lab2_1.ttt                   # CoppeliaSim scene
│   └── report/
├── lab3-trajectory-planning/
│   ├── simulation/                  # ZMQ co-simulation framework + task planner
│   │   └── scene_scripts/           # Lua scripts embedded in the scene
│   ├── lab2_2.mp4                   # simulation recording
│   └── report/
└── lab4-real-robot/
    ├── Tutorial.pdf                 # hardware setup and safety notes
    └── demo/                        # goHome.py, test.py, until.py, Robot/, scservo_sdk/
```

## Lab 1 — SCARA URDF and workspace visualization

* Modeled a 4-joint SCARA arm (5 links: base, upper arm, forearm, lift shaft, gripper) in SolidWorks.
* Exported the model with the **SolidWorks to URDF Exporter** into catkin packages `scara` (first draft) and `scara2` (final).
* Joint layout: `joint1`/`joint2` revolute (±1.57 rad), `joint3` prismatic (0–0.15 m), `joint4` revolute (±1.57 rad); effort limit 10.
* Wrote a Lua script in CoppeliaSim that scans the joint-space boundary (1122 path points) to draw the reachable workspace: an annulus with outer radius **0.800 m**, inner radius **0.566 m**, **180°** sector, and height **0.20–0.35 m**.
* Recomputed the workspace analytically in Python/NumPy/Matplotlib to cross-check the simulation.

**Run the ROS visualization**

```bash
# inside a catkin workspace, after copying the package to src/
catkin_make
source devel/setup.bash
roslaunch scara2 display.launch   # RViz
roslaunch scara2 gazebo.launch    # Gazebo
```

**Run the CoppeliaSim part:** open `coppeliasim/lab1.ttt` and press *Run*; the Lua child script drives the arm and draws the trajectory.

![SCARA arm sweeping the reachable workspace, with the joint-velocity graph](docs/images/lab1_workspace_scan.jpg)

## Lab 2 — Forward and inverse kinematics

* Built a **modified DH** model of the ZJU-I 6-DOF desktop arm (7 frames, tool frame included).
* Forward kinematics: computed end-effector position and **XY'Z' Euler angles** for 5 joint-angle groups.
* Inverse kinematics: analytic solution enumerating up to 8 branches, filtered by joint limits, then the branch with the smallest total joint motion is selected.
* Verified every group in CoppeliaSim through the ZeroMQ remote API in stepping mode.

<p align="center">
  <img src="docs/images/lab2_fk_verify.jpg" alt="FK verification in CoppeliaSim" width="60%">
  <img src="docs/images/lab2_dh_frames.png" alt="Modified-DH frame assignment diagram" width="36%">
</p>
<p align="center"><sub>Left: forward-kinematics result verified in CoppeliaSim. Right: the modified-DH frame assignment used for the model.</sub></p>

**Run**

1. Open `lab2_1.ttt` in CoppeliaSim and start the ZeroMQ remote API server (port `23000`).
2. Set `SCENE_PATH` in `fk_verify/fk_config.py` to your local scene path.
3. Execute:

```bash
cd fk_verify
python group1.py        # forward kinematics, group 1 ... group5.py
python ik_group1.py     # inverse kinematics, pose 1 ... ik_group5.py
python ik_analytic.py   # pure-math analytic IK check (no simulator needed)
```

## Lab 3 — Pick-and-place trajectory planning

Task: carry four blocks (two cubes, two triangular prisms) from the start platform, through a dye pond where the motion must be a **straight line**, to the goal platform, and stack them.

* External Python scheduler + module controllers over **ZeroMQ remote API** in stepping mode.
* **DLS (damped least squares)** numerical IK with multi-start seeds, joint-limit filtering and solution continuity along the path.
* **Quintic polynomial** trajectories for free-space segments and **Cartesian linear interpolation** inside the pond.
* Deterministic environment randomization by group number, with per-group planning caches (`.npz`) for fast replays.

<p align="center">
  <img src="docs/images/lab3_pick.jpg" alt="Suction cup gripping a block at the start platform" width="49%">
  <img src="docs/images/lab3_place.jpg" alt="Arm carrying a block toward the goal platform" width="49%">
</p>
<p align="center"><sub>Left: picking a block from the start platform. Right: carrying it to the goal platform. Both run at 20 Hz stepping with ZMQ remote API.</sub></p>

Continuous pick-and-place in CoppeliaSim (a related ZJU-I slot-based task, recorded from the simulator):

<p align="center">
  <img src="docs/images/lab3_traj_sim.gif" alt="Pick-and-place trajectory planning in CoppeliaSim" width="68%">
</p>

**Run**

1. Open `simulation/lab2_2.ttt` and start the ZeroMQ remote API server (port `23000`).
2. `cd simulation && python task23_pick_place.py [group]`

Useful flags: `--dry-run` (plan only), `--replan` (ignore cache), `--pond-slow=K` (slow down inside the pond).

## Lab 4 — Real robot pick-and-place

Control of the physical ZJU-I arm through the `Robot` Python bindings and the Feetech `scservo_sdk`.

1. Read [`Tutorial.pdf`](lab4-real-robot/Tutorial.pdf) for wiring, COM-port discovery and safety rules.
2. Set the correct `com` value in the scripts (baud rate stays `250000`).
3. Run `goHome.py` first, then `test.py`.

> **Safety:** always keep one person at the emergency stop and one person supporting the arm. Pressing the emergency stop cuts power and releases the servo brakes, so the arm may fall.

## Environment

| Component | Requirement |
| --- | --- |
| CAD | SolidWorks (parts/assembly), SW2URDF exporter for the URDF packages |
| Simulation | CoppeliaSim EDU |
| Python (Labs 2–3) | Python 3.10+ with `numpy` and `coppeliasim-zmqremoteapi-client` |
| Python (Lab 4) | CPython 3.8–3.12 (prebuilt `Robot` bindings are provided for these versions) |
| ROS (optional) | catkin, for `display.launch` / `gazebo.launch` |

## Notes

* Reports are in Chinese; source files keep their original naming and comments.
* `lab1/solidworks/urdf/scara` is the earlier export and `scara2` is the version used in the report.
* Large archives and build caches (`.rar`, `__pycache__`, `build/`, Office temp files) were removed from the published copy.
* This repository is shared for learning and reference. Please follow your course's academic-integrity rules.
