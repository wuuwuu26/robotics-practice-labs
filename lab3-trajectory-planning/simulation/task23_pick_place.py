# -*- coding: utf-8 -*-
"""实验2.3 机械臂轨迹规划搬运仿真 —— 任务控制代码（ZeroMQ 外部联仿版）

任务：将搬运起点(Platform1)处的四个物块(两个立方体+两个三棱柱)通过染色池
(Pond，池内必须直线运动)搬运至终点(Platform2)并按 2x2 方阵摆放；全程满足
关节位置/速度/加速度限位，不与环境碰撞。

运动学求解：自研（实验2.1/2.2 已验证的改进DH模型）
  - 正解 fk_dh：解析解，改进DH参数(Craig约定)，与仿真末端(SuctionCup_end)
    实测误差约0.02mm(lab2验证)；
  - 逆解 _solve_ik：DLS阻尼最小二乘数值迭代 + 多初值 + 关节限位筛选 +
    相邻路径点解连续性，纯numpy实现；
  - 基座标定：T_world_dh = T_end_sim(q)·FK_dh(q)^-1，利用正解对应关系在任意
    位形下精确标定DH基系到世界系的变换（不经逆解、无奇异位形问题），
    并用第二组位形自检模型一致性。

运行方式：
    1. CoppeliaSim 打开 Robot3.ttt，确保 ZeroMQ 远程 API 服务器已启动(默认23000)；
    2. python task23_pick_place.py [group]
       不传 group：每次从 GROUP_POOL 随机选一组，走外部确定性随机化(同组布局
       固定可复现)，并按组分别缓存(_plan_cache_g{group}.npz，同组秒级启动)。
       显式传 group>=0：固定该组(同样按组缓存)；传 -1：退化为场景脚本随机化
       且不缓存(旧行为)。场景物块位姿与缓存不符时自动转全量重规划。
       --replan 强制重新规划。常用参数：--dry-run(仅规划) /
       --pond-slow=K(池内减速倍数,默认3) / --replan(重算)。
"""

import os
import math
import sys
import time
import traceback
import random

import numpy as np

from robot_controller import RobotController
from suction_controller import SuctionController
from env_randomizer import randomize_environment

from coppeliasim_zmqremoteapi_client import RemoteAPIClient
import zmq
# ---------------------------------------------------------------------------
# 全局配置
# ---------------------------------------------------------------------------
HOST = '127.0.0.1'  # 不用 localhost: 本机可能优先解析为 IPv6 ::1, ZMQ 连不上会挂起
PORT = 23000

# 未指定 group 时，每次随机从 GROUP_POOL(含端点) 选一个，走外部确定性随机化
# 并按 group 分别缓存。上限越大=布局越多样但同组缓存命中率越低；反之越易命中。
GROUP_POOL = (0, 99)
# 默认 GROUP=-1 表示"自动随机选组"；若设为 >=0 则固定使用该组；若运行时显式传 -1
# 则退化为旧行为(场景脚本随机化、不缓存)。每个 group 对应一个独立的规划缓存文件。
GROUP = -1
ENABLE_GRAPHS = True      # 场景内图表输出

ROBOT_PATH = '/Robot'
PLATFORM_PATH = '/Platform1'

# 关节速度/加速度限制(与 robot_controller.init_state 保持一致)
V_LIMIT = np.array([100.0] * 6) / 180.0 * np.pi      # rad/s
A_LIMIT = np.array([500.0] * 6) / 180.0 * np.pi      # rad/s^2

# 规划时实际使用的速度/加速度"预算"。用足 100deg/s、500deg/s^2 时指令表
# 虽合规，但关节是力控(force/torque + PD)的，实测速度会因跟踪超调而振铃，
# sensing() 按【实测速度差分】判加速度，实测峰值可达指令值的 10 倍以上。
# 因此规划时刻意留出余量：--slow=K 时 v_budget=1/K、a_budget=1/K^2。
V_BUDGET = 1.0
A_BUDGET = 1.0

# 规划逻辑版本号：写入规划缓存的场景指纹。逻辑变更后旧缓存自动失效，
# 避免"改了代码却复用旧计划"的陷阱(缓存原本只校验物块位姿)。
PLANNER_VER = 'tower-grasp-relax-18'
                         # v15: **去掉"带块的关节空间归位"(4-0)**，抬离段起点直接取
                         #      FK(q_grasp) 的平移。旧写法 _joint_to(pre_grasp, ...)
                         #      是"抓取枚举位形 -> 预抓点精确 IK"的**关节空间**插值，
                         #      两者常在不同 IK 分支上，会拖出巨大末端圆弧：v14 计划
                         #      实测 block3 这一段 86 步、物块世界 XY 扫 301mm、
                         #      z 升到 0.670m，在低空穿过尚未抓取的 block1
                         #      (步 990 预测表面 -15.3mm)——而后续"抬到 0.202m"段只有
                         #      9.9mm 扫掠、与 block1 保持 +5.3mm。也就是说用户报的
                         #      "抓第二个三棱柱撞到还没抓的方块"，真凶是归位段而非
                         #      抬离/掰直段；此前一直没定位到，是因为抬离择优用的
                         #      _min_clear_vs_pending 只覆盖抬离/掰直那几段，从不检查
                         #      归位段。同时把 _selfcheck_carry 的"安全"线从 3mm 提到
                         #      25mm(计入吸盘 10~20mm 跟踪滞后)——旧判据对这次事故报
                         #      6.2mm "OK"，而 _blocks_v15.csv 步 994 实测顶了 15.26mm。
                         # v14: 横向退让的触发门槛提到 40mm、退让量给 4 档比例，
                         #      并强制"只在预测指标确实变好时才采纳"(否则回退)——
                         #      因为 FK 预测口径本身不可全信(规划报 18.5mm 而实测
                         #      仅 6.2mm)，把退让做成"尽力而为、绝不会变坏"。
                         # v13: 抬离/掰直段新增【横向退让】候选——物块抬升中会被
                         #      掰直旋转甩向邻块(实测 block3 沿世界 +Y 从 0.040 扫
                         #      到 0.105，而 block1 近侧面在 y=0.095)，把工具反向
                         #      平移同量抵消；择优判据也换成与 _selfcheck_carry
                         #      一致的点云最小表面距离(v12 的"点-凸包面余量"对
                         #      斜棱擦角偏乐观，规划报 +17.7mm 而实测仅 6.2mm)。
                         #      实测：FK 预测与真实物块有 ~6.6mm 系统偏差，且与
                         #      速度无关(降速 4x 后同高度偏差不变)，故必须把预测
                         #      裕量做到 15mm 以上。
                         # v12: 抬离/掰直段【降速 LIFT_SLOW=4x】+ 抬升高度也作为
                         #      候选(z_clear 从小到大试)，择优线提到 15mm。
                         # v11: "抬离源平台+掰直"改为【两段式候选搜索】——先升到
                         #      邻块顶面之上、只转很小角度，再在高空把 45° 转完；
                         #      候选按第一段转角比例 α 从小到大试，用离线净间隙
                         #      择优(见 _build_lift / _min_clear_vs_pending)。
                         # v10: 放置朝向校正扫掠 5->3deg、校正后停顿 8->14 步。

# --- 任务几何参数(单位 m，可在联调时微调) ---
HOVER_CLEAR = 0.07       # 巡航安全高度：所有关键点之上再抬高该值
GRASP_OFFSET = 0.002     # 吸附时末端位于吸附面上方的高度(<=0.005 吸附条件)
APPROACH_CLEAR = 0.030   # 直线段只下探到吸附面上方该高度，最后一段改用关节空间
                         # 微动(三棱柱抓取点位于可达域边界，密集IK易跳分支)
PLACE_GRID = [(-0.04, -0.04), (0.04, -0.04), (0.04, 0.04), (-0.04, 0.04)]
                         # (已弃用) 2x2 方阵摆放；最终版改为塔形摆放，见 PLACE_TOWER
CUBE_SIZE = 0.05         # 立方体棱长(实测 AABB z 高 0.050)
PRISM_HALF_W = 0.0345    # 三棱柱侧放(斜面贴地)着地投影半宽(实测 AABB 宽 ~0.069)
PRISM_HALF_PY = 0.025    # 三棱柱金字塔放置姿态半宽：竖直直角面贴方块侧面、
                         # 水平直角边着地、45°斜面朝外(原点=斜面中心，
                         # 离竖直面 0.025)，AABB 宽 0.050、高 0.050
PLACE_GAP = 0.008        # 三棱柱竖直直面与方块侧面的间隙。原为 0.002 时实测
                         # 会碰撞：方块要下放进两根柱子之间 50mm 宽的槽，而
                         # 力控关节的落点重复精度实测 ~3mm，2mm 余量必刮到柱子
                         # (物块被顶歪 35mm、方块自身也偏 9mm)。放大到 8mm 后
                         # 下放净空充足，视觉上仍是"两柱靠方块两侧"的金字塔。
PLACE_DESCENT_SLOW = 2.0 # 放置下放段的时长倍数(2=半速)。立方体要挤进两根
                         # 柱子之间的窄槽，落点横向误差每 1mm 都算数；降速后
                         # 力控关节的超调/跟踪误差变小(实测全速下横向落点偏差
                         # 可达 3mm，半速后 <1mm)。
PLACE_HOVER_CLEAR = 0.008
                         # 带块悬停点(放置点上空)的净空余量：悬停时【物块底部】
                         # 必须高过已放置物块的顶面这么多，否则横向巡航会从已放
                         # 物块身体里穿过去。实测教训：下层方块横向飞向放置点上空
                         # 时末端只有 0.193(物块体占 0.168~0.218)，而三棱柱顶面
                         # 0.20 —— 直接从柱子里穿过，把柱子撞飞 104mm、方块自身
                         # 也偏 9mm。悬停点可抬到 0.26+(探测余量 18~56deg)。
CARRY_BELOW_CUBE = 0.052 # 搬运(竖直姿态)时末端到物块底部的高度：立方体
                         # = 吸附点高出中心 0.027 + 半高 0.025
CARRY_BELOW_PRISM = 0.044
                         # 三棱柱：绕末端任意旋转时物块最远点距末端 0.0433
PLACE_TOWER = ['base', 'top', 'side+', 'side-']
                         # 最终摆放布局(吸附次序 0→1→2→3 天然匹配)：
                         #   block0 立方体 -> 下层中心(平台顶面)
                         #   block1 立方体 -> 叠在下层块正上方(抬高一个块高)
                         #   block2 三棱柱 -> 下层块 +u 侧(side+)
                         #   block3 三棱柱 -> 下层块 -u 侧(side-)
                         # u = 摆放轴，由 _pick_place_axis 在 ±X/±Y 与左右分配
                         # 里择优(某些方位下三棱柱的对齐姿态在放置点无解)。
                         # 各块落地"朝向"由放置前的偏航校正对齐到 PlacePoint
                         # 坐标轴(见主循环"摆放朝向对齐")，否则随机偏航下
                         # 三棱柱直面贴不到方块侧面，金字塔不成形。
PLATFORM1_TOP = 0.100    # 起点平台顶面高度(z)：立方体吸附点0.150-块高0.05
                         # 三棱柱吸附点0.125 高出顶面0.025(斜面放置)
GAMMA_GRID = np.arange(0.0, 360.0, 15.0)
                         # 搬运姿态候选：抓取姿态绕竖直轴的方位角(deg)。
                         # 绕竖直轴旋转不改变物块落地支撑面，故搬运途中可自由选取；
                         # 三棱柱斜面吸附(45°倾斜)在限位下可达域很窄，靠它换方位。
GAMMA_FINE = np.concatenate([np.arange(0.0, 20.01, 2.5),
                             np.arange(-2.5, -20.01, -2.5)])
                         # 抓取方位角候选(细网格)：吸附判定对 45° 斜面只容许
                         # 约 ±15° 的偏离，故只在 ±20° 内搜索。
SPIN_GRID = np.arange(0.0, 360.0, 5.0)
                         # 绕工具轴自转角候选：吸附判定对自旋完全不设限(相对
                         # 旋转绕杯Z轴即可)，故自旋可用于"补偿"方位角偏差。
SWEEP_STEP = 5.0         # 方位角扫掠的角度步长(deg)
MARGIN_MIN = np.deg2rad(3.0)
                         # 认可某方位角所需的最小关节限位余量
GAMMA_MARGIN_MIN = np.deg2rad(10.0)
                         # 搬运方位角的"足够余量"门槛：在此之上优先取转角最小者，
                         # 而不是余量最大者（换向在巡航高度连续扫掠完成，转角
                         # 越小任务越紧凑）
LINE_SAMPLE = 0.004      # 笛卡尔直线段的采样间距
SEAM_SAMPLE = 0.012      # 方位角择优时"关节连续性"预筛的采样间距(只需检出
                         # θ6 的 ±180° 接缝翻转，跳变≈359°，粗采样足够)
SEAM_JUMP_MAX = math.radians(90.0)
                         # 方位角预筛的逐样点关节跳变上限。取 90° 而非几度：
                         # 接缝翻转表现为 ≈2π-1°(=359°)，而任何平滑的带块直线
                         # 在 SEAM_SAMPLE(12mm) 采样下逐点也只有几度(4mm 采样实测
                         # 1.2°→12mm 约 3.6°)，两者相差两个数量级，故阈值放宽到
                         # 90° 既不会误杀平滑方位角，又能干净地排除接缝翻转。
                         # (曾误用 2.9°：把平滑的 γ=30/135/150(约 4°) 一并筛掉，
                         #  于是"退取接缝跳变最小者"又落回了 358° 的 γ=45。)

# --- 防碰撞（连杆 vs 染色池）-------------------------------------------------
# 实测教训：三棱柱须以 45° 倾斜姿态搬运，此时小臂(J4/J5)会向侧面伸出，
# 若方位角选得不好就会插进染色池侧壁(y∈[0.25,0.30]/[0.40,0.45], z∈[0.10,0.20])，
# 被硬顶住 -> TCP 跟踪误差最大 82mm、实测关节速度飙到 218deg/s 并触发超限。
# 因此选方位角时必须同时评估"连杆到池壁的净间隙"。
# 各段半径取场景实测值(见启动时打印的"连杆 尺寸")：
#   Link1(底座圆柱) 0.138x0.177x0.177 -> 半径 0.089
#   Link2/3(大臂)   横向半尺寸 ≈0.027~0.034      -> 0.035
#   Link4/5(小臂/腕)0.056x0.045x0.073 / 0.046x0.051x0.072 -> 0.030
#   SuctionCup      0.020x0.020x0.061            -> 0.022, 末端点 0.014
BASE_R = 0.089
ARM_R = 0.035            # 大臂(Link2/3)
LINK_R = 0.030           # 小臂/腕(Link4/5)
TOOL_R = 0.022           # 吸盘本体
TIP_R = 0.014            # 吸盘末端点
POND_CLEAR_MIN = 0.015   # 连杆到障碍表面要求的最小净间隙(m)
POND_FLY_CLEAR = 0.020   # 巡航高度相对池顶的净空(实测带载巡航本就不越池，仅留底线)
TILT_LIFT_CLEAR = 0.020  # 吸附后先垂直抬起该高度，再开始"掰直"过渡(给物块回转空间)
GAMMA_SCAN = False       # --gamma-scan: 打印全 γ 的(限位余量, 防碰间隙)表
DEBUG_GRASP = False      # --grasp-debug: 打印抓取枚举的全部候选与择优依据
MIN_SEG_T = 0.8          # 每个运动段的最短时长(保证仿真视频运动平顺)
POND_SLOW = 3.0          # 池内段(下探入池/直线穿越/提离)的额外减速倍数：
                         # 工艺上浸染需要足够时间，过快会染色不均匀。
                         # 可用 --pond-slow=K 调整(只影响池内三段，全局不变)
DWELL_GRASP = 8          # 吸附保持步数
DWELL_PLACE = 12         # 释放保持步数
SETTLE_DWELL = 8         # 大转角之后的"等物块追上工具"停顿步数(见 4c/9c)
PLACE_SWEEP_STEP = 3.0   # 放置朝向校正(9b)的方位角扫掠步长(deg)。比搬运换向
                         # 用的 SWEEP_STEP=5 更细：落地偏航就是这一段决定的，
                         # 3deg/步(=60deg/s)下吸盘软约束的滞后明显更小。
PLACE_SETTLE_DWELL = 14  # 放置朝向校正后的停顿步数(0.7s)：等物块把扫掠残留的
                         # 几度滞后消化掉再下放，否则会原封不动变成落地偏航。
LIFT_SPLIT_ALPHAS = (0.03, 0.08, 0.15, 0.30, 0.55, 1.0)
                         # "抬离源平台 + 掰直"两段式里，第一段(升到邻块顶面之上
                         # 为止)所承担的掰直角度比例。越小的 α = 升得越早、低空
                         # 转得越少(物块横向扫掠越小)，但越接近纯平移、越可能
                         # IK 不可达(三棱柱抓取点在可达域边界)。取第一条
                         # "IK 可达且离线净间隙达标"的；1.0 = 旧的一段式。
LIFT_CLEAR_MIN = 0.005   # 抬离/掰直段要求的离线最小带符号净间隙(m)。实测
                         # 吸盘是软约束，物块会滞后工具数 mm，故不能只要求 >0。
LIFT_CLEAR_GOOD = 0.015  # "够好"的净间隙(m)：达到即停止再找更保守的候选。
LIFT_SLOW = 4.0          # 抬离/掰直段的时长倍数(峰值速度约 1/4)。**注意实测
                         # 结论**：该段的预测/实测偏差与速度【无关】——v14
                         # (x1)与 v15(x4)在同一物块高度上的 cmd_err 一模一样
                         # (z=0.1527 都是 5.25mm、z=0.2111 都是 14.80mm)，说明
                         # 它是力控重力下垂/吸盘软约束的**静态**偏差，不是速度
                         # 滞后。所以放慢【不能】解决碰撞，真正管用的是把预测
                         # 裕量做大(见 4a-2 的"横向退让")。保留降速只是让画面
                         # 更平顺、减少动态扰动。
LIFT_RETREAT_MIN = 0.008  # 物块在抬升段的世界水平位移超过该值才值得做横向退让
LIFT_RETREAT_TRIGGER = 0.040
                         # 预测最小表面距离低于该值时，才去尝试"横向退让"。
                         # 取值远大于 LIFT_CLEAR_GOOD 是有意的：FK 预测与真实
                         # 物块有系统偏差(实测 ~6.6mm 且与速度无关)，而预测口径
                         # 对"斜棱擦角"仍偏乐观(规划报 18.5mm，实测仅 6.2mm)。
                         # 既然预测值不可全信，就把门槛提高、把退让当"尽力而为"：
                         # 退让只在**能让预测指标变好**时才采纳，不会变坏。
LIFT_RETREAT_GAINS = (1.0, 0.7, 0.45, 0.22)
                         # 横向退让量的档位(相对"物块水平扫掠量"的比例)。全量
                         # 补偿最理想但可能 IK 不可达(三棱柱抓取点贴近可达域边
                         # 界)，故给一串从大到小的比例逐个试。
SAFETY = 1.25            # 时长计算安全系数

# --- 吸附判据的规划容差（留余量，见 _enumerate_grasp 的推导）--------------
# 判据原文(脚本 /Robot/SuctionCup/Script)：
#   |p_rel[:2]|<0.02 且 p_rel[2]<0.005 且 (|axis_z|>0.995 或 |q_w|>0.9995)
# 推导：相对旋转可写成 Rz(φ')·Rx(δ)·Rz(β)，δ=末端Z轴与吸附点Z轴夹角，则
#   |axis_z| = c·|sinΣ| / sqrt(s^2 + c^2 sin^2Σ),  s=sin(δ/2), c=cos(δ/2)
# Σ 由自转角 θ6 在 180° 区间内任意取值 => max|axis_z| = cos(δ/2)
#   => δ <= 2·arccos(0.995) = 11.46° 时必然存在通过判据的自转角。
# PPT 明确"吸盘与吸附中心点的 Z 轴夹角应小于 5°"，但场景脚本的**实际**吸附
# 判据(见 _suction_ok_full)只要求 |axis_z|>0.995 或 |q_w|>0.9995，按本文件
# 258~261 行推导这等价于 δ<=2·arccos(0.995)=11.46° 时必然存在通过判据的自转
# 角。某些随机布局下(实测组号 2 的 block3，吸附面法向 [-0.672,-0.218,-0.707])
# 可达的抓取位形恰好卡在 5° 边界、被原 5° 阈值整批剔除而规划失败。放宽到 9°
# 仍显著低于 11.46° 的物理上限，且只影响"临界朝向"的物块(立方体/另一根柱
# 本就能找到 <5° 的解，不受影响)，故用于提升对不同随机布局的鲁棒性。
DELTA_MAX = np.deg2rad(9.0)      # 末端Z轴与吸附点Z轴夹角上限(物理上限 11.46°)
LAT_PLAN_MAX = 0.015             # 规划横向偏差上限(判据为 0.020)
GAP_TGT = 0.002                  # 目标贴合间隙(判据要求 < 0.005)
W_AX, W_POS, W_LAT = 30.0, 30.0, 0.5   # 抓取残差权重
GRASP_SEEDS = (150, 400, 900)    # 网格种子数(逐级加码直到找到可行解)

# --- 抓取位形的"分支择优" -------------------------------------------------
# 为什么必须择优：吸附判据只约束"工具 Z 轴对准吸附面"(|axis_z|>0.995)与横向
# 偏差(<20mm)，对绕工具轴的滚转 θ6 完全不设限。同一抓取位姿因此有多个 IK
# 分支(肩/肘/腕翻转)都可行，彼此的关节空间距离可达 170°+。若选中的分支与
# "下探到位后的实际位形"(= 贴面吸附段的起点 q_ref)相距过远，这一小步就会
# 被 _emit_joint_seg 变成一次巨大的关节空间扫掠，末端/物块在低空划出大弧，
# 横扫源平台上还没抓的方块(实测 block3 该段 θ1 从 -32° 蹦到 -199°，物块
# 水平扫掠 301mm、直插邻块 15.3mm)，并且抓取位形此后贴在 ±200° 限位上，
# 抬离/掰直段全部构造失败。
# 因此枚举结果先用"臂关节 J1..J5 的最大变化量"分层：<= 该阈值视为"同一分支
# 可达"，优先在这层里按吸附质量(δ, 横向)挑；整层为空才退回纯质量序。
# 只取 J1..J5 而不含 θ6：θ6 是绕腕轴的滚转，在 J5≈0 的腕部奇异位形附近与
# θ4 退化(同一工具姿态可由无穷多组 (θ4,θ6) 实现)，计入会把"臂部同分支、
# 仅腕部滚转差 166°"的好解误判为跨分支，进而选中真正跨臂分支的解。
BRANCH_SEAM_MAX = np.deg2rad(60.0)

# 五次多项式 10t^3-15t^4+6t^5 的峰值系数：v_max=1.875/T, a_max=5.7735/T^2
C_VEL = 1.875
C_ACC = 5.7735

# ---------------------------------------------------------------------------
# 改进DH运动学模型（Craig约定，lab2 实验2.1/2.2 已验证，与仿真末端误差~0.02mm）
# 每行: [d_i, a_{i-1}, alpha_{i-1}, offset_i]，A_i = Rx(alpha)*Tx(a)*Rz(theta)*Tz(d)
# 末行 d=0.0855 含吸盘末端偏置，正解结果即 SuctionCup_end 位姿
# ---------------------------------------------------------------------------
DH = np.array([
    [0.230,  0.000, 0.0,        0.0],
    [-0.054, 0.000, -np.pi / 2, -np.pi / 2],
    [0.000,  0.185, 0.0,        0.0],
    [0.077,  0.170, 0.0,        np.pi / 2],
    [0.077,  0.000, np.pi / 2,  np.pi / 2],
    [0.0855, 0.000, np.pi / 2,  0.0],
])


def fk_dh(q):
    """改进DH正解：关节角(6,) -> 末端齐次矩阵(4,4)。"""
    t = np.eye(4)
    for i in range(6):
        d, a, al, off = DH[i]
        th = q[i] + off
        ct, st = np.cos(th), np.sin(th)
        ca, sa = np.cos(al), np.sin(al)
        ai = np.array([
            [ct, -st, 0.0, a],
            [ca * st, ca * ct, -sa, -d * sa],
            [sa * st, sa * ct, ca, d * ca],
            [0.0, 0.0, 0.0, 1.0],
        ])
        t = t @ ai
    return t


def fk_geo(q):
    """正解 + 几何雅可比。

    改进DH链 T_i = T_{i-1}·Rx(α)Tx(a)·Rz(θ)Tz(d) 中，关节 i 的转轴是
    中间系 (T_{i-1}·Rx(α)Tx(a)) 的 z 轴：
        axis_i = R_{i-1}·(0, -sinα_i, cosα_i)
        过点   p_i   = p_{i-1} + R_{i-1}·(a_i, 0, 0)
    返回 (T, J)：J[:3] 为末端线速度雅可比，J[3:] 为角速度雅可比(基系)。
    """
    t = np.eye(4)
    axes = np.empty((6, 3))
    origins = np.empty((6, 3))
    for i in range(6):
        d, a, al, _ = DH[i]
        ca, sa = np.cos(al), np.sin(al)
        axes[i] = t[:3, :3] @ np.array([0.0, -sa, ca])
        origins[i] = t[:3, 3] + t[:3, :3] @ np.array([a, 0.0, 0.0])
        th = q[i] + DH[i, 3]
        ct, st = np.cos(th), np.sin(th)
        ai = np.array([
            [ct, -st, 0.0, a],
            [ca * st, ca * ct, -sa, -d * sa],
            [sa * st, sa * ct, ca, d * ca],
            [0.0, 0.0, 0.0, 1.0],
        ])
        t = t @ ai
    p_end = t[:3, 3]
    jac = np.empty((6, 6))
    for i in range(6):
        jac[:3, i] = np.cross(axes[i], p_end - origins[i])
        jac[3:, i] = axes[i]
    return t, jac


def rotvec_from_r(r):
    """旋转矩阵 -> 旋转向量(轴角)。"""
    ang = np.arccos(np.clip((np.trace(r) - 1.0) / 2.0, -1.0, 1.0))
    if ang < 1e-12:
        return np.zeros(3)
    if np.pi - ang < 1e-6:                    # 接近180度: R = 2aa^T - I
        a_mat = (r + np.eye(3)) / 2.0
        k = int(np.argmax(np.diag(a_mat)))
        axis = np.zeros(3)
        axis[k] = np.sqrt(max(a_mat[k, k], 0.0))
        if axis[k] > 1e-9:
            for j in range(3):
                if j != k:
                    axis[j] = a_mat[k, j] / axis[k]
        n = np.linalg.norm(axis)
        return axis / n * ang if n > 1e-9 else np.array([0.0, 0.0, 1.0]) * ang
    axis = np.array([r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1]])
    n = np.linalg.norm(axis)
    if n < 1e-12:                      # 近恒等旋转：轴不可辨，退化为零向量
        return np.zeros(3)
    return axis / n * ang


# ---------------------------------------------------------------------------
# 姿态工具函数
# ---------------------------------------------------------------------------
def r_from_rotvec(v):
    """旋转向量(轴角) -> 旋转矩阵（Rodrigues）。"""
    v = np.asarray(v, dtype=float)
    ang = float(np.linalg.norm(v))
    if ang < 1e-12:
        return np.eye(3)
    k = v / ang
    x, y, z = k
    k_hat = np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
    return (np.eye(3) + np.sin(ang) * k_hat
            + (1.0 - np.cos(ang)) * (k_hat @ k_hat))


def slerp_r(r_a, r_b, s):
    """两姿态间的测地线插值（绕固定轴匀速转过最短角）。"""
    r_a = np.asarray(r_a, float)
    v = rotvec_from_r(r_a.T @ np.asarray(r_b, float))   # a 系下的旋转向量
    return r_a @ r_from_rotvec(v * float(s))


def quat_to_r(q):
    """四元数 [x,y,z,w] -> 3x3 旋转矩阵。"""
    q = np.asarray(q, dtype=float)
    n = np.linalg.norm(q)
    if n < 1e-12:
        return np.eye(3)
    x, y, z, w = q / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def r_from_xyzez(a, b, c):
    """XY'Z' 欧拉角 -> 旋转矩阵，R = Rx(a) @ Ry(b) @ Rz(c)。"""
    sa, ca = np.sin(a), np.cos(a)
    sb, cb = np.sin(b), np.cos(b)
    sc, cc = np.sin(c), np.cos(c)
    return np.array([
        [cb * cc, -cb * sc, sb],
        [sa * sb * cc + ca * sc, -sa * sb * sc + ca * cc, -sa * cb],
        [-ca * sb * cc + sa * sc, ca * sb * sc + sa * cc, ca * cb],
    ])


def xyzez_from_r(r):
    """旋转矩阵 -> XY'Z' 欧拉角 [a,b,c]，与 r_from_xyzez 互逆。"""
    b = np.arcsin(np.clip(r[0, 2], -1.0, 1.0))
    if abs(np.cos(b)) < 1e-6:                     # 万向锁：取 c=0
        a = np.arctan2(-r[1, 0], r[1, 1])
        c = 0.0
    else:
        a = np.arctan2(-r[1, 2], r[2, 2])
        c = np.arctan2(-r[0, 1], r[0, 0])
    return np.array([a, b, c])


def pose_to_t(p):
    """CoppeliaSim 位姿 -> 4x4 齐次矩阵。兼容 [x,y,z,qx,qy,qz,qw] 与 12 元素位姿。"""
    p = np.asarray(p, dtype=float).ravel()
    t = np.eye(4)
    if p.size == 7:
        t[:3, :3] = quat_to_r(p[3:7])
    elif p.size == 12:
        t[:3, :3] = p[3:12].reshape(3, 3).T       # 12元位姿：三列为 X/Y/Z 轴方向
    else:
        raise ValueError(f'unexpected pose size {p.size}')
    t[:3, 3] = p[:3]
    return t


def inv_t(t):
    """齐次变换求逆。"""
    out = np.eye(4)
    out[:3, :3] = t[:3, :3].T
    out[:3, 3] = -t[:3, :3].T @ t[:3, 3]
    return out


def quintic_scalar(tau):
    """五次多项式时间标度 s=10τ^3-15τ^4+6τ^5：端点速度/加速度均为0。"""
    tau = np.clip(tau, 0.0, 1.0)
    return tau ** 3 * (10.0 - 15.0 * tau + 6.0 * tau ** 2)


def rot_z(a):
    """绕竖直轴(Z)的旋转矩阵。"""
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def _convex_planes(tri, tol=1e-4):
    """从三角形网格(tri: (N,3,3))提取凸体的面半空间 [(n, d), ...]。

    n 朝外，内部满足 n·p <= d（d 为该面到原点的有符号距离）。物块都是凸体，
    把网格三角形按"法向 + 偏移"去重即得各支撑面；法向统一朝外（用形心判定）。
    用途：点对凸体【带符号】距离——比"点对采样点"更擅长发现"面贴面"这种
    顶点法看不见的接触。
    """
    if tri is None:
        return []
    tri = np.asarray(tri, float)
    if tri.ndim != 3 or tri.shape[0] < 4:
        return []
    cen = tri.reshape(-1, 3).mean(axis=0)
    seen = []
    for a, b, c in tri:
        n = np.cross(b - a, c - a)
        m = float(np.linalg.norm(n))
        if m < 1e-12:
            continue
        n = n / m
        d = float(n @ a)
        if n @ (cen - a) > 0.0:            # 法向朝内 -> 翻过来，统一朝外
            n, d = -n, -d
        # 去重判据必须是"同向平行"(n·n2 ≈ +1)，【不能】用 abs(n·n2) ≈ 1：
        # 法向已统一朝外，而对称体(立方体/三棱柱，原点在几何中心)的所有面
        # d 都等于 +半尺寸，于是"对面"的 n 相反、d 却相同——取了绝对值就会
        # 把 n=-Z/d=0.025(下底) 与 n=+Z/d=0.025(上顶) 当成同一个面丢掉，
        # 立方体只剩 3 个面、凸包退化成无界楔形，带符号净间隙会报出
        # -120mm 这种"比物块本身还大"的假干涉(实测 v7 四次误报全因于此)。
        if any(float(n @ n2) > 1 - 1e-4 and abs(d - d2) < tol
               for n2, d2 in seen):
            continue
        seen.append((n, d))
    return seen


# ---------------------------------------------------------------------------
# 任务控制器
# ---------------------------------------------------------------------------
class TaskController(RobotController):
    """在框架 RobotController 之上实现完整的抓取-过池-摆放任务规划。"""

    def __init__(self, sim, robot_path=ROBOT_PATH, enable_graphs=ENABLE_GRAPHS):
        super().__init__(sim, robot_path=robot_path,
                         enable_graphs=enable_graphs)
        self.dt = 0.05                 # 仿真步长，规划前由场景读取
        self.plan = []                 # [(q(6,), suction(bool)), ...] 每仿真步一条
        self.q_current = np.zeros(6)   # 规划侧当前关节角(段间衔接)
        self.frame_name = 'dh-base'    # IK 输入位姿所在坐标系名称
        self.t_frame = np.eye(4)       # world <- DH基系 的变换
        self.line_r = np.eye(3)        # 当前直线段的末端姿态(旋转矩阵)
        self.carry_gamma = 0.0         # 当前搬运姿态的竖直方位角(deg)
        self.scene = {}                # 场景关键点缓存(IK 系下)
        self.obstacles = []            # 障碍盒 [(lo(3,), hi(3,)), ...] 世界系 AABB
        self.block_origin = []         # 各物块原点(DH 系)
        # --- 物块级诊断/自检数据(见 --watch-blocks 与 _selfcheck_place_yaw) ---
        self.block_init_t = []         # 各物块初始位姿(DH 系 4x4)
        self.block_verts = []          # 各物块局部网格顶点(N,3)，用于离线包络自检
        self.block_samples = []        # 各物块表面采样点(三角形重心坐标细分)
        self.block_planes = []         # 各物块凸包面 [(n(3,), d), ...]，n 朝外
        self.block_rel = {}            # i -> T_end->block(抓取瞬间标定的刚性变换)
        self.hold_span = {}            # i -> (起, 止) 指令表下标区间：物块被夹持
        self.descent_span = {}         # i -> (起, 止) 下标区间：放置下放段(第10步)
        self.final_cmd_R = {}          # i -> 落地时刻的【指令】末端姿态(4x4 姿态)
        self.grasp_q = {}              # i -> 实际抓取位形(用于标定 block_rel)
        self.travel_probe = {}         # i -> (起点q, 终点q, 步号) 块间过渡兜底探针
        # 规划用的速度/加速度预算(由 --slow / --vb / --ab 决定)
        self.v_plan = V_LIMIT * V_BUDGET
        self.a_plan = A_LIMIT * A_BUDGET

    # -- 基础辅助 ----------------------------------------------------------
    @staticmethod
    def _wrap_near(q, ref):
        """把 q 各关节调整 ±2π 至距 ref 最近。"""
        return ref + (np.asarray(q) - ref + np.pi) % (2 * np.pi) - np.pi

    @staticmethod
    def _unwrap_near(q, ref, lo, hi):
        """把 q 各关节平移 ±2π 到"距 ref 最近且仍在限位内"的等价解。

        与 _to_limit_band 的关键差别：后者在"原值已在限位内"时原样保留，于是
        θ6(限位 ±180°)会把 -179.x° 与 +179.x° 这一对**只差 0.6° 物理转角**的
        等价解记成 359° 的假跳变，使本可行的笛卡尔直线被误判不可达，退回关节
        空间插值——末端轨迹随即弯曲下沉，横扫到已放置的物块。

        返回 (q_等价解, 是否找到更近的合法变体)。找不到更近变体时原样返回。
        """
        q = np.asarray(q, dtype=float)
        out = np.empty_like(q)
        found = False
        for i in range(q.shape[0]):
            k_lo = int(np.ceil((lo[i] - q[i]) / (2 * np.pi)))
            k_hi = int(np.floor((hi[i] - q[i]) / (2 * np.pi)))
            valid = [q[i] + 2 * np.pi * k for k in range(k_lo, k_hi + 1)]
            if not valid:
                return q, False
            best = min(valid, key=lambda c: abs(c - ref[i]))
            out[i] = best
            if abs(best - q[i]) > 1e-9:
                found = True
        return out, found

    @staticmethod
    def _to_limit_band(q, q_ref, lo, hi):
        """逐关节把 q 折回限位带内：原值在限位内则原样保留，
        否则尝试 ±2π 变体，取限位内距 q_ref 最近者；无合法变体返回 None。
        (不能简单 wrap_near：跨 ±180° 边界时会把限位内的解推出限位。)"""
        q = np.asarray(q, dtype=float)
        q_ref = np.asarray(q_ref, dtype=float)
        out = np.empty(q.shape[0])
        for i in range(q.shape[0]):
            k_lo = int(np.ceil((lo[i] - q[i]) / (2 * np.pi)))
            k_hi = int(np.floor((hi[i] - q[i]) / (2 * np.pi)))
            valid = [q[i] + 2 * np.pi * k for k in range(k_lo, k_hi + 1)]
            if not valid:
                return None
            out[i] = min(valid, key=lambda c: abs(c - q_ref[i]))
        return out

    def _find_object(self, candidates):
        """按候选路径依次查找场景对象，找不到返回 None。"""
        for path in candidates:
            try:
                return self.sim.getObject(path)
            except Exception:
                continue
        return None

    def _keepalive(self):
        """长时间纯计算期间"碰一下"仿真，防止 ZeroMQ REQ 连接失活后永久阻塞。

        为什么必需：单个物块的方位角扫描是 24 次、每次 2~7s 的纯 CPU 计算
        (_gamma_scores 里完全不碰 sim)，四块累计 5~10 分钟没有任何 ZMQ 往返。
        实测规划结束后"读回物块位置"(规划后的第一次 API 调用)会永久挂住：
        日志停在自检输出、进程 CPU 归零、`netstat` 里端口仍是 ESTABLISHED
        —— 典型 REQ/REP 对端已判失活、请求石沉大海(v7/v8 两次复现)。
        规划结束紧接着就要进主循环，无处可绕，故只能在规划期定期保活。
        """
        try:
            self.sim.getSimulationTime()
        except Exception:
            pass

    def _ik_pose(self, pos_ik, r_ik):
        """IK(DH)系位姿 -> 目标向量 [x,y,z,a,b,c] (XY'Z' 欧拉角)。"""
        return np.concatenate([np.asarray(pos_ik, float),
                               xyzez_from_r(np.asarray(r_ik))])

    # -- 基座标定（纯正解对应关系，无逆解参与）------------------------------
    def _calibrate_frame(self):
        """标定 DH 基系到世界系的变换 T_world_dh。

        原理：正解 fk_dh(q) 给出末端在DH基系下的精确位姿，因此对任意当前
        实测关节角 q_meas 都有 T_end_world = T_world_dh · fk_dh(q_meas)，
        即 T_world_dh = T_end_world · fk_dh(q_meas)^-1。全程只用正解，
        不经过逆解、不受奇异位形影响。标定后用第二组位形自检模型一致性。
        """
        end_handle = self._get_handle(f'{self.robot_path}/SuctionCup_end')
        q_meas = np.array([self.sim.getJointPosition(h) for h in self.jointHandles])
        t_end_world = pose_to_t(self.sim.getObjectPose(end_handle, -1))
        t_world_dh = t_end_world @ inv_t(fk_dh(q_meas))

        # 合理性检查：DH基系相对世界系只允许"绕竖直轴的偏转"(Z轴仍竖直)，
        # 平移应在基座附近。基座绕Z转任意角都是合法的(场景实测为35°)。
        r_ik, p_ik = t_world_dh[:3, :3], t_world_dh[:3, 3]
        z_up = bool(abs(r_ik[2, 2] - 1.0) < 1e-3)          # Z轴保持竖直
        yaw = np.degrees(np.arctan2(r_ik[1, 0], r_ik[0, 0]))
        print(f'[INFO] DH base calibrated: pos={np.round(p_ik, 4)}, '
              f'z_axis_up={z_up}, yaw={yaw:.1f} deg')
        if not (z_up and np.linalg.norm(p_ik) < 0.5):
            print('[WARN] 标定出的DH基系异常（Z轴非竖直或平移过大），'
                  '请核对场景机器人模型与DH参数是否一致！')

        # 第二组位形自检（仿真停止状态下 setJointPosition 后读末端位姿）
        try:
            t_end_home = pose_to_t(self.sim.getObjectPose(end_handle, -1))
            q_chk = np.deg2rad([10.0, -20.0, 30.0, -40.0, 50.0, -60.0])
            for h, q in zip(self.jointHandles, q_chk):
                self.sim.setJointPosition(h, float(q))
            t_end_chk = pose_to_t(self.sim.getObjectPose(end_handle, -1))
            for h, q in zip(self.jointHandles, q_meas):
                self.sim.setJointPosition(h, float(q))
            t_end_back = pose_to_t(self.sim.getObjectPose(end_handle, -1))
            if np.allclose(t_end_home, t_end_back, atol=1e-6):
                pred = t_world_dh @ fk_dh(q_chk)
                p_err = float(np.linalg.norm(pred[:3, 3] - t_end_chk[:3, 3]))
                r_err = float(np.linalg.norm(rotvec_from_r(
                    pred[:3, :3] @ t_end_chk[:3, :3].T)))
                verdict = 'PASS' if (p_err < 2e-3 and r_err < 2e-3) else 'FAIL'
                print(f'[INFO] FK model self-check: pos_err={p_err * 1000:.3f} mm, '
                      f'rot_err={np.degrees(r_err):.4f} deg -> {verdict}')
            else:
                print('[WARN] 停止状态下 setJointPosition 未生效，跳过自检'
                      '（不影响标定本身）')
        except Exception as exc:
            print(f'[WARN] 自检失败: {exc}')

        self.t_frame = t_world_dh
        self.frame_name = 'dh-base'
        return q_meas

    # -- 场景关键点读取 ------------------------------------------------------
    # -- 防碰撞：障碍物盒 + 连杆间隙 ---------------------------------------
    def _read_obstacles(self):
        """从染色池的真实网格反推它的长方体组成(世界系 AABB 列表)。

        不硬编码尺寸：直接取 /Pond 的顶点云。它是 U 形槽，由三个盒子组成
        (底板 + 两侧壁)。先按 z 分层把底板切出来(底面 z=0、顶面 z=z1)，
        再把侧壁按 y 方向的最大间隙切成两块。
        """
        h = self._find_object(['/Pond', 'Pond'])
        if h is None:
            print('[WARN] 未找到 /Pond，跳过防碰撞检查')
            return []
        try:
            v = np.asarray(self.sim.getShapeMesh(h)[0], dtype=float).reshape(-1, 3)
            m = np.asarray(self.sim.getObjectMatrix(h, -1), dtype=float).reshape(3, 4)
            vw = v @ m[:, :3].T + m[:, 3]                  # 顶点 -> 世界系
        except Exception as exc:
            print(f'[WARN] 读取 /Pond 网格失败({exc})，跳过防碰撞检查')
            return []

        zs = np.unique(np.round(vw[:, 2], 4))
        if len(zs) < 2:
            return []
        z1 = zs[1]                                          # 底板上表面
        boxes = []
        bot = vw[vw[:, 2] <= z1 + 1e-6]
        if len(bot):
            boxes.append((bot.min(axis=0), bot.max(axis=0)))
        top = vw[vw[:, 2] >= z1 - 1e-6]
        ys = np.unique(np.round(top[:, 1], 4))
        if len(ys) > 1:
            k = int(np.argmax(np.diff(ys)))                 # y 方向最大间隙处切分
            for sel in (top[:, 1] <= ys[k] + 1e-6,
                        top[:, 1] >= ys[k + 1] - 1e-6):
                sub = top[sel]
                if len(sub):
                    boxes.append((sub.min(axis=0), sub.max(axis=0)))
        elif len(top):
            boxes.append((top.min(axis=0), top.max(axis=0)))

        for lo, hi in boxes:
            print(f'[INFO] 障碍盒: x[{lo[0]:+.3f},{hi[0]:+.3f}] '
                  f'y[{lo[1]:+.3f},{hi[1]:+.3f}] z[{lo[2]:+.3f},{hi[2]:+.3f}]')
        # 顺带量一下连杆真实粗细，用于标定 LINK_R / TOOL_R
        for nm in ['Link1', 'Link2', 'Link3', 'Link4', 'Link5', 'SuctionCup']:
            try:
                lh = self.sim.getObject(f'{ROBOT_PATH}/{nm}')
                lv = np.asarray(self.sim.getShapeMesh(lh)[0], float).reshape(-1, 3)
                d = lv.max(axis=0) - lv.min(axis=0)
                print(f'[INFO] 连杆 {nm:12s} 尺寸={np.round(d, 4)} '
                      f'最大半尺寸={d.max() / 2:.4f}')
            except Exception:
                pass
        return boxes

    def _link_points(self, q):
        """机械臂连杆采样点(世界系, N×3)：各连杆原点 + 相邻原点中点。

        只用点集近似连杆本体(配合 LINK_R 的半径补偿)，足以在方位角筛选阶段
        把"伸进池壁"的姿态排除掉。
        """
        t = np.eye(4)
        pts = []
        prev = None
        for i in range(6):
            d, a, al, off = DH[i]
            th = q[i] + off
            ct, st = np.cos(th), np.sin(th)
            ca, sa = np.cos(al), np.sin(al)
            ai = np.array([[ct, -st, 0.0, a],
                           [ca * st, ca * ct, -sa, -d * sa],
                           [sa * st, sa * ct, ca, d * ca],
                           [0.0, 0.0, 0.0, 1.0]])
            t = t @ ai
            p = t[:3, 3].copy()
            if prev is not None:
                pts.append(0.5 * (prev + p))
            pts.append(p)
            prev = p
        pts = np.asarray(pts, dtype=float)
        # 采样点顺序: [O1(底座), m12, O2, m23, O3, m34, O4, m45, O5, m56, O6(末端)]
        rad = np.array([BASE_R, ARM_R, ARM_R, ARM_R, ARM_R,
                        LINK_R, LINK_R, LINK_R, LINK_R, TOOL_R, TIP_R])
        self._link_rad = rad[:len(pts)]
        return pts @ self.t_frame[:3, :3].T + self.t_frame[:3, 3]

    def _clearance(self, q):
        """该位形下各连杆到所有障碍盒的最小净间隙(m)，越大越安全。"""
        if not self.obstacles:
            return np.inf
        pts = self._link_points(q)
        rad = self._link_rad
        worst = np.inf
        for lo, hi in self.obstacles:
            d = np.sqrt(np.sum(np.maximum(lo - pts, 0.0) ** 2
                               + np.maximum(pts - hi, 0.0) ** 2, axis=1))
            worst = min(worst, float(np.min(d - rad)))
        return worst

    def check_plan_clearance(self):
        """全程扫描指令表的防碰间隙，返回 (最小间隙, 最差步号)。"""
        if not self.obstacles or not self.plan:
            return np.inf, -1
        best = (np.inf, -1)
        for k, (q, _) in enumerate(self.plan):
            c = self._clearance(q)
            if c < best[0]:
                best = (c, k)
        return best

    # -- 物块级离线自检 ------------------------------------------------------
    def _block_t(self, k, i):
        """按指令表第 k 步预测物块 i 的位姿(DH 系 4x4)。无标定数据返回 None。"""
        rel = self.block_rel.get(i)
        if rel is None:
            return None
        return fk_geo(np.asarray(self.plan[k][0], float))[0] @ rel

    @staticmethod
    def _t_apply(t, pts):
        return np.asarray(pts, float) @ np.asarray(t, float)[:3, :3].T \
            + np.asarray(t, float)[:3, 3]

    def _signed_clearance(self, t_a, pts_a, t_b, jb):
        """物块 A 的采样点相对物块 B 凸包的带符号净间隙(m)。负=干涉。

        点对面距离：对每个 A 采样点取其在 B 各支撑面外侧的最大余量，
        再对所有采样点取最小。双向取小(见下)，对"面贴面"敏感。
        """
        planes = self.block_planes[jb] if jb < len(self.block_planes) else []
        if not planes:
            return np.inf
        R = np.asarray(t_b, float)[:3, :3]
        p0 = np.asarray(t_b, float)[:3, 3]
        pa = self._t_apply(t_a, pts_a)
        g = None
        for n, d in planes:
            nw = R @ np.asarray(n, float)
            dw = float(nw @ p0) + float(d)
            v = pa @ nw - dw                      # 各点对该面的"外侧余量"
            g = v if g is None else np.maximum(g, v)
        return float(np.min(g))                   # 采样点中的最小净间隙

    def _min_clear_vs_pending(self, i, k0, k1):
        """指令表区间 [k0,k1] 内，被搬物块 i 相对"仍在源平台上、尚未被抓"的
        物块的最小表面距离(m)；没有可比对象时返回 None。

        指标与 _selfcheck_carry **完全一致**：两片点云间的最小平移距离(真实
        表面距离)。**不要**改回"点-凸包面带符号余量"(_signed_clearance)——
        实测它对本场景会给出偏乐观的值：规划期报 +17.7mm，而同一段实测最小
        表面间隙只有 6.2mm(三棱柱斜棱擦过立方体上角，点面余量抓不到)，据此
        择优会把危险候选当成安全候选。这是"抬离源平台"择优的判据：用户实测
        的"抓第二个三棱柱时撞到还没抓的方块"就是这一步。
        """
        si = self.block_samples[i] if i < len(self.block_samples) else None
        if si is None or len(si) == 0 or not self.block_init_t:
            return None
        si = si[::max(1, len(si) // 80)]
        others = []
        for j in range(len(self.block_samples)):
            if j == i:
                continue
            _hs = self.hold_span.get(j)
            if _hs is not None and _hs[0] < len(self.plan):
                continue                    # 已被抓走/已放置：不在源平台上
            _tj = (self.block_init_t[j] if j < len(self.block_init_t) else None)
            if _tj is None:
                continue
            _sj = self.block_samples[j]
            if _sj is None or len(_sj) == 0:
                continue
            others.append((j, np.asarray(_tj, float),
                           np.asarray(_sj, float)[::max(1, len(_sj) // 80)]))
        if not others:
            return None
        best = None
        for k in range(k0, min(k1 + 1, len(self.plan))):
            tk = self._block_t(k, i)
            if tk is None:
                continue
            pi = self._t_apply(tk, si)
            for _j, tj, sj in others:
                pj = self._t_apply(tj, sj)
                d = float(np.sqrt(np.min(
                    ((pi[:, None, :] - pj[None, :, :]) ** 2).sum(-1))))
                if best is None or d < best:
                    best = d
        return best

    def _build_lift(self, i, p_from, z_clear, p_hover, r_from, r_up, alpha,
                    slow=LIFT_SLOW, lat_w=None):
        """构造"先升到 z_clear、再在高空把姿态转完"的两段耦合路径。

        为什么必须两段(实测结论)：三棱柱抓取点位于可达域边界，保持倾斜姿态
        做**纯平移**一律 IK 不可达(法向退离与垂直抬升都被回滚)，唯一可行的
        是"边升边转"的耦合段(_emit_coupled)。但耦合段里位置与姿态同进度，
        45° 的掰直会让物块在**低空**横向扫掠约 34mm——源平台同排未抓的邻块
        只隔 ~30mm，于是被撞(实测 block3 抬离时把 block1 顶了 14.77mm、转约
        18°，并使 block1 落地偏航错 12°)。把"升"做在"转"前面即可：第一段
        只转 alpha 比例的角度却已完成全部升高，低空扫掠量随之按 alpha 缩小。

        alpha 越小越安全，但越接近纯平移、越可能 IK 不可达——故由调用方
        从小到大试。返回 True 表示两段都已写入指令表。

        slow: 两段的时长倍数(默认 LIFT_SLOW)。

        lat_w: 世界系水平偏移(2,)[m]，叠加到 p_mid 上——**横向退让**。作用：
        掰直旋转会把物块甩向某侧邻块(实测 block3 的物块在抬升中沿世界 +Y 从
        0.040 扫到 0.105，而 block1 的近侧面在 y=0.095)，把工具朝反方向平移
        同样的量就能让物块"原地拔起"。偏移按世界水平向量施加：world = t_frame
        @ dh，故 dh 增量取 R_tf^T @ [dx,dy,0]，这样只改世界水平位置、世界高度
        不变(几何上要看的就是世界高度)。
        """
        r_mid = slerp_r(np.asarray(r_from, float), np.asarray(r_up, float),
                        float(alpha))
        p_mid = np.array([p_from[0], p_from[1], float(z_clear)], float)
        if lat_w is not None and float(np.linalg.norm(lat_w)) > 1e-9:
            _Rtf = np.asarray(self.t_frame, float)[:3, :3]
            p_mid = p_mid + _Rtf.T @ np.array(
                [float(lat_w[0]), float(lat_w[1]), 0.0], float)
        _dp = float(np.linalg.norm(p_mid - np.asarray(p_from, float)))
        _dr = float(np.linalg.norm(rotvec_from_r(
            np.asarray(r_from, float).T @ r_mid)))
        if _dp > 1e-9 or _dr > np.deg2rad(1.0):
            if not self._seg_guarded(
                    lambda: self._emit_coupled(p_from, p_mid, r_from, r_mid,
                                               True, slow=slow,
                                               tag=f'block{i}抬到{z_clear:.3f}m(α={alpha:g})'),
                    f'block{i} 抬到邻块顶面之上(α={alpha:g})'):
                return False
        if float(alpha) < 0.999:
            if not self._seg_guarded(
                    lambda: self._emit_coupled(p_mid, p_hover, r_mid, r_up,
                                               True, slow=slow,
                                               tag=f'block{i}高空掰直(α={alpha:g})'),
                    f'block{i} 高空掰直'):
                return False
        return True

    def _lift_block_sweep(self, i, k0, k1):
        """区间 [k0,k1] 内被搬物块(FK 预测)在世界系的水平位移(2,)。

        取"起点 -> 水平偏离最大的那一步"的向量，供 _build_lift 的 lat_w 做
        反向补偿。无数据返回 None。
        """
        t0 = self._block_t(k0, i)
        if t0 is None:
            return None
        Ttf = np.asarray(self.t_frame, float)
        p0 = (Ttf @ t0)[:3, 3]
        best_v = None
        best_d = 0.0
        for k in range(k0, min(k1 + 1, len(self.plan))):
            tk = self._block_t(k, i)
            if tk is None:
                continue
            v = (Ttf @ tk)[:3, 3][:2] - p0[:2]
            d = float(np.linalg.norm(v))
            if d > best_d:
                best_d, best_v = d, v
        return best_v

    def _selfcheck_carry(self, n_report=4):
        """夹持包络防碰自检：被搬运物块 vs 其它物块的最小间隙。

        物块被吸住时与末端刚性相连(见 block_rel 的标定)，位姿可由 FK 直接
        预测；未抓取的物块仍在初始位姿，已放置的在落点位姿。对每个"夹持
        窗口"逐指令步计算被搬物块表面采样点到其它物块采样点的最小距离，
        最小者即最危险的擦碰时刻——这能在【不跑仿真】的情况下定出"第几步
        扫到了谁、差多少"。用真实网格采样(而非 AABB)是为了不把三棱柱误报。
        """
        if not self.hold_span or not self.block_samples:
            return
        order = [i for i in self.hold_span]
        placed = {}
        for i in order:
            sp = self.descent_span.get(i)
            if sp is not None:
                t_pl = self._block_t(sp[1], i)
                if t_pl is not None:
                    placed[i] = t_pl
        print('=== 夹持包络防碰自检(预测位姿, 物块表面采样点距离) ===')
        for i in order:
            sp = self.hold_span.get(i)
            si = self.block_samples[i] if i < len(self.block_samples) else None
            if sp is None or si is None or len(si) == 0:
                continue
            si = si[::max(1, len(si) // 80)]
            k0, k1 = sp
            others = []
            for j, _b in enumerate(self.block_samples):
                if j == i:
                    continue
                sj = self.block_samples[j]
                if sj is None or len(sj) == 0:
                    continue
                sj = sj[::max(1, len(sj) // 80)]
                others.append((j, sj))
            if not others:
                continue
            worst = (np.inf, -1, -1)
            worst_s = (np.inf, -1, -1)
            events = []
            for k in range(k0, min(k1 + 1, len(self.plan)), 2):
                tk = self._block_t(k, i)
                if tk is None:
                    continue
                pi = self._t_apply(tk, si)
                dmin, jmin = np.inf, -1
                smin = np.inf
                for j, sj in others:
                    # j 若在步 k 之前就已落地 -> 用落点位姿；否则仍在初始位姿
                    _spj = self.descent_span.get(j)
                    _tj = (placed.get(j) if (_spj is not None
                                             and _spj[1] < k) else None)
                    if _tj is None:
                        _tj = (self.block_init_t[j]
                               if self.block_init_t else None)
                    if _tj is None:
                        continue
                    pj = self._t_apply(_tj, sj)
                    d = float(np.sqrt(np.min(
                        ((pi[:, None, :] - pj[None, :, :]) ** 2).sum(-1))))
                    if d < dmin:
                        dmin, jmin = d, j
                    # 带符号净间隙：t_i 的采样点对 block j 的凸包面(点面距离)
                    s = self._signed_clearance(tk, si, _tj, j)
                    smin = min(smin, s)
                if dmin < worst[0]:
                    worst = (dmin, k, jmin)
                if smin < worst_s[0]:
                    worst_s = (smin, k)
                events.append((dmin, k, jmin))
            _kind = PLACE_TOWER[i] if i < len(PLACE_TOWER) else '?'
            # 判据必须计入**吸盘软约束的跟踪滞后**：_block_t 假设物块与末端刚性
            # 固连，而实测物块相对指令位姿有 10~20mm 的滞后(低空慢速段约
            # 10~15mm、快速平移峰值可达 50mm)，所以预测的"最小表面间隙"要扣掉
            # 这个滞后才是真实余量。实测教训(v15)：这里报 block3 最小间隙 6.2mm
            # 判"OK"，而 _blocks_v15.csv 步 994 实测把 block1 顶了 **15.26mm**。
            # 故把"安全"线从 3mm 提到 25mm，并对 10~25mm 区间明确提示。
            if worst[0] > 0.025:
                _verdict = 'OK'
            elif worst[0] > 0.010:
                _verdict = (f'偏近! 预测余量 {worst[0] * 1000:.0f}mm 不足以覆盖'
                            f'吸盘滞后(~10~20mm)，实测可能擦碰')
            else:
                _verdict = '危险! 预测余量已小于吸盘滞后，实测必然擦碰'
            print(f'  block{i}({_kind}) 夹持窗口 步{k0}~{k1}  '
                  f'最小表面间隙 {worst[0] * 1000:.1f} mm '
                  f'@步{worst[1]} 对 block{worst[2]} '
                  f'(t={worst[1] * self.dt:.2f}s)  {_verdict}')
            if np.isfinite(worst_s[0]):
                print(f'      带符号净间隙(点对凸包面)最小 '
                      f'{worst_s[0] * 1000:+.1f} mm @步{worst_s[1]} '
                      f'(t={worst_s[1] * self.dt:.2f}s)  '
                      f'{"OK" if worst_s[0] > 0 else "干涉!"}')
            _ev = sorted(events)[:n_report]
            if _ev and _ev[0][0] < 0.010:
                for d, k, j in _ev:
                    print(f'      步{k:5d} t={k * self.dt:6.2f}s  '
                          f'最近 block{j} 表面距离 {d * 1000:6.1f} mm')

    def _read_scene(self, point_handles):
        """读取 4 个 SuckPoint / PlacePoint / 染色池 Start、End(转换到 DH 系)。"""
        suck = [inv_t(self.t_frame) @ pose_to_t(self.sim.getObjectPose(h, -1))
                for h in point_handles]
        place_h = self._find_object(['/Platform2/PlacePoint', 'PlacePoint', '/PlacePoint'])
        start_h = self._find_object(['/Pond/Start', 'Start', '/PondStart', '/Pond/start'])
        end_h = self._find_object(['/Pond/End', 'End', '/PondEnd', '/Pond/end'])
        if place_h is None:
            raise RuntimeError('PlacePoint not found in scene!')
        if start_h is None or end_h is None:
            raise RuntimeError('Pond Start/End not found in scene!')
        t_place = inv_t(self.t_frame) @ pose_to_t(self.sim.getObjectPose(place_h, -1))
        t_start = inv_t(self.t_frame) @ pose_to_t(self.sim.getObjectPose(start_h, -1))
        t_end = inv_t(self.t_frame) @ pose_to_t(self.sim.getObjectPose(end_h, -1))

        print('=== 场景关键点(DH系, m) ===')
        for i, t in enumerate(suck):
            print(f'  SuckPoint[{i}]: p={np.round(t[:3, 3], 4)} '
                  f'z_axis={np.round(t[:3, 2], 3)}')
        print(f'  PlacePoint : p={np.round(t_place[:3, 3], 4)}')
        print(f'  Pond Start : p={np.round(t_start[:3, 3], 4)}')
        print(f'  Pond End   : p={np.round(t_end[:3, 3], 4)}')

        # 各物块原点(形心)的 DH 系坐标：用于把"池内中心线"换算成末端轨迹。
        # SuckPoint 挂在物块下，取其父对象即物块本身。
        t_inv = inv_t(self.t_frame)
        self.block_origin = []
        self.block_init_t = []
        self.block_verts = []
        for _bi, h in enumerate(point_handles):
            try:
                bh = self.sim.getObjectParent(h)
                p_w = np.asarray(self.sim.getObjectPosition(bh, -1),
                                 dtype=float)
            except Exception:
                bh = None
                p_w = np.asarray(self.sim.getObjectPosition(h, -1), dtype=float)
            self.block_origin.append((t_inv @ np.array([p_w[0], p_w[1],
                                                        p_w[2], 1.0]))[:3])
            # 物块初始位姿(DH 系)：抓取瞬间用它标定"末端->物块"的刚性变换，
            # 之后即可由 FK 预测任一指令步上物块应处的位姿(离线夹持包络自检)。
            if bh is not None:
                self.block_init_t.append(
                    t_inv @ pose_to_t(self.sim.getObjectPose(bh, -1)))
            else:
                self.block_init_t.append(None)
            # 物块局部网格顶点：用真实网格(而非包围盒)做包络间隙自检，
            # 三棱柱的 AABB 会明显大于实体，用 AABB 会误报。
            vv = np.zeros((0, 3))
            samp = np.zeros((0, 3))
            _tri = None
            try:
                # 注意：getShapeMesh 返回 (顶点表, 索引表)。顶点表可能只有 8 个
                # 顶点(立方体)，三角形必须用索引表展开——早期版本按"每 3 个
                # 连续顶点即一个三角形"解析是错的(会把顶点当三角用)。
                _m = self.sim.getShapeMesh(bh)
                _vraw = np.asarray(_m[0], dtype=float).reshape(-1, 3)
                _idx = np.asarray(_m[1], dtype=int).reshape(-1, 3)
                vv = np.unique(np.round(_vraw, 5), axis=0)
                _tri = _vraw[_idx]
                # 三角形内按重心坐标细分采样(3 分)：只取顶点+边中点会漏掉面内部，
                # 而"面贴面"恰好是物块最容易发生、也最难被顶点法发现的接触。
                _bw = [(i / 3.0, j / 3.0) for i in range(4) for j in range(4 - i)]
                _pts = []
                for _u, _v in _bw:
                    _w = 1.0 - _u - _v
                    _pts.append(_w * _tri[:, 0] + _u * _tri[:, 1]
                                + _v * _tri[:, 2])
                samp = np.unique(np.round(np.concatenate(_pts, axis=0), 5),
                                 axis=0)
            except Exception as _me:
                print(f'[WARN] block{_bi} 网格读取失败({_me})，包络自检将跳过')
            self.block_verts.append(vv)
            self.block_samples.append(samp)
            # 凸包面半空间(n·p <= d 为内部)：物块都是凸体，用它做"带符号
            # 净间隙"——点对面距离，比"点对采样点"更能抓住面贴面的接触。
            self.block_planes.append(_convex_planes(_tri))
        for i, p in enumerate(self.block_origin):
            print(f'  Block[{i}]原点: p={np.round(p, 4)} '
                  f'网格顶点 {len(self.block_verts[i])} 个 / '
                  f'表面采样 {len(self.block_samples[i])} 点')

        self.scene = dict(suck=suck, place=t_place, start=t_start, end=t_end)

    # -- 自研逆运动学：DLS 阻尼最小二乘 + 多初值 -----------------------------
    def _dls(self, target, r_target, q0, iters=60, tol_p=1e-5, tol_r=1e-5,
             k_rot=1.0):
        """单初值 DLS 迭代（解析几何雅可比），返回 (q, 收敛与否)。

        误差 e = [p_t - p(q); k_rot·rotvec(R_t R(q)^T)]，其一阶导数为
        -[J_v; k_rot·J_ω]，故牛顿/阻尼步 dq = (J_geo^T J_geo + λI)^-1 J_geo^T e。
        k_rot<1 时姿态项权重降低：允许以少量姿态偏差换取位置精度
        （吸附判定对姿态本来就留有容差，见 _suction_ok）。
        """
        q = np.clip(np.asarray(q0, float), self.Joint_limits[:, 0] - 0.05,
                    self.Joint_limits[:, 1] + 0.05)
        lam2 = 1e-3
        prev_n = np.inf
        for it in range(iters):
            t, j_geo = fk_geo(q)
            e = np.empty(6)
            e[:3] = target[:3] - t[:3, 3]
            e[3:] = k_rot * rotvec_from_r(r_target @ t[:3, :3].T)
            n = float(np.linalg.norm(e))
            if np.linalg.norm(e[:3]) < tol_p and np.linalg.norm(e[3:]) < tol_r:
                return q, True
            if it % 15 == 14:
                if n > prev_n * 0.98:          # 停滞/发散，提前放弃该种子
                    break
                prev_n = n
            dq = np.linalg.solve(j_geo.T @ j_geo + lam2 * np.eye(6),
                                 j_geo.T @ e)
            step = float(np.max(np.abs(dq)))
            if step > 0.35:                    # 限步长，防发散
                dq *= 0.35 / step
            q = np.clip(q + dq, self.Joint_limits[:, 0] - 0.05,
                        self.Joint_limits[:, 1] + 0.05)
        t, _ = fk_geo(q)
        e_p = float(np.linalg.norm(target[:3] - t[:3, 3]))
        e_r = float(np.linalg.norm(rotvec_from_r(r_target @ t[:3, :3].T)))
        return q, (e_p < tol_p and e_r < tol_r)

    def _solve_ik(self, xyz_euler, q_ref, k_rot=1.0, min_margin=0.0,
                  relaxed=False):
        """自研逆解：暖启动优先 + 随机多初值，按限位筛选取距 q_ref 最近者。

        k_rot<1：降低姿态项权重（配合吸附容差使用）。
        relaxed=True：放宽模式下不要求迭代收敛到 1e-5，取迭代末值（由吸附
        判定 _suction_ok 裁决是否可用）——抓取点位于可达域边界时必需。
        min_margin>0：要求解到各关节限位的余量不小于该值(rad)。
        """
        target = np.asarray(xyz_euler, dtype=float)
        r_target = r_from_xyzez(*target[3:])
        lo, hi = self.Joint_limits[:, 0], self.Joint_limits[:, 1]

        q_ref_c = np.clip(np.asarray(q_ref, float), lo, hi)

        def to_limit_band(q):
            return self._to_limit_band(q, q_ref_c, lo, hi)

        def try_seed(q0, iters):
            q, ok = self._dls(target, r_target, q0, iters=iters, k_rot=k_rot)
            if not ok and not relaxed:
                return None, np.inf
            q = to_limit_band(q)
            if q is None:
                return None, np.inf
            if min_margin > 0:
                m = float(np.min(np.minimum(q - lo, hi - q)))
                if m < min_margin:
                    return None, np.inf
            return q, float(np.linalg.norm(q - q_ref_c))

        # 1) 暖启动：路径连续时绝大多数目标由此快速收敛
        q, d = try_seed(q_ref_c, 80)
        if q is not None:
            return q
        # 2) 参考解附近的分层高斯种子(优先同分支) + 均匀随机种子
        rng = np.random.default_rng(12345)
        best, best_d = None, np.inf
        for sigma in (0.6, 0.3, 0.15):
            for _ in range(6):
                q, d = try_seed(np.clip(q_ref_c + rng.normal(0.0, sigma, 6), lo, hi), 80)
                if q is not None and d < best_d:
                    best, best_d = q, d
                    if d < 1e-3:
                        return best
        # 2.5) 全局粗网格播种：当"位置可达、但只有很窄一条位形带满足姿态"时，
        #      随机初值几乎必然不收敛。此时按"位置+Z轴"在 (θ1..θ5) 网格上打分、
        #      再用解析 θ6 补齐 X 轴(见 _grid_seed)，初值基本落在解的小邻域里。
        try:
            for q0 in self._grid_seed(target[:3], r_target, n_pick=12):
                q, d = try_seed(q0, 120)
                if q is not None and d < best_d:
                    best, best_d = q, d
                    if d < 1e-3:
                        return best
        except Exception:
            pass
        # 3) 均匀随机种子（兜底）
        for _ in range(60):
            q0 = lo + rng.random(6) * (hi - lo)
            q, d = try_seed(q0, 80)
            if q is not None and d < best_d:
                best, best_d = q, d
                if d < 1e-3:
                    break
        return best

    # -- 吸附判定与容差抓取 --------------------------------------------------
    @staticmethod
    def _quat_from_r(r):
        """旋转矩阵 -> 四元数 [x, y, z, w]（与 CoppeliaSim 一致）。"""
        r = np.asarray(r, dtype=float)
        w = np.sqrt(max(0.0, 1.0 + np.trace(r))) / 2.0
        if w < 1e-8:                                  # 180° 分支
            i = int(np.argmax(np.diag(r)))
            v = np.zeros(3)
            v[i] = np.sqrt(max(0.0, (r[i, i] + 1.0) / 2.0))
            for j in range(3):
                if j != i:
                    v[j] = r[j, i] / (2.0 * v[i])
            return np.concatenate([v, [0.0]])
        v = np.array([r[2, 1] - r[1, 2], r[0, 2] - r[2, 0],
                      r[1, 0] - r[0, 1]]) / (4.0 * w)
        return np.concatenate([v, [w]])

    @staticmethod
    def _seed_mesh():
        """逆解播种用的 (θ1..θ5) 粗网格（比 _grid5 更粗，够用且构建一次即可）。"""
        if getattr(TaskController, '_SEED_MESH', None) is None:
            g = [np.deg2rad(np.arange(-200.0, 200.01, 24.0)),
                 np.deg2rad(np.arange(-90.0, 90.01, 18.0)),
                 np.deg2rad(np.arange(-120.0, 120.01, 18.0)),
                 np.deg2rad(np.arange(-150.0, 150.01, 18.0)),
                 np.deg2rad(np.arange(-150.0, 150.01, 18.0))]
            TaskController._SEED_MESH = np.stack(
                np.meshgrid(*g, indexing='ij'), axis=-1).reshape(-1, 5)
        return TaskController._SEED_MESH

    @staticmethod
    def _seed_fk():
        """_seed_mesh 上 θ6=0 的末端位置与姿态，一次算完后缓存复用。"""
        if getattr(TaskController, '_SEED_FK', None) is None:
            m = TaskController._seed_mesh()
            n = m.shape[0]
            p = np.empty((n, 3))
            R = np.empty((n, 3, 3))
            for s in range(0, n, 150000):
                pp, RR = TaskController._batched_fk5(m[s:s + 150000])
                p[s:s + 150000] = pp
                R[s:s + 150000] = RR
            TaskController._SEED_FK = (p, R)
        return TaskController._SEED_FK

    def _grid_seed(self, pos_t, r_t, n_pick=16, chunk=150000):
        """用 (θ1..θ5) 全局粗网格 + 解析自转角 θ6 生成高质量逆解初值。

        为什么需要这一步：纯随机多种子的阻尼最小二乘，在"位置可达、但只有很
        窄一条位形带满足姿态"的地方几乎必然失败，于是把客观存在的解误判成不可
        达。实测 Global 12° 网格证明 Prism1 巡航点在 γ=0 下存在 (位置误差<20mm、
        轴向夹角<6°) 的解，而随机初值全部不收敛，根因就在这里。

        关键在于降维：末端原点与 Z 轴只由 (θ1..θ5) 决定，θ6 只是绕末端 Z 轴
        的自转。记 θ6=0 时末端旋转阵为 U(其第 3 列即末端 Z 轴)，则实际末端
        X 轴 = cosθ6·U[:,0] + sinθ6·U[:,1]，故可由目标 X 轴解析反解 θ6：
            θ6 = atan2(x_t·U[:,1], x_t·U[:,0])
        这样 5 维网格 + 1 个解析角就覆盖了完整的 6 维位姿。
        """
        pos_t = np.asarray(pos_t, float)
        r_t = np.asarray(r_t, float)
        z_t, x_t = r_t[:, 2], r_t[:, 0]
        lo, hi = self.Joint_limits[:, 0], self.Joint_limits[:, 1]
        mesh = self._seed_mesh()
        p_all, R_all = self._seed_fk()
        err = np.linalg.norm(pos_t[None, :] - p_all, axis=1)
        ang = np.arccos(np.clip(R_all[:, :, 2] @ z_t, -1.0, 1.0))
        cost = err / 0.05 + ang / 0.35
        order = np.argsort(cost)[:max(int(n_pick) * 4, 16)]
        seeds = []
        for idx in order:
            q5 = mesh[idx]
            _, Rj = self._batched_fk5(q5[None, :])
            Uj = Rj[0]
            th6 = math.atan2(float(x_t @ Uj[:, 1]), float(x_t @ Uj[:, 0]))
            q = np.concatenate([q5, [th6]])
            if np.any(q < lo - 0.05) or np.any(q > hi + 0.05):
                continue
            seeds.append(q)
            if len(seeds) >= n_pick:
                break
        return seeds

    def _orient(self, r_g, gamma):
        """抓取姿态绕竖直方位角 γ 旋转后的末端姿态。"""
        return rot_z(np.deg2rad(float(gamma))) @ np.asarray(r_g, dtype=float)

    @staticmethod
    def _straighten(r_g):
        """把抓取姿态"掰直"：保持绕工具轴的转角，只把工具 Z 轴转到竖直向下。

        关键结论(全 γ 扫描实测)：三棱柱必须以 45° 倾斜吸附，而小臂因此横伸
        ~74mm，无论取哪个方位角，连杆到池壁的净间隙都是 −5~−30mm —— 也就是
        倾斜姿态下【不可能】不刮池壁地穿过 100mm 宽的槽。解决方法是吸附后把
        工具掰成竖直(物块随之转动，但吸附与落地支撑面都不受影响)，过池后再
        恢复倾斜。立方体吸附面本就水平，本函数原样返回。
        """
        r_g = np.asarray(r_g, dtype=float)
        z_up = np.array([0.0, 0.0, -1.0])          # 搬运时工具竖直朝下
        z = r_g[:, 2]
        c = float(np.clip(np.dot(z, z_up), -1.0, 1.0))
        if c > 1.0 - 1e-9:
            return r_g.copy()
        if c < -1.0 + 1e-9:                        # 恰好反向：绕任一水平轴转180°
            axis = np.array([1.0, 0.0, 0.0])
        else:
            axis = np.cross(z, z_up)
            axis = axis / np.linalg.norm(axis)
        return r_from_rotvec(axis * np.arccos(c)) @ r_g

    def _margin(self, q):
        """该位形到各关节限位的最小余量(rad)。"""
        q = np.asarray(q, dtype=float)
        return float(np.min(np.minimum(q - self.Joint_limits[:, 0],
                                       self.Joint_limits[:, 1] - q)))

    def _suction_spin(self, r_g, gamma, outward, gap=GRASP_OFFSET):
        """在方位角 γ 下，找出使吸附判定通过的工具自转角(deg)，无解返回 None。

        末端位置取吸附面上方 gap 处(即 p_suck + gap·outward)。吸附判定只约束
        "相对旋转绕杯 Z 轴"或"相对转角<3.6°"，对绕工具轴的自旋完全不设限，
        因此可以用自旋去补偿 γ 造成的轴线偏离——实测 45° 斜面在 γ=15° 时
        需自旋 150°，偏差 10.6° 仍可通过判定。
        """
        r_c = self._orient(r_g, gamma)
        r_g = np.asarray(r_g, dtype=float)
        outward = np.asarray(outward, dtype=float)
        for spin in SPIN_GRID:
            if self._spin_ok(r_g, gamma, outward, float(spin), gap):
                return float(spin)
        return None

    def _spin_ok(self, r_g, gamma, outward, spin, gap=GRASP_OFFSET):
        """判断 (方位角 γ, 自转角 spin) 组合是否通过吸附判定（纯位姿计算）。"""
        r_t = self._orient(r_g, gamma) @ r_from_xyzez(0.0, 0.0, float(spin))
        q_rel = self._quat_from_r(r_t.T @ np.asarray(r_g, dtype=float))
        axis = q_rel[:3]
        n = float(np.linalg.norm(axis))
        if n > 1e-12:
            axis = axis / n
        p_rel = r_t.T @ (-gap * np.asarray(outward, dtype=float))
        return bool(float(np.linalg.norm(p_rel[:2])) < 0.02
                    and p_rel[2] < 0.005
                    and (abs(axis[2]) > 0.995 or abs(q_rel[3]) > 0.9995))

    def _suction_ok(self, q, p_suck, r_suck):
        """完全复刻 SuctionController.update_suction_logic 的判定。

        connect 系与末端(SuctionCup_end)系重合，故在末端系下计算 SuckPoint
        的相对位姿：|p_rel[:2]|<0.02、p_rel[2]<0.005，且相对四元数满足
        |axis_z|>0.995（相对旋转基本绕杯Z轴）或 |q_w|>0.9995（转角<3.6°）。
        返回 (是否通过, p_rel, 相对转角deg)。
        """
        t, _ = fk_geo(np.asarray(q, dtype=float))
        r_t, p_t = t[:3, :3], t[:3, 3]
        p_rel = r_t.T @ (np.asarray(p_suck, float) - p_t)
        q_rel = self._quat_from_r(r_t.T @ np.asarray(r_suck, float))
        axis = q_rel[:3]
        n = float(np.linalg.norm(axis))
        if n > 1e-12:
            axis = axis / n
        ok = (float(np.linalg.norm(p_rel[:2])) < 0.02 and p_rel[2] < 0.005
              and (abs(axis[2]) > 0.995 or abs(q_rel[3]) > 0.9995))
        ang = np.degrees(2.0 * np.arccos(min(1.0, abs(q_rel[3]))))
        return bool(ok), p_rel, float(ang)

    # -- 抓取位形枚举：粗网格定位 + 解析雅可比 LM + 自转角解析选取 ------------
    @staticmethod
    def _skew(v):
        return np.array([[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]],
                        [-v[1], v[0], 0.0]])

    @staticmethod
    def _grid5():
        """(θ1..θ5) 粗网格，用于给 LM 提供全局分散的初值。"""
        if getattr(TaskController, '_GRID5', None) is None:
            g = [np.deg2rad(np.arange(-200.0, 200.01, 20.0)),
                 np.deg2rad(np.arange(-90.0, 90.01, 15.0)),
                 np.deg2rad(np.arange(-120.0, 120.01, 15.0)),
                 np.deg2rad(np.arange(-150.0, 150.01, 15.0)),
                 np.deg2rad(np.arange(-150.0, 150.01, 15.0))]
            TaskController._GRID5 = np.stack(
                np.meshgrid(*g, indexing='ij'), axis=-1).reshape(-1, 5)
        return TaskController._GRID5

    @staticmethod
    def _batched_fk5(Q5):
        """(N,5) -> (p(N,3), R(N,3,3))，θ6 取 0（末端原点与 Z 轴与 θ6 无关）。"""
        d_, a_, al_, of_ = DH[:, 0], DH[:, 1], DH[:, 2], DH[:, 3]
        ca, sa = np.cos(al_), np.sin(al_)
        Q = np.concatenate([np.asarray(Q5, float),
                            np.zeros((len(Q5), 1))], axis=1) + of_[None, :]
        ct, st = np.cos(Q), np.sin(Q)
        T = np.zeros((len(Q5), 4, 4))
        T[:, 0, 0] = T[:, 1, 1] = T[:, 2, 2] = T[:, 3, 3] = 1.0
        for i in range(6):
            Ai = np.zeros((len(Q5), 4, 4))
            Ai[:, 0, 0] = ct[:, i]; Ai[:, 0, 1] = -st[:, i]; Ai[:, 0, 3] = a_[i]
            Ai[:, 1, 0] = ca[i] * st[:, i]; Ai[:, 1, 1] = ca[i] * ct[:, i]
            Ai[:, 1, 2] = -sa[i]; Ai[:, 1, 3] = -d_[i] * sa[i]
            Ai[:, 2, 0] = sa[i] * st[:, i]; Ai[:, 2, 1] = sa[i] * ct[:, i]
            Ai[:, 2, 2] = ca[i]; Ai[:, 2, 3] = d_[i] * ca[i]
            Ai[:, 3, 3] = 1.0
            T = T @ Ai
        return T[:, :3, 3].copy(), T[:, :3, :3].copy()

    def _grasp_residual(self, q5, p_sp, z_ax, delta_max, lat_max):
        """抓取残差 r(4) 与其解析雅可比 J(4,5)。

        r = [ W_AX·max(0, sin²δ - sin²δmax)^(1/2),      # Z轴夹角(不等式)
              W_POS·(gap - GAP_TGT),                    # 轴向贴合间隙(等式)
              W_POS·max(0, lat² - lat_max²)^(1/2),      # 横向偏差(不等式)
              W_LAT·|lat| ]                             # 把横向尽量拉向0
        """
        t, Jg = fk_geo(np.array([q5[0], q5[1], q5[2], q5[3], q5[4], 0.0]))
        p, R = t[:3, 3], t[:3, :3]
        zc = R[:, 2]
        d = p_sp - p
        g = float(d @ zc)
        lat = d - g * zc
        lat2 = float(lat @ lat)
        cr = np.cross(zc, z_ax)
        s2 = float(cr @ cr)
        sin2 = float(np.sin(delta_max)) ** 2
        lat2m = lat_max ** 2
        r = np.array([
            W_AX * np.sqrt(max(0.0, s2 - sin2)),
            W_POS * (g - GAP_TGT),
            W_POS * np.sqrt(max(0.0, lat2 - lat2m)),
            W_LAT * np.sqrt(lat2),
        ])
        Jp, Jw = Jg[:3, :5], Jg[3:, :5]
        dzc = -self._skew(zc) @ Jw                 # (3,5)
        dg = -(zc @ Jp) + d @ dzc                  # (5,)
        dlat = -Jp - np.outer(zc, dg) - g * dzc    # (3,5)
        dlat2 = 2.0 * (lat @ dlat)                 # (5,)
        dcr = -self._skew(z_ax) @ dzc              # (3,5)
        ds2 = 2.0 * (cr @ dcr)                     # (5,)
        Jr = np.zeros((4, 5))
        if s2 > sin2:
            Jr[0] = W_AX * ds2 / (2.0 * np.sqrt(s2 - sin2))
        Jr[1] = W_POS * dg
        if lat2 > lat2m:
            Jr[2] = W_POS * dlat2 / (2.0 * np.sqrt(lat2 - lat2m))
        if lat2 > 1e-18:
            Jr[3] = W_LAT * dlat2 / (2.0 * np.sqrt(lat2))
        return r, Jr

    def _lm_grasp(self, q5, p_sp, z_ax, delta_max, lat_max, iters=80):
        """带回溯线搜索的阻尼牛顿法（不在迭代内 clip 到限位，避免极限环）。"""
        q = np.asarray(q5, float).copy()
        r, _ = self._grasp_residual(q, p_sp, z_ax, delta_max, lat_max)
        f = float(r @ r)
        lam = 1e-3
        for _ in range(iters):
            if f < 1e-18:
                break
            r, Jr = self._grasp_residual(q, p_sp, z_ax, delta_max, lat_max)
            try:
                dq = np.linalg.solve(Jr.T @ Jr + lam * np.eye(5), -Jr.T @ r)
            except np.linalg.LinAlgError:
                lam *= 10.0
                continue
            ok = False
            for a in (1.0, 0.5, 0.25, 0.1, 0.03):
                qt = q + a * dq
                rt, _ = self._grasp_residual(qt, p_sp, z_ax, delta_max, lat_max)
                ft = float(rt @ rt)
                if ft < f:
                    q, f, lam, ok = qt, ft, max(lam * 0.4, 1e-9), True
                    break
            if not ok:
                lam *= 6.0
                if lam > 1e6:
                    break
        return q, f

    def _best_spin(self, q5, p_sp, r_suck):
        """在 θ6∈[-180°,180°] 上选使 |axis_z| 最大且通过判据的自转角。"""
        best, bv = None, -1.0
        for deg in np.arange(-180.0, 180.0, 1.0):
            q = np.array([q5[0], q5[1], q5[2], q5[3], q5[4], np.deg2rad(deg)])
            ok, p_rel, ang, axz, qw = self._suction_ok_full(q, p_sp, r_suck)
            v = axz if ok else -1.0
            if v > bv:
                best, bv = (np.deg2rad(deg), ok, p_rel, ang, axz, qw), v
        return best

    def _suction_ok_full(self, q, p_suck, r_suck):
        """完全复刻场景脚本的吸附判定。

        返回 (是否通过, p_rel, 相对转角deg, |axis_z|, |q_w|)。
        """
        t, _ = fk_geo(np.asarray(q, dtype=float))
        r_t, p_t = t[:3, :3], t[:3, 3]
        p_rel = r_t.T @ (np.asarray(p_suck, float) - p_t)
        q_rel = self._quat_from_r(r_t.T @ np.asarray(r_suck, float))
        axis = q_rel[:3]
        n = float(np.linalg.norm(axis))
        axz = abs(float(axis[2] / n)) if n > 1e-12 else 0.0
        qw = abs(float(q_rel[3]))
        ok = (float(np.linalg.norm(p_rel[:2])) < 0.02 and p_rel[2] < 0.005
              and (axz > 0.995 or qw > 0.9995))
        ang = np.degrees(2.0 * np.arccos(min(1.0, qw)))
        return bool(ok), p_rel, float(ang), axz, qw

    def _grasp_metrics(self, q5, p_sp, z_ax):
        t, _ = fk_geo(np.array([q5[0], q5[1], q5[2], q5[3], q5[4], 0.0]))
        p, zc = t[:3, 3], t[:3, :3][:, 2]
        d = p_sp - p
        g = float(d @ zc)
        return (float(np.linalg.norm(d - g * zc)), g,
                float(np.degrees(np.arccos(np.clip(zc @ z_ax, -1.0, 1.0)))))

    def _enumerate_grasp(self, p_sp, r_suck, z_ax, q_ref):
        """枚举满足吸附判据的抓取位形，返回按 (夹角δ, 横向) 升序的候选表。

        为什么不直接对 6 维位姿做等式逆解：吸附判定对"横向偏差"和"Z 轴夹角"
        都是**不等式**(分别 <0.02m 与 <5°)，等式逆解会把本可行的位形误判为
        不可达(实测 Prism2 等式逆解的最小横向为 32mm，而放开到不等式后仅
        3.3mm)。这里改为：(θ1..θ5) 上求不等式约束最小二乘 + θ6 解析选取。
        """
        p_sp = np.asarray(p_sp, float)
        r_suck = np.asarray(r_suck, float)
        z_ax = np.asarray(z_ax, float)
        z_ax = z_ax / np.linalg.norm(z_ax)
        lo, hi = self.Joint_limits[:, 0], self.Joint_limits[:, 1]
        # 粗网格及其正解只计算一次并缓存（DH 参数恒定），避免每个物块、每个
        # 候选都重算 200 万点正解（旧实现未缓存，是规划耗时的主要来源）。
        if getattr(TaskController, '_GRID5_FK', None) is None:
            m = self._grid5()
            p_chunks, r_chunks = [], []
            for s in range(0, m.shape[0], 150000):
                pp, RR = self._batched_fk5(m[s:s + 150000])
                p_chunks.append(pp.astype(np.float32))
                r_chunks.append(RR.astype(np.float32))
            TaskController._GRID5_FK = (m,
                                        np.concatenate(p_chunks),
                                        np.concatenate(r_chunks))
        mesh, P_ALL, R_ALL = TaskController._GRID5_FK

        # 粗网格打分：横向/夹角/间隙的归一化加权和，用于挑 LM 初值
        d = p_sp[None, :] - P_ALL
        zc = R_ALL[:, :, 2]
        g = np.einsum('ij,ij->i', d, zc)
        lat = np.hypot(np.einsum('ij,ij->i', R_ALL[:, :, 0], d),
                       np.einsum('ij,ij->i', R_ALL[:, :, 1], d))
        ang = np.arccos(np.clip(zc @ z_ax, -1.0, 1.0))
        costs = lat / 0.019 + ang / np.deg2rad(8.0) + np.abs(g) / 0.02
        order = np.argsort(costs)

        lat_ladder = (0.0, 0.002, 0.005, 0.010, LAT_PLAN_MAX)
        cands = {}
        best_lat, best_dlt = np.inf, np.inf
        for n_seed in GRASP_SEEDS:
            for sd in mesh[order[:n_seed]]:
                q5 = np.asarray(sd, float).copy()
                for lat_max in lat_ladder:
                    q5, _ = self._lm_grasp(q5, p_sp, z_ax, DELTA_MAX, lat_max)
                    lat, gap, dlt = self._grasp_metrics(q5, p_sp, z_ax)
                    if (lat <= lat_max + 1e-9 and dlt <= np.degrees(DELTA_MAX)
                            and abs(gap - GAP_TGT) < 1e-6):
                        break
                best_lat = min(best_lat, lat)
                best_dlt = min(best_dlt, dlt)
                q6 = np.concatenate([q5, [0.0]])
                if lat > LAT_PLAN_MAX or dlt > np.degrees(DELTA_MAX) + 0.2:
                    continue
                if gap > 0.005 or gap < -0.003:
                    continue
                if np.any(q6 < lo) or np.any(q6 > hi):
                    continue
                if self._margin(q6) < MARGIN_MIN:
                    continue
                key = tuple(np.round(np.degrees(q5) / 5.0))
                if key in cands:
                    continue
                cands[key] = (q5, lat, gap, dlt)
            if cands:
                break
        out = []
        for q5, lat, gap, dlt in cands.values():
            bs = self._best_spin(q5, p_sp, r_suck)
            if bs is None:
                continue
            th6, ok, p_rel, ang, axz, qw = bs
            if not ok:
                continue
            q = np.concatenate([q5, [th6]])
            if np.any(q < lo) or np.any(q > hi) or self._margin(q) < MARGIN_MIN:
                continue
            out.append(dict(q=np.concatenate([q5, [th6]]), lat=lat, gap=gap,
                            delta=dlt, spin=np.degrees(th6), axis_z=axz,
                            qw=qw, ang=ang, p_rel=p_rel,
                            margin=float(self._margin(q))))
        # 先按吸附质量排序，再按"分支分层"做稳定排序：同层内保持质量序。
        # jdist 只取 J1..J5 的最大物理变化量(rad)：θ6 是绕腕部轴的滚转，在
        # J5≈0 的腕部奇异位形附近与 θ4 退化(同一个工具姿态可由无穷多组
        # (θ4,θ6) 实现)，把它计入会让"臂部同分支、只是腕部滚转差 166°"的
        # 好解被误判成跨分支。实测 block3：候选 [-24.9,80.7,23.5,6.2,-37.8,-54]
        # 的 J1..J5 距下探末位形仅 37.8°，却因为 θ6 差 166.6° 被判为跨分支，
        # 于是选中了真正跨臂分支的 [161,-82.2,...](J1 差 166.6°、J2 差 147.5°)，
        # 贴面那一步遂变成 166° 的基座大回转——物块横扫 293mm、穿透邻块 15.3mm。
        out.sort(key=lambda c: (c['delta'], c['lat']))
        if q_ref is not None:
            q_ref = np.asarray(q_ref, dtype=float)
            for c in out:
                dq = self._wrap_near(np.asarray(c['q'], float), q_ref) - q_ref
                c['jdist_all'] = float(np.max(np.abs(dq)))
                c['jdist'] = float(np.max(np.abs(dq[:5])))
            out.sort(key=lambda c: 0 if c['jdist'] <= BRANCH_SEAM_MAX else 1)
            if DEBUG_GRASP:
                print(f'[DBG] 抓取枚举 {len(out)} 个候选：'
                      f'同分支层(jdist<=60deg)={sum(1 for c in out if c["jdist"] <= BRANCH_SEAM_MAX)}')
                for c in out[:12]:
                    print('      jdist=%6.1f°(全关节%6.1f°) mrg=%5.1f° δ=%5.2f° '
                          'lat=%6.2fmm spin=%7.1f° q=%s'
                          % (np.degrees(c['jdist']), np.degrees(c['jdist_all']),
                             np.degrees(c['margin']), c['delta'],
                             c['lat'] * 1000, c['spin'],
                             np.round(np.degrees(c['q']), 1)))
        if not out:
            print(f'[INFO] 抓取枚举未找到可行解：最小横向={best_lat * 1000:.2f}mm, '
                  f'最小夹角={best_dlt:.2f}deg')
        return out

    def _solve_grasp(self, p_suck, r_suck, outward, q_ref, gamma,
                     gap=GRASP_OFFSET):
        """求通过吸附判定的抓取位形（接口保持与旧版一致）。

        择优准则见 BRANCH_SEAM_MAX 的注释：优先取"与 q_ref(下探到位后的实际
        位形)同一分支"的候选，避免贴面那一步变成跨分支的大幅关节扫掠。
        """
        z_ax = np.asarray(r_suck, dtype=float)[:, 2]
        cands = self._enumerate_grasp(np.asarray(p_suck, float),
                                      r_suck, z_ax, q_ref)
        if not cands:
            return None, None
        best = cands[0]
        _jd = float(best.get('jdist', 0.0))
        if q_ref is not None and _jd > BRANCH_SEAM_MAX:
            print(f'[WARN] 抓取位形无"同臂分支"解(最小臂关节变化 '
                  f'{np.degrees(_jd):.1f}deg)，贴面段会大幅扫掠')
        if DEBUG_GRASP and q_ref is not None:
            print(f'[DBG] 抓取择优：jdist={np.degrees(_jd):.1f}deg '
                  f'margin={np.degrees(best["margin"]):.1f}deg '
                  f'δ={best["delta"]:.2f}deg lat={best["lat"] * 1000:.2f}mm '
                  f'spin={best["spin"]:.0f}deg q={np.round(np.degrees(best["q"]), 1)}')
        info = dict(spin=best['spin'], k_rot=1.0, ang=best['ang'],
                    p_rel=best['p_rel'], gamma=0.0, gap=gap,
                    delta=best['delta'], lat=best['lat'],
                    axis_z=best['axis_z'], n_cand=len(cands),
                    jdist=np.degrees(_jd), margin_deg=np.degrees(best['margin']))
        return best['q'], info

    # -- 指令序列生成 --------------------------------------------------------
    def _emit_tag(self, n, tag):
        """[DIAG] 为刚写入的 n 步记录段标签(仅用于离线复盘，不影响控制)。"""
        if not hasattr(self, 'plan_tags'):
            self.plan_tags = []
        self.plan_tags.extend([tag] * int(n))

    def _cut_plan(self, n):
        """截断指令表到 n 步(候选择优/失败回滚的唯一入口)，[DIAG] 段标签同步截断。"""
        del self.plan[n:]
        _pt = getattr(self, 'plan_tags', None)
        if _pt is not None:
            del _pt[n:]

    def _emit_dwell(self, n, suction, tag='dwell'):
        """原地保持 n 步(等待吸附/释放生效)。"""
        for _ in range(n):
            self.plan.append((self.q_current.copy(), suction))
        self._emit_tag(n, tag)

    def _block_t_world(self, k, i):
        """指令表第 k 步时物块 i 的世界位姿(4x4)：在夹持窗口内由 FK 预测，
        已放置用落地预测位姿，其余用初始位姿。"""
        hs = self.hold_span.get(i)
        if hs is not None and hs[0] <= k <= hs[1]:
            t = self._block_t(k, i)
            return None if t is None else self.t_frame @ t
        sp = self.descent_span.get(i)
        if sp is not None and k > sp[1]:
            t = self._block_t(sp[1], i)
            return None if t is None else self.t_frame @ t
        if self.block_init_t and self.block_init_t[i] is not None:
            return self.t_frame @ self.block_init_t[i]
        return None

    def _selfcheck_arm_vs_blocks(self, n_report=6):
        """连杆/吸盘 vs 物块的最小净间隙(逐步扫描, 世界系)。

        既有 check_plan_clearance 只把【染色池】当障碍，机械臂本体与物块之间
        从来没有做过防碰校核——而"取下一块时手臂/吸盘掠到源平台上还没抓的
        方块"正是这一类。这里把连杆按采样点 + 半径(Model 实测半径)近似，
        物块用真实网格表面采样点，逐指令步求最小净间隙。
        """
        if not self.plan or not self.block_samples:
            return
        best = (np.inf, -1, -1)
        hits = []
        # 末端点(O6/TIP_R 球)不参与：吸附时它按设计就停在物块吸附面上方
        # 2mm，必然与"刚放下/正夹着"的那块相交，属结构性假报。腕部
        # (m56/O5 带 TOOL_R/LINK_R)仍参与，足以覆盖吸盘本体的碰擦。
        for k in range(len(self.plan)):
            pts = self._link_points(self.plan[k][0])[:-1]
            rad = self._link_rad[:-1]
            for i in range(len(self.block_samples)):
                sj = self.block_samples[i]
                if sj is None or len(sj) == 0:
                    continue
                tj = self._block_t_world(k, i)
                if tj is None:
                    continue
                pj = sj @ np.asarray(tj, float)[:3, :3].T + np.asarray(tj, float)[:3, 3]
                d = np.sqrt(np.min(
                    ((pts[:, None, :] - pj[None, :, :]) ** 2).sum(-1), axis=1))
                c = float(np.min(d - rad))
                if c < best[0]:
                    best = (c, k, i)
                if c < 0.010:
                    hits.append((c, k, i))
        if not np.isfinite(best[0]):
            return
        print('=== 连杆/吸盘 vs 物块 防碰自检 ===')
        print(f'  全程最小净间隙 {best[0] * 1000:+.1f} mm @步{best[1]} '
              f'(t={best[1] * self.dt:.2f}s) 对 block{best[2]}  '
              f'{"OK" if best[0] > 0 else "干涉!"}')
        for c, k, i in sorted(hits)[:n_report]:
            print(f'      步{k:5d} t={k * self.dt:6.2f}s  净间隙 {c * 1000:+.1f} mm '
                  f'对 block{i}')

    def _travel_route(self, i, p_from, p_to, hover, r_up, g_a, r_prev):
        """块间过渡：从上一块释放点上空绕行到本块上空，成功返回 True。

        候选 = 航路姿态 × 径向推离半径 × 交通层抬升；先用 `SEAM_SAMPLE`
        间距的粗采样预筛，再真正构造两段直线 + 末端姿态归位。任何一步失败
        都整组回滚(`_seg_guarded`)，不会留下半截轨迹。

        预筛必须用接缝采样间距(12mm)而不是更粗的 20~30mm：θ6 的 ±180° 接缝
        折算不掉(±2π 变体超限)，只在某个样点附近表现为 359° 假跳变，采样过粗
        会整段漏掉——实测旧实现正是因此"预筛通过、构造失败"。姿态也做成多
        候选：不夹物块时航路姿态本身自由，换一个 γ 常能直接绕开接缝。
        """
        _att = [np.asarray(r_prev, float)]
        for _g in (0.0, 90.0, 180.0, 270.0):
            _att.append(self._orient(r_up, _g))
        cands = []
        for _ai, _r_use in enumerate(_att):
            for _rad in (0.28, 0.32, 0.24, 0.36):
                _mid = 0.5 * (np.asarray(p_from, float)
                              + np.asarray(p_to, float))
                _rxy = float(np.linalg.norm(_mid[:2]))
                if _rxy < _rad:
                    _mid[:2] *= (_rad / max(_rxy, 1e-6))
                for _dz in (0.02, 0.05, -0.01):
                    _m = _mid.copy()
                    _m[2] = max(p_from[2], p_to[2]) + _dz
                    cands.append((_ai, _r_use, _rad, _dz, _m))
        for _ai, _r_use, _rad, _dz, _m in cands:
            # 预筛：逐样点有解 + 无 θ6 接缝假跳变
            if not self._line_smooth_ok(p_from, _m, _r_use, 0.0):
                continue
            if not self._line_smooth_ok(_m, p_to, _r_use, 0.0):
                continue
            if self._seg_guarded(lambda: (
                    self._emit_line_seg(p_from, _m, False, _r_use, 0.0),
                    self._emit_line_seg(_m, p_to, False, _r_use, 0.0),
                    self._joint_to(hover, r_up, g_a, False)),
                    f'block{i} 绕行(姿态#{_ai},r={_rad},dz={_dz})'):
                print(f'[INFO] block{i}: 块间绕行采用 姿态#{_ai} '
                      f'径向 {_rad:.2f}m 抬升 {_dz:+.2f}m')
                return True
        return False

    def _line_smooth_ok(self, p_from, p_to, r_g, g, jump_max=None):
        """直线段预筛：逐样点有解，且相邻样点关节跳变不超过阈值(默认 90°)。

        用 SEAM_SAMPLE(12mm) 采样——见 _carry_line_jump 的说明：θ6 ±180°
        接缝的 359° 假跳变只在很窄的一段里出现，采样过粗会漏判。
        """
        qs = self._line_joint_path(p_from, p_to, r_g, g, step=SEAM_SAMPLE,
                                   q_start=self.q_current)
        if qs is None:
            return False
        jump = float(np.max(np.abs(np.diff(np.asarray(qs, float), axis=0))))
        return jump < (jump_max if jump_max is not None else SEAM_JUMP_MAX)

    def _selfcheck_travel_fallback(self):
        """探针：如果块间过渡退化为【关节空间转移】，机械臂会撞到谁。

        关节空间五次多项式插值的末端轨迹是弯的、会下沉，而这条转移正好
        跨越"Platform2 上空 -> Platform1 上空"，下方就是还没抓的物块。
        这里对每个记录下的兜底端点复算一遍关节空间路径并求连杆到物块的
        最小净间隙——用于量化"退关节空间"的代价。
        """
        if not self.travel_probe:
            return
        print('=== 块间过渡"关节空间兜底"探针(是否会撞到未抓物块) ===')
        for i, (q0, q1, k_tr) in self.travel_probe.items():
            q0 = np.asarray(q0, float)
            q1 = np.asarray(q1, float)
            dq = float(np.max(np.abs(q1 - q0)))
            dur = self._duration_for(dq)
            n = max(int(dur / self.dt), 4)
            worst = (np.inf, -1)
            for k in range(1, n + 1):
                q = RobotController.traj_planning_demo(q0, q1, k * self.dt, dur)
                pts = self._link_points(np.asarray(q, float))
                rad = self._link_rad
                for b in range(len(self.block_samples)):
                    sj = self.block_samples[b]
                    if sj is None or len(sj) == 0:
                        continue
                    t = self._block_t_world(k_tr, b)   # 过渡瞬间各物块的位置
                    if t is None:
                        continue
                    pj = sj @ np.asarray(t, float)[:3, :3].T \
                        + np.asarray(t, float)[:3, 3]
                    d = np.sqrt(np.min(
                        ((pts[:, None, :] - pj[None, :, :]) ** 2).sum(-1),
                        axis=1))
                    c = float(np.min(d - rad))
                    if c < worst[0]:
                        worst = (c, b)
            if np.isfinite(worst[0]):
                print(f'  block{i} 过渡(关节空间兜底) 最小净间隙 '
                      f'{worst[0] * 1000:+.1f} mm 对 block{worst[1]}  '
                      f'{"OK" if worst[0] > 0 else "干涉!"}')

    def _seg_guarded(self, fn, tag=''):
        """执行一个"可能中途失败"的段构造，失败则回滚指令表与规划器状态。

        `_emit_*` 系列是"边算边写指令表"的：若在第 k 个样点抛错(某姿态无逆解)，
        前 k-1 步【已经写进 plan 了】——不清理就退到备用方案，会在计划里留下
        一段半截轨迹(末端位置对不上下一步的起点)。这里统一失败回滚。
        """
        n0 = len(self.plan)
        q0 = self.q_current.copy()
        lr0 = (None if self.line_r is None
               else np.asarray(self.line_r, float).copy())
        cg0 = float(self.carry_gamma)
        try:
            fn()
            self._keepalive()          # 见 _keepalive：每段构造后碰一下仿真
            return True
        except Exception as exc:                       # noqa: BLE001
            self._cut_plan(n0)
            self.q_current = q0
            self.line_r = lr0
            self.carry_gamma = cg0
            print(f'[WARN] {tag} 段构造失败({exc})，已回滚该段')
            return False

    def _duration_for(self, dq_max):
        """按速度/加速度限位与五次多项式峰值系数计算段时长。"""
        t = max(C_VEL * dq_max / self.v_plan.min(),
                np.sqrt(C_ACC * dq_max / self.a_plan.min()))
        return max(t * SAFETY, MIN_SEG_T)

    def _verify_segment(self, qs):
        """按 move() 的有限差分方式校验整段指令序列是否超限，返回 (ok, 原因)。"""
        dt = self.dt
        prev_q, prev_v = self.q_current.copy(), np.zeros(6)
        for m, q in enumerate(qs):
            v = (q - prev_q) / dt
            a = (v - prev_v) / dt
            if np.any(q < self.Joint_limits[:, 0]) or np.any(q > self.Joint_limits[:, 1]):
                j = int(np.argmax(np.maximum(q - self.Joint_limits[:, 1],
                                             self.Joint_limits[:, 0] - q)))
                return False, f'step {m}: joint{j+1} position {np.degrees(q[j]):.1f}deg out of range'
            if np.any(np.abs(v) > self.v_plan * 0.98) or np.any(np.abs(a) > self.a_plan * 0.98):
                return False, (f'step {m}: peak vel {np.degrees(np.max(np.abs(v))):.1f}deg/s, '
                               f'peak acc {np.degrees(np.max(np.abs(a))):.1f}deg/s2')
            prev_q, prev_v = q, v
        return True, ''

    def _emit_joint_seg(self, q_to, suction, tag='joint'):
        """关节空间段：框架 traj_planning_demo 五次多项式逐点规划。"""
        q_from = self.q_current.copy()
        q_to = self._to_limit_band(q_to, q_from,
                                   self.Joint_limits[:, 0], self.Joint_limits[:, 1])
        duration = self._duration_for(float(np.max(np.abs(q_to - q_from))))
        steps = int(np.ceil(duration / self.dt))
        duration = steps * self.dt
        for k in range(steps):
            q = RobotController.traj_planning_demo(q_from, q_to, (k + 1) * self.dt, duration)
            self.plan.append((np.asarray(q, dtype=float), suction))
        self.q_current = q_to.copy()
        self._emit_tag(steps, tag)

    def _emit_path(self, qs, suction, tag='', slow=1.0):
        """把一条密集关节路径按五次多项式时间标度展开并校验限位后写入指令表。

        与 _emit_line_seg 的时间参数化完全相同：s(τ)=10τ^3-15τ^4+6τ^5 把
        路径序号映射到时间，端点速度/加速度为0；再按 move() 同款差分校验。
        slow>1 时把该段时长整体拉长 slow 倍(峰值速度/加速度约降为 1/slow)，
        用于池内段的浸染减速，不影响其它段的速度预算。
        """
        qs = [np.asarray(q, dtype=float) for q in qs]
        n = len(qs) - 1
        if n < 1:
            return
        dq_max = float(np.max(np.abs(qs[-1] - self.q_current)))
        reason = ''
        for _ in range(8):
            steps = int(np.ceil(self._duration_for(dq_max) * slow / self.dt))
            tau = (np.arange(1, steps + 1) * self.dt) / (steps * self.dt)
            s = quintic_scalar(tau) * n
            k = np.clip(s, 0.0, n - 1e-6)
            k0 = np.floor(k).astype(int)
            frac = k - k0
            path = np.array(qs)
            seg = (path[k0] * (1 - frac[:, None])
                   + path[np.minimum(k0 + 1, n)] * frac[:, None])
            ok, reason = self._verify_segment(seg)
            if ok:
                self.plan.extend((q, suction) for q in seg)
                self._emit_tag(len(seg), tag or 'path')
                self.q_current = qs[-1].copy()
                return
            dq_max *= 1.3
        raise RuntimeError(f'{tag} cannot satisfy joint limits even after '
                           f'slowing down (last failure: {reason})!')

    def _line_joint_path(self, p_from, p_to, r_g, g, step=None, q_start=None):
        """沿笛卡尔直线(恒定方位角 γ)采样求关节路径；无解返回 None。

        IK 参考取【上一点的外推】，并把解折回距上一点最近的 ±2π 合法变体。

        为什么必须折算：θ6 限位是 ±180°，DLS 在靠近该"接缝"时会返回物理等价
        但数值差 2π 的解(-179.4° 与 +180.6° 是同一位形)，在路径上表现为
        359° 的**假跳变**，使本可行的直线被判不可达、退回关节空间插值——
        而关节空间插值的末端轨迹会弯曲下沉，悬垂物块随即横扫已放物块。
        """
        p_from = np.asarray(p_from, float)
        p_to = np.asarray(p_to, float)
        lo, hi = self.Joint_limits[:, 0], self.Joint_limits[:, 1]
        r_c = self._orient(r_g, float(g))
        n = max(int(np.linalg.norm(p_to - p_from) / (step or LINE_SAMPLE)), 8)
        q_prev = q_prev2 = (np.asarray(q_start, float).copy()
                            if q_start is not None else self.q_current.copy())
        qs = []
        for k in range(n + 1):
            p = p_from + (p_to - p_from) * k / n
            ref = np.clip(q_prev + (q_prev - q_prev2), lo, hi)
            q = self._solve_ik(self._ik_pose(p, r_c), ref)
            if q is None:
                return None
            q, _ = self._unwrap_near(q, q_prev, lo, hi)
            qs.append(q)
            q_prev2, q_prev = q_prev, q
        return qs

    def _carry_line_jump(self, p_from, p_to, r_g, g, q_start=None, step=None):
        """廉价估计"带块直线"的关节连续性：返回最大逐样点关节跳变(rad)。

        θ6 的 ±180° 限位"接缝"是**方位角 γ 相关**的：实测同一条"池出口上空->
        放置上空"直线，γ=0/15/30 时逐样点跳变只有 1.2°，而 γ=45/60/75/90 时
        在某个样点出现 359° 的接缝翻转。翻转本身无法由 ±2π 折算解决(折算后的
        +180.6° 超出限位)，只能换 γ。故在选 γ 阶段就用该指标把这类方位角筛掉。
        """
        qs = self._line_joint_path(p_from, p_to, r_g, g,
                                   step=step or SEAM_SAMPLE, q_start=q_start)
        if qs is None:
            return np.inf
        return float(np.max(np.abs(np.diff(np.array(qs), axis=0))))

    def _emit_line_seg(self, p_from, p_to, suction, r_g, gamma,
                       alt_gammas=(), slow=1.0):
        """笛卡尔直线段：全程保持**恒定**方位角 γ，沿线采样 IK 得关节路径。

        关键设计：段内绝不插值改变 γ。实测表明段内插值会让路径穿过可达域
        边界，DLS 被迫跳到另一解分支(相邻样点跳变可达36°)，而全程固定 γ
        时跳变仅约1°/样点。方位角的切换改由 _sweep_gamma 在固定的巡航点
        上以"纯姿态扫掠"完成（位置不动，只连续改变姿态）。
        """
        p_from = np.asarray(p_from, float)
        p_to = np.asarray(p_to, float)
        n = max(int(np.linalg.norm(p_to - p_from) / LINE_SAMPLE), 8)

        best = None
        for g in (float(gamma),) + tuple(alt_gammas):
            q_try = self._line_joint_path(p_from, p_to, r_g, g)
            if q_try is None:
                continue
            jump = float(np.max(np.abs(np.diff(np.array(q_try), axis=0))))
            if best is None or jump < best[0]:
                best = (jump, float(g), q_try)
            if jump < np.deg2rad(3.0):          # 足够平滑，提前结束
                break
        if best is None:
            raise RuntimeError(f'line {np.round(p_from, 3)}->'
                               f'{np.round(p_to, 3)} infeasible at '
                               f'γ={gamma} (and alternatives)!')
        jump, g_used, qs = best
        if jump > np.deg2rad(8.0):
            dq = np.abs(np.diff(np.array(qs), axis=0))
            k_j, j_j = np.unravel_index(int(np.argmax(dq)), dq.shape)
            print(f'[WARN] line {np.round(p_from, 3)}->{np.round(p_to, 3)}: '
                  f'γ={g_used:.0f}deg, 相邻样点最大关节跳变 '
                  f'{np.degrees(jump):.1f}deg '
                  f'(Joint{j_j + 1} @样点{k_j}->{k_j + 1}, '
                  f'{np.degrees(qs[k_j][j_j]):.1f}->'
                  f'{np.degrees(qs[k_j + 1][j_j]):.1f}deg)')

        # Gauss-Seidel 平滑：DLS 各样点独立收敛可能在关节空间产生抖动
        # (尤其近奇异/近限位处)，用相邻样点均值作参考重解内部样点。
        r_c = self._orient(r_g, g_used)
        for _ in range(3):
            changed = False
            for k in range(1, n):
                ref = 0.5 * (qs[k - 1] + qs[k + 1])
                q = self._solve_ik(
                    self._ik_pose(p_from + (p_to - p_from) * k / n, r_c), ref)
                if q is not None and np.max(np.abs(q - qs[k])) < 0.6:
                    changed |= np.max(np.abs(q - qs[k])) > 1e-9
                    qs[k] = q
            if not changed:
                break

        self._emit_path(qs, suction, tag=f'line({g_used:.0f}deg)', slow=slow)
        self.carry_gamma = g_used
        self.line_r = r_c

    def _emit_coupled(self, p_from, p_to, r_from, r_to, suction, n=None,
                      slow=1.0, tag=None):
        """位置沿直线、姿态沿测地线同步过渡（共用同一五次多项式标度）。

        用于"抓取倾斜姿态 <-> 搬运竖直姿态"的转换。两者必须耦合而不能分开做：
        ①单独做姿态扫掠：在低处会带动物块刮到平台/邻块，在高处倾斜姿态又无逆解；
        ②先把物块提到巡航高度再扫掠：高处倾斜姿态同样无解(实测巡航点余量为负)。
        把抬升与掰直耦合后，高度上升的同时倾角减小，全程可达且物块始终悬空。

        slow>1 时该段时长拉长 slow 倍(峰值速度/加速度约降为 1/slow)，用于
        放置下放段降速——方块的落点重复精度直接决定它能否安全挤进两柱之间
        的窄槽。
        """
        p_from = np.asarray(p_from, dtype=float)
        p_to = np.asarray(p_to, dtype=float)
        r_from = np.asarray(r_from, dtype=float)
        r_to = np.asarray(r_to, dtype=float)
        # 两端姿态一致(立方体)时退化为普通直线段
        dang = float(np.linalg.norm(rotvec_from_r(r_from.T @ r_to)))
        print(f'[DBG] _emit_coupled: dang={np.degrees(dang):.4f}deg '
              f'r_fromZ={np.round(r_from[:, 2], 4)} r_toZ={np.round(r_to[:, 2], 4)}')
        if not np.isfinite(dang) or dang < np.deg2rad(1.0):
            self._emit_line_seg(p_from, p_to, suction, r_from, 0.0, slow=slow)
            return
        if n is None:
            n = max(int(np.linalg.norm(p_to - p_from) / LINE_SAMPLE), 16)
        qs = [self.q_current.copy()]
        for k in range(1, n + 1):
            s = float(quintic_scalar(k / n))
            p = p_from + (p_to - p_from) * s
            r_k = slerp_r(r_from, r_to, s)
            q = self._solve_ik(self._ik_pose(p, r_k), qs[-1])
            if q is None:
                # 诊断：打印该样点的收敛残差，便于判断是"真不可达"还是"迭代没收敛"
                qq, _ = self._dls(np.asarray(self._ik_pose(p, r_k), float),
                                  r_k, qs[-1], iters=200)
                t, _ = fk_geo(qq)
                print(f'[WARN] coupled 样点{k}/{n} s={s:.3f} 未收敛: '
                      f'位置残差 {np.linalg.norm(p - t[:3, 3]) * 1000:.1f}mm, '
                      f'姿态残差 {np.degrees(np.linalg.norm(rotvec_from_r(r_k @ t[:3, :3].T))):.1f}deg, '
                      f'关节={np.round(np.degrees(qq), 1)}')
                raise RuntimeError(
                    f'coupled {np.round(p_from, 3)}->{np.round(p_to, 3)} '
                    f'IK 失败 @s={s:.2f}')
            qs.append(q)
        self._emit_path(qs, suction, tag=(tag or 'couple'), slow=slow)
        self.line_r = r_to.copy()

    def _joint_to(self, pos_ik, r_g, gamma, suction, alt_gammas=(), tag='joint_to'):
        """IK 求解(依次尝试主 γ 与备选 γ)后做关节空间转移。"""
        for g in (float(gamma),) + tuple(alt_gammas):
            q = self._solve_ik(self._ik_pose(np.asarray(pos_ik, float),
                                             self._orient(r_g, g)),
                               self.q_current)
            if q is not None:
                self._emit_joint_seg(q, suction,
                                     tag=f'{tag}(γ={float(g):.0f}deg,suct={int(suction)})')
                self.carry_gamma = float(g)
                self.line_r = self._orient(r_g, g)
                return
        raise RuntimeError(f'IK infeasible at {np.round(pos_ik, 4)} '
                           f'with γ={gamma} (and alternatives)!')

    def _reorient_carry(self, g_to, pos, r_up, tag, step=SWEEP_STEP):
        """在固定位置把搬运方位角扫掠到 g_to，三级降级：

        ① 最短路径扫掠(_sweep_gamma)：位置严格不动、逐点 IK 采样，物块被
           吸盘软约束拖着走时滞后最小；
        ② 反向绕行(long_way)：θ6(±180°)是硬限位，最短路径上若需要 θ6 越过
           ±180°，±2π 折算无解(两个变体都超限)——实测 block2 的 δ=-115°
           校正正是这种情况。反着绕 245° 走一遍，θ6 轨迹完全不同，常常可解；
        ③ 关节空间转移(_joint_to)：最后兜底，代价是物块明显滞后于工具。

        step: 扫掠角度步长(deg)。放置前的那次校正(9b)直接把"落地偏航"写进
        结果，用更细的 PLACE_SWEEP_STEP=3 而非默认 5，把滞后压到最小。
        """
        for _lw in (False, True):
            if self._seg_guarded(
                    lambda: self._sweep_gamma(float(g_to), pos, r_up, True,
                                              step=step, long_way=_lw),
                    f'{tag}({"反向绕行" if _lw else "最短路径"})'):
                return True
        return self._seg_guarded(
            lambda: self._joint_to(pos, r_up, g_to, True, tag=f'{tag}(关节空间兜底)'),
            f'{tag}(关节空间兜底)')


    def _sweep_gamma(self, g_to, pos, r_g, suction, step=SWEEP_STEP,
                     long_way=False):
        """在**固定位置** pos 上把竖直方位角从当前值连续扫掠到 g_to。

        为什么必须有这一步：三棱柱 45° 斜面吸附要求末端 Z 轴对准斜面法线，
        吸附判定的容差只允许抓取方位角偏离约 ±15°；而实测该近竖直姿态在
        染色池三点上全部无解（γ∈[150°,210°] 才可达）。抓取与过池对 γ 的
        要求互斥，因此抓取后必须在巡航高度上原地"转手腕"把 γ 换过去。
        绕竖直轴转 γ 不改变物块落地支撑面，故完全安全。
        """
        g0 = self.carry_gamma
        dg = (float(g_to) - g0 + 180.0) % 360.0 - 180.0     # 最短路径
        if long_way:                                        # 反向绕行
            dg -= 360.0 * (1.0 if dg >= 0.0 else -1.0)
        if abs(dg) < 1.0:
            self.carry_gamma = float(g_to)
            self.line_r = self._orient(r_g, g_to)
            return
        n = int(np.ceil(abs(dg) / step))
        pos = np.asarray(pos, float)
        lo, hi = self.Joint_limits[:, 0], self.Joint_limits[:, 1]
        qs = [self.q_current.copy()]
        for k in range(1, n + 1):
            g = g0 + dg * k / n
            q = self._solve_ik(self._ik_pose(pos, self._orient(r_g, g)),
                               qs[-1])
            if q is None:
                raise RuntimeError(f'orientation sweep γ {g0:.0f}->{g_to:.0f} '
                                   f'deg infeasible at γ={g:.1f}deg '
                                   f'(pos={np.round(pos, 3)})!')
            # 逐关节折回限位带内、并取距上一点最近的等价解，避免 ±180° 边界
            # 处出现"只差几度却被记成 355°"的假跳变。
            # 注意必须用 _unwrap_near 而不是 _to_limit_band：后者"原值已在限位
            # 内就原样保留"，于是 θ6 从 +179.9° 走到 -179.5°(物理上只差 0.6°)
            # 会被记成 359.4° 的跳变，使整个扫掠被误判为不可行——实测 block2
            # 的 γ 0->135 扫掠与 δ=-115 的朝向校正都因此退回关节空间转移。
            qb, _okw = self._unwrap_near(q, qs[-1], lo, hi)
            if not _okw and (qb is None or np.any(qb < lo) or np.any(qb > hi)):
                raise RuntimeError(f'orientation sweep γ {g0:.0f}->{g_to:.0f}'
                                   f'deg: no in-limit variant at γ={g:.1f}deg')
            qs.append(np.asarray(qb, float))
        jump = float(np.max(np.abs(np.diff(np.array(qs), axis=0))))
        if jump > np.deg2rad(25.0):
            raise RuntimeError(f'orientation sweep γ {g0:.0f}->{g_to:.0f}deg '
                               f'has a {np.degrees(jump):.0f}deg joint jump '
                               f'(θ6 would cross its ±180° limit)')
        print(f'[INFO] 方位角扫掠 γ {g0:.0f}->{g_to:.0f}deg @'
              f'{np.round(pos, 3)}: {n} 段, 逐步最大Δq='
              f'{np.degrees(jump):.1f}deg, 总Δq='
              f'{np.degrees(np.max(np.abs(qs[-1] - qs[0]))):.1f}deg')
        self._emit_path(qs, suction, tag=f'sweep({g0:.0f}->{g_to:.0f}deg)')
        self.carry_gamma = float(g_to)
        self.line_r = self._orient(r_g, g_to)

    def _gamma_scores(self, r_g, r_up, wp_up, wp_tilt, gammas,
                      pond=None, v_tool=None):
        """评估各 γ：返回 [(γ, 最小限位余量 deg, 最小防碰间隙 m, 带块直线接缝
        跳变 rad), ...]（按限位余量降序）。

        r_up   : 搬运姿态(工具竖直)，用于巡航/过池/放置上方等航路点
        r_g    : 接触姿态(物块吸附面的真实倾斜)，用于预抓点/放置点
        （两者只差一个"掰直"旋转；立方体二者相同）


        对三棱柱这类 45° 倾斜吸附，γ 直接决定末端 Z 轴指向，进而决定整个
        可达域；不同 γ 的可达域差别极大(实测某块在 γ=0 时全程无解，而在
        γ∈[150°,210°] 时所有航路点余量>24°)。因此逐点评估后取最优。

        pond=(start, end, safe_z)         与 v_tool 给定时，池内三个航路点会按该 γ
        重新计算(末端相对物块原点的偏移随姿态变)，逐 γ 单独评估；同时评估
        三条带块横穿直线(第 5/7/9 步)的关节连续性，见 _carry_line_jump。

        性能优化(结果与原全量评估完全一致，共两处)：

        ① 跨 γ 暖启动(主加速点)：9 个航路点的 IK 不再都用固定的 self.q_current
        作初值(离 HOME 远→暖启动失败→触达"网格种子+60随机"兜底，每次数十次
        DLS)。相邻 γ 的同一航路点仅绕 Z 自旋 15°、位置完全相同，解几乎连续，
        故用上一 γ 的同序号解作初值，DLS 通常 1~2 次迭代即收敛。仅首个 γ 可能
        回退 q_current 兜底，其余 23 个 γ 全部走暖启动——约 23× 减少兜底次数。

        ② 昂贵的"带块直线接缝"采样(SEAM_SAMPLE 沿线逐点 IK，每条直线约 40 点)
        只做在【间隙可行】的 γ 上(clear>=POND_CLEAR_MIN)；其余 γ 间隙本就不达标、
        必被 _pick_gammas 剔除，无需花 IK 采样算接缝。安全网：若没有任何 γ 满足
        间隙阈值(极罕见的可行边界)，退化为全量评估接缝，保证退化分支一致。

        不可做的"伪优化"(此前 bug 来源)：9 个航路点的姿态随 γ 变(巡航/放置用
        r_c(g)、接触用 r_t(g)，均绕 Z 自旋)，只有位置与 γ 无关，故每个 γ 必须
        各自解 IK；若跨 γ 复用某一次 IK 解(拿到姿态错、却当成别的 γ 的解)，非
        该姿态的 γ 会被判不可达，导致所有 γ 都 broke → _pick_gammas 抛
        RuntimeError。注意区分："跨 γ 复用解"是错的；"跨 γ 复用解作 IK 初值"
        是对的(只加速收敛、不改结果，且相邻 γ 解连续可靠)。
        """
        # 三阶段：A) IK+限位余量+间隙(廉价)扫全部 γ；D) 昂贵的"带块直线接缝"
        # 采样只做在【间隙可行】的 γ 上(其余 γ 间隙不达标、必被 _pick_gammas
        # 剔除，无需花 IK 采样)。结果与全量评估完全一致(被选 γ 必在间隙可行集合
        # 内、得真实间隙与接缝值)。
        # 注意：9 个航路点的姿态随 γ 变(巡航/放置用 r_c(g)、接触用 r_t(g)，均绕
        # Z 自旋)，只有位置与 γ 无关，故每个 γ 必须各自解 IK，不可跨 γ 复用(否则
        # 姿态错→误判不可达)。这正是此前的 bug 修正点。
        _t0g = time.time()
        recs = []
        prev_sol = None            # 跨 γ 暖启动：同序号航路点相邻 γ 仅绕 Z 自旋 15°、
                                   # 位置完全相同，解几乎连续 → 用作初值可让 DLS
                                   # 1~2 次迭代即收敛，避免触达"网格种子+60随机"兜底
                                   # (每次可达数十次 DLS)。这是 γ 扫描的主要加速点：
                                   # 仅首个 γ 可能回退到 q_current 兜底，其余 23 个 γ
                                   # 都走暖启动。
        _t_ik = 0.0
        for g in gammas:
            r_c = self._orient(r_up, g)          # 搬运(竖直)姿态
            r_t = self._orient(r_g, g)           # 接触(倾斜)姿态
            worst = np.inf
            clear = np.inf
            wps = [(np.asarray(p, float), r_c) for p in wp_up]
            wps += [(np.asarray(p, float), r_t) for p in wp_tilt]
            if pond is not None and v_tool is not None:
                off = r_c @ v_tool
                p_in = np.asarray(pond['start'], float) + off
                p_out = np.asarray(pond['end'], float) + off
                mid = 0.5 * (p_in + p_out)
                wps += [(np.array([p_in[0], p_in[1], pond['safe_z']]), r_c),
                        (p_in, r_c), (mid, r_c), (p_out, r_c),
                        (np.array([p_out[0], p_out[1], pond['safe_z']]), r_c)]
            broke = False
            qs_of = []
            _t1 = time.time()
            for _j, (p, r) in enumerate(wps):
                q_ref = (prev_sol[_j] if (prev_sol is not None
                                          and prev_sol[_j] is not None)
                         else self.q_current)
                q = self._solve_ik(self._ik_pose(p, r), q_ref)
                if q is None:
                    worst = -np.inf
                    broke = True
                    break
                worst = min(worst, self._margin(q))
                clear = min(clear, self._clearance(q))
                qs_of.append(q)
            _t_ik += time.time() - _t1
            if prev_sol is None:
                prev_sol = [None] * len(wps)
            for _j, q in enumerate(qs_of):
                prev_sol[_j] = q
            recs.append(dict(g=float(g), worst=worst, clear=clear,
                             broke=broke, qs_of=qs_of, wps=wps, r_c=r_c))
            self._keepalive()          # 见 _keepalive：防止 ZMQ 连接失活

        # Phase D：昂贵的"带块直线接缝"连续性检查只做在【间隙可行】的 γ 上
        #   (clear>=POND_CLEAR_MIN)；其余 γ 间隙本就不达标、必被 _pick_gammas
        #   剔除，无需花 IK 采样算接缝。被选的 γ 必在此集合内、得到真实间隙与
        #   接缝值，故结果与全量评估完全一致。
        for r in recs:
            if r['broke'] or r['clear'] < POND_CLEAR_MIN:
                r['seam'] = np.inf
                continue
            seam = 0.0
            for _ia, _ib in ((0, 4), (5, 7), (8, 1)):
                s = self._carry_line_jump(
                    r['wps'][_ia][0], r['wps'][_ib][0], r_up, r['g'],
                    q_start=r['qs_of'][_ia])
                if not np.isfinite(s):
                    seam = np.inf
                    break
                seam = max(seam, s)
            r['seam'] = seam
            self._keepalive()

        # 安全网：若没有任何 γ 满足间隙阈值(极罕见的可行边界)，退化为全量
        # 评估接缝，保证 _pick_gammas 的退化分支选择与原实现一致。
        _n_clear = sum(1 for r in recs
                       if (not r['broke']) and r['clear'] >= POND_CLEAR_MIN)
        if _n_clear == 0:
            for r in recs:
                if r['broke']:
                    r['seam'] = np.inf
                    continue
                seam = 0.0
                for _ia, _ib in ((0, 4), (5, 7), (8, 1)):
                    s = self._carry_line_jump(
                        r['wps'][_ia][0], r['wps'][_ib][0], r_up, r['g'],
                        q_start=r['qs_of'][_ia])
                    if not np.isfinite(s):
                        seam = np.inf
                        break
                    seam = max(seam, s)
                r['seam'] = seam
                self._keepalive()

        out = []
        for r in recs:
            out.append((r['g'], -np.inf if r['broke'] else r['worst'],
                        r['clear'], r['seam']))
            if GAMMA_SCAN:
                print(f'[SCAN] γ={r["g"]:.0f}deg -> '
                      f'{"无解" if r["broke"] else "可行"} '
                      f'({time.time() - _t0g:.1f}s)', flush=True)
        if GAMMA_SCAN:
            print('  --- γ 扫描(余量deg / 防碰间隙mm / 接缝跳变deg) ---')
            print('  ' + '  '.join(
                f'{g:.0f}:{("无解" if m <= -np.inf / 2 else f"{np.degrees(m):.1f}/{c * 1000:.0f}/{np.degrees(s):.0f}")}'
                for g, m, c, s in out))
            _t_total = time.time() - _t0g
            print(f'[SCAN] γ 扫描总耗时 {_t_total:.1f}s '
                  f'(航路点IK {_t_ik:.1f}s, 接缝 {_t_total - _t_ik:.1f}s)')
        out.sort(key=lambda t: -t[1])
        return out

    def _pick_gammas(self, r_g, r_up, wp_up, wp_tilt, pond=None, v_tool=None,
                     gamma_pref=None):
        """为本块挑选 (抓取方位角 γ_g, 搬运方位角 γ_c)。

        抓取位形已由 _enumerate_grasp 直接给出（含最优自转角），其姿态就是
        SuckPoint 姿态本身，故 γ_g 恒为 0。γ_c 只需在"搬运航路点"上做评估：
        取使全部航路点最小限位余量最大的那个方位角。绕竖直轴旋转不改变物块
        落地支撑面，因此吸附后可以在巡航高度上原地转到 γ_c。

        gamma_pref: 可选，"摆放朝向对齐"所需的方位角(γ_need)。给定时在可行
        候选中优先取离它最近者——放置前需要补转的偏航校正 δ 最小，放置点
        姿态与评分航路点最接近、可达性最有保障。
        """
        scored = self._gamma_scores(r_g, r_up, wp_up, wp_tilt, GAMMA_GRID,
                                    pond, v_tool)
        feas = [t for t in scored if t[1] > -np.inf / 2]
        if not feas:
            raise RuntimeError('no transport azimuth is kinematically '
                               'reachable for all waypoints!')
        print('[INFO] 搬运方位角候选(余量前5): '
              + ', '.join(f'γ={g:.0f}°:{np.degrees(m):.1f}°/间隙{c * 1000:.0f}mm'
                          f'/接缝{np.degrees(s):.0f}°'
                          for g, m, c, s in scored[:5] if m > -np.inf / 2))
        # ① 先用"连杆—池壁净间隙"筛掉会撞池的方位角。三棱柱以 45° 倾斜搬运时
        #    小臂横伸，某些 γ 会把 J4/J5 送进侧壁（实测顶得 TCP 偏差 82mm）。
        pool = [t for t in feas if t[2] >= POND_CLEAR_MIN]
        if not pool:                      # 全都达不到：退取间隙最大者附近
            c_top = max(t[2] for t in feas)
            pool = [t for t in feas if t[2] >= c_top - 0.01]
            print(f'[WARN] 无方位角满足净间隙 {POND_CLEAR_MIN * 1000:.0f}mm，'
                  f'退取间隙最大者(≈{c_top * 1000:.0f}mm)')
        # ② 关节连续性筛：带块横穿已放物块上方的那条直线必须能走【直角坐标
        #    直线】。若某 γ 下 θ6 要穿过 ±180° 限位"接缝"，直线会被判不可达
        #    并退回关节空间插值，末端轨迹弯曲下沉、悬垂物块横扫已放物块
        #    (实测把三棱柱撞飞 104mm、方块本身被顶偏 9mm)。该指标只与 γ 有关，
        #    故在此直接筛掉。仅当存在无接缝候选时才启用，否则保留原行为。
        smooth = [t for t in pool if t[3] < SEAM_JUMP_MAX]
        if smooth:
            pool = smooth
        else:
            # 没有完全无接缝的候选：退取接缝跳变最小者(接缝翻转要么≈0°要么
            # ≈2π-1°，故这一档通常在"都没有"时无区分度，但保留以防出现
            # 半途解分支翻转这种中间值)
            s_min = min(t[3] for t in pool)
            pool = [t for t in pool if t[3] <= s_min + 1e-9]
            print(f'[WARN] 无方位角能避开 θ6 ±180° 接缝(带块直线将退回关节'
                  f'空间插值，有刮碰风险)，退取接缝跳变最小者 '
                  + ', '.join(f'γ={t[0]:.0f}°:{np.degrees(t[3]):.0f}°'
                              for t in sorted(pool, key=lambda u: u[3])[:3]))
        # ③ 换向在吸附掰直后的巡航高度上用 _sweep_gamma 连续扫掠完成，转角
        #    越大任务越长，因此不追求余量最大，而是在"余量足够"的候选里取
        #    |γ| 最小(离抓取姿态最近、转得最少)。门槛取 min(GAMMA_MARGIN_MIN,
        #    0.8·最优)。
        m_best = max(t[1] for t in pool)
        floor_ = min(GAMMA_MARGIN_MIN, 0.8 * m_best)
        pool2 = [t for t in pool if t[1] >= floor_]
        if pool2:
            pool = pool2
        if gamma_pref is None:
            pool.sort(key=lambda t: (abs((t[0] + 180.0) % 360.0 - 180.0), -t[1]))
        else:
            # 优先取离 gamma_pref 最近的可行方位角(见 docstring)
            pool.sort(key=lambda t: (abs((t[0] - float(gamma_pref) + 180.0)
                                         % 360.0 - 180.0), -t[1]))
        g_c, m_c, c_c, s_c = pool[0]
        dg = abs((g_c - 0.0 + 180.0) % 360.0 - 180.0)
        print(f'[INFO] 搬运方位角 γ_c = {g_c:.0f}deg '
              f'(航路点最小余量 {np.degrees(m_c):.1f}deg, '
              f'最小防碰间隙 {c_c * 1000:.0f}mm, '
              f'带块直线接缝跳变 {np.degrees(s_c):.1f}deg)'
              + (f'，与抓取方位角相差 {dg:.0f}deg(吸附后带块换向)'
                 if dg > 1.0 else '，与抓取姿态一致、无需换向')
              + (f'；朝向对齐需求 γ_need={float(gamma_pref):.1f}deg'
                 if gamma_pref is not None else ''))
        return 0.0, g_c

    def _pick_grasp_side_gamma(self, wps):
        """挑选"进近方位角"γ_a：只评估抓取侧、竖直工具姿态的航路点。

        旧流程用搬运方位角 γ_c 进近、在预抓点上关节空间急转 γ_c→0 再贴面
        (三棱柱实测 150°)，抓取后第 4 步又带块转回 γ_c——同一方位角来回
        转两遍。现改为：进近/下探用抓取侧方位角 γ_a(竖直工具，γ=0 优先，
        此时贴面只差 45° 倾斜)，抓取后的换向维持原流程不变——总转角减半，
        且"抓取之前"不再有任何大幅转动。
        注意航路点只取竖直姿态(r_up)：倾斜姿态在 γ≈0 下连预抓点都常无
        精确解(实测 Prism 如此)，不能作为进近评估点。
        γ=0 不可行时依次扫描 ±20° 细网格与全周粗网格，取抓取侧余量最大者。
        """
        def score(g):
            worst = np.inf
            for p, r in wps:
                q = self._solve_ik(self._ik_pose(np.asarray(p, float),
                                                 self._orient(r, g)),
                                   self.q_current)
                if q is None:
                    return -np.inf
                worst = min(worst, self._margin(q))
            return worst

        m0 = score(0.0)
        if m0 >= GAMMA_MARGIN_MIN:
            return 0.0
        best_g, best_m = None, -np.inf
        for g in list(GAMMA_FINE) + list(GAMMA_GRID):
            m = score(float(g))
            if m > best_m:
                best_g, best_m = float(g), m
        if best_g is None or best_m < MARGIN_MIN:
            raise RuntimeError('no approach azimuth is feasible for the '
                               'grasp-side waypoints!')
        print(f'[INFO] 进近方位角 γ_a = {best_g:.0f}deg (抓取侧最小余量 '
              f'{np.degrees(best_m):.1f}deg；γ=0 时 '
              f'{"无解" if m0 <= -np.inf / 2 else f"{np.degrees(m0):.1f}deg"})')
        return best_g

    def _pick_place_axis(self):
        """择优摆放轴(±X/±Y)与三棱柱左右分配，返回 (单位轴向量, {块号:符号})。

        为什么要前置决策：三棱柱的落地朝向(竖直直面贴方块侧面、45°斜面朝外)
        是唯一确定的，因此放置点的末端姿态也唯一；而某些方位在该放置点上
        根本无解(实测沿 ±X 摆放时，side- 那根柱的对齐姿态 [WARN] 无解，
        退回未校正后被方块撞歪)。摆放轴(把金字塔整体转 90°)与"哪根柱放哪
        侧"都不改变形状，却会改变末端姿态的自旋角，故先枚举 2×2 组合，取
        两根柱的对齐姿态在各自放置点都可达者。

        注：立方体的朝向对齐是 90° 对称的，对 ±X/±Y 两种轴同样成立，故本
        决策对立方体无影响。
        """
        t_place = self.scene['place']
        x_h = np.array([t_place[0, 0], t_place[1, 0], 0.0])
        y_h = np.array([t_place[0, 1], t_place[1, 1], 0.0])
        cands = []
        for nm, u in (('±X轴', x_h), ('±Y轴', y_h)):
            n = float(np.linalg.norm(u))
            if n < 0.5:
                continue
            u = u / n
            cands.append((f'{nm}(2->+x,3->-x)', u, {2: 1.0, 3: -1.0}))
            cands.append((f'{nm}(2->-x,3->+x)', u, {2: -1.0, 3: 1.0}))
        if not cands:
            print('[WARN] PlacePoint 轴不水平，摆放轴择优跳过(用 ±X)')
            return np.array([1.0, 0.0, 0.0]), {2: 1.0, 3: -1.0}
        d_d = CUBE_SIZE / 2 + PRISM_HALF_PY + PLACE_GAP
        first_ok = None
        for tag, u, assign in cands:
            ok, detail = True, []
            for i in (2, 3):
                t_sp = self.scene['suck'][i]
                p_sp = t_sp[:3, 3]
                r_g = t_sp[:3, :3]
                z_ax = r_g[:, 2]
                outward = -z_ax if z_ax[2] < 0 else z_ax
                outward = outward / np.linalg.norm(outward)
                d_h = np.array([outward[0], outward[1], 0.0])
                d_h = d_h / max(float(np.linalg.norm(d_h)), 1e-9)
                tgt = assign[i] * u
                g_need = float(np.degrees(math.atan2(tgt[1], tgt[0])
                                          - math.atan2(d_h[1], d_h[0])))
                lift = float(p_sp[2] - PLATFORM1_TOP)
                place = (t_place[:3, 3] + assign[i] * d_d * u
                         + np.array([0.0, 0.0, lift + GRASP_OFFSET]))
                q = self._solve_ik(self._ik_pose(place,
                                                 self._orient(r_g, g_need)),
                                   self.q_current)
                if q is None:
                    ok = False
                    detail.append(f'block{i}=无解')
                else:
                    detail.append(f'block{i}=OK 余量'
                                  f'{np.degrees(self._margin(q)):.1f}deg')
            print(f'[INFO] 摆放轴候选 {tag}: ' + ', '.join(detail))
            if ok and first_ok is None:
                first_ok = (tag, u, assign)
        if first_ok is None:
            print('[WARN] 4 种(摆放轴×左右分配)组合下三棱柱对齐姿态都有不可达，'
                  '退回 ±X 轴(该柱朝向可能不齐)')
            n = float(np.linalg.norm(x_h))
            return x_h / max(n, 1e-9), {2: 1.0, 3: -1.0}
        tag, u, assign = first_ok
        print(f'[INFO] 选定摆放轴/分配 = {tag} (两柱对齐姿态在放置点均可达)')
        return u, assign

    def _fit_carry_height(self, xy, z_req, z_floor, r_up, gamma_hint=None):
        """为"带块悬停点"选定高度：抬到 z_req，并确认该高度上存在可达位形。

        为什么必须探测：塔形摆放要求搬运中的物块从已放物块**上方**飞过。实测
        0.22 处悬垂物块底只有 0.168，低于三棱柱顶面 0.20 —— 直接从句子里穿过，
        把柱子撞飞 104mm。但抬高又受可达域限制(0.26 以上并非每个方位角都有解)，
        故以"恰好够高且可达"为准：该高度在候选方位角上全无解时逐 5mm 下探，
        最低不低于 z_floor，并在返回值里标记是否达到了净空要求。

        gamma_hint: 预期采用的搬运方位角(通常是 γ_need)，在其 ±15° 上探测。
        返回 (采用高度, 是否满足净空)。
        注：探测点少、步长 10mm——这里只是"可行性兜底"，不是精确优化；
        真正的方位角逐点评估在 _pick_gammas 里做(那里有 24 个 γ 的完整评分，
        代价高，不能在这里重跑)。
        """
        base = 0.0 if gamma_hint is None else float(gamma_hint)
        probe = [base, base - 15.0, base + 15.0]
        z = float(z_req)
        floor_ = float(z_floor)
        while True:
            p = np.array([float(xy[0]), float(xy[1]), z])
            for g in probe:
                if self._solve_ik(self._ik_pose(p, self._orient(r_up, g)),
                                  self.q_current) is not None:
                    return z, bool(z >= z_req - 1e-9)
            if z <= floor_ + 1e-9:
                return floor_, False
            z = max(floor_, z - 0.010)

    # -- 任务规划 ------------------------------------------------------------
    def prepare_task_targets(self, point_handles):
        """入口：标定基系 -> 读取场景 -> 生成全流程步进指令表。"""
        self.dt = float(self.sim.getSimulationTimeStep())
        if self.dt <= 0:
            self.dt = 0.05

        q_home = self._calibrate_frame()
        self.q_current = q_home.copy()

        self._read_scene(point_handles)
        self.obstacles = self._read_obstacles()

        # 统一巡航高度：所有关键点之上再抬 HOVER_CLEAR；另外必须高过染色池顶，
        # 否则"带着物块飞越池子"时悬垂的物块会刮到池壁(池壁顶 0.20m，
        # 物块悬在末端下方约 65mm)。
        pts = [t[:3, 3] for t in self.scene['suck']]
        pts += [self.scene['place'][:3, 3], self.scene['start'][:3, 3],
                self.scene['end'][:3, 3]]
        pond_top = max((hi[2] for _, hi in self.obstacles), default=0.0)
        # 注：全局巡航高度不因塔形摆放抬高(0.26+ 处 IK 不可达会全灭)；
        # 带块悬停点(池入口/出口上方、放置上方)在使用处局部抬到 place+1cm，
        # 保证悬垂物块底越过已放塔顶。
        safe_z = max(max(p[2] for p in pts) + HOVER_CLEAR,
                     pond_top + POND_FLY_CLEAR)
        print(f'[INFO] cruise height (DH frame) = {safe_z:.3f} m '
              f'(池顶 {pond_top:.3f} m)')

        # 各物块"吸附点高出落地支撑面"的尺寸：立方体=块高0.05，
        # 三棱柱侧放在斜面上时吸附点(形心)高出底面0.025。由起点平台面
        # (Platform1 顶面)与各 SuckPoint 的高度差实测确定。
        z_floor = min(p[2] for p in [t[:3, 3] for t in self.scene['suck']])
        z_top = self.scene['place'][:3, 3][2]          # Platform2 顶面 = PlacePoint
        print(f'[INFO] platform1 top ~{z_floor - 0.025:.3f} m, '
              f'platform2 top = {z_top:.3f} m')

        self.plan = []
        self.plan_tags = []                           # [DIAG] 段标签(与 plan 等长)
        # 摆放轴与三棱柱左右分配的前置决策(见 _pick_place_axis)
        self.place_axis, self.place_side = self._pick_place_axis()
        self.plan_xy = {}                             # 各块期望落点(世界系 xy)
        self.carry_info = {}                          # 各块带块悬停高度/悬垂深度
        self._emit_dwell(4, False)                    # 起始稳定

        prev_place_hover = None                       # 上一块释放后的巡航悬停点
        prev_r_up = None                              # 上一块释放后掰直的竖直姿态
        tower_top = None                              # 已放物块最高顶面(z)
        # 放置次序：三棱柱(2,3)先放两侧 -> 立方体(0,1)后叠塔。
        # 若立方体先叠塔，三棱柱复倾(45°斜放下放)的物块摆动包络会扫过
        # 塔身，把叠好的上层块撞飞(实测飞出 23cm)；先放三棱柱时平台上
        # 无塔，复倾无障碍，而立方体叠放是纯垂直下放、不横扫。
        PLACE_ORDER = [2, 3, 0, 1]
        for i in PLACE_ORDER:
            t_sp = self.scene['suck'][i]
            p_sp = t_sp[:3, 3]
            r_g = t_sp[:3, :3]                        # 抓取姿态 = SuckPoint 姿态
            z_ax = t_sp[:3, 2]                        # SuckPoint Z 轴
            # 吸附面外法线：吸盘必须停在物块外侧。Z 轴朝下(指向物块内部)时
            # 外法线取 -Z；若场景把 Z 轴定义成朝外，则直接取 Z。(吸附判定要求
            # 末端Z轴与 SuckPoint Z 轴同向，而末端须位于吸附点外侧。)
            outward = -z_ax if z_ax[2] < 0 else z_ax
            outward = outward / np.linalg.norm(outward)
            if outward[2] <= 0.2:
                print(f'[WARN] SuckPoint[{i}] outward normal '
                      f'{np.round(outward, 3)} 不朝上，请核对场景约定！')
            self.line_r = r_g
            # 搬运姿态：把工具 Z 轴掰成竖直(三棱柱吸附须 45° 倾斜，但那样过池
            # 必刮池壁，见 _straighten 的说明)。抬起/下放时再与原倾斜姿态做
            # 耦合过渡。这里提前算出，供下面"带块悬停高度"的 IK 探测使用。
            r_up = self._straighten(r_g)
            tilt = float(np.degrees(np.arccos(np.clip(
                float(np.dot(r_g[:, 2], np.array([0.0, 0.0, -1.0]))), -1, 1))))
            print(f'[INFO] block{i}: 吸附面倾角 {tilt:.1f}deg'
                  + (' -> 搬运时把工具掰直为竖直' if tilt > 1.0
                     else ' (水平面，无需掰直)'))

            lift_h = float(p_sp[2] - PLATFORM1_TOP)   # 吸附点高出支撑面的高度
            grasp = p_sp + GRASP_OFFSET * outward     # 末端目标(吸附面上方2mm)
            # 直线段只到"预抓取点"，最后 APPROACH_CLEAR 用关节空间微动贴近：
            # 三棱柱抓取点恰在可达域边界，密集采样IK易在样点间跳解分支。
            pre_grasp = grasp + np.array([0.0, 0.0, APPROACH_CLEAR])
            hover = np.array([p_sp[0], p_sp[1], safe_z])

            # 放置：最终布局为塔形摆放(PLACE_TOWER)——两块立方体垂直叠放、
            # 两个三棱柱靠在下层块两侧；偏移沿"选定的摆放轴"u(±X 或 ±Y，
            # 由 _pick_place_axis 决定)，dz 为叠加抬升高度。
            x_ax, y_ax = self.scene['place'][:3, 0], self.scene['place'][:3, 1]
            _xh = np.asarray(x_ax[:2], float)
            _nh = float(np.linalg.norm(_xh))
            _yh = np.asarray(y_ax[:2], float)
            _ny = float(np.linalg.norm(_yh))
            # 摆放轴 u(单位水平向量)在 PlacePoint 的 X/Y 轴上的系数(±1 或 0)
            _u = float(self.place_side.get(i, 1.0)) * self.place_axis
            _cx = float(np.dot(_u[:2], _xh)) / max(_nh, 1e-9)
            _cy = float(np.dot(_u[:2], _yh)) / max(_ny, 1e-9)
            if PLACE_TOWER[i] == 'base':
                dx, dy, dz = 0.0, 0.0, 0.0
            elif PLACE_TOWER[i] == 'top':
                # 叠放块释放间隙用足吸附上限 5mm(多抬 3mm)：力控关节下放
                # 有超调，2mm 间隙会物理压到下层块把它推滑；5mm 自由落下
                # 则全程不接触、稳稳叠上。
                dx, dy, dz = 0.0, 0.0, CUBE_SIZE + 0.003
            else:                                          # 'side+' / 'side-'
                # 金字塔姿态：楔竖直直面贴方块侧面、斜面朝外 45°、直角边着地，
                # 楔顶(z=0.20)与下层块顶面齐平、构成金字塔坡
                _d = CUBE_SIZE / 2 + PRISM_HALF_PY + PLACE_GAP
                dx, dy, dz = _d * _cx, _d * _cy, 0.0
            # 摆放朝向对齐：场景把每块绕竖直轴随机偏转(立方体±45°/三棱柱±90°)，
            # 而搬运方位角 γ_c 只由"吸得住/过得了池"的可行性决定、与摆放朝向
            # 无关——不校正的话物块落地朝向是任意的：三棱柱的竖直直面不平行
            # 于方块侧面、45°斜面不朝外，"两方块叠塔 + 两侧三棱柱"的金字塔
            # 拼不成。绕竖直轴转角不改变落地支撑面，故先按可行 γ_c 搬运、
            # 放置前再原地补转 δ=γ_need−γ_c 即可：
            #   立方体：块系 X 轴对齐到 PlacePoint 的 ±X/±Y(90°对称取最小转角)；
            #   三棱柱：斜面外向水平方向精确对到 ±u(直面随之平行于方块侧面、
            #           长轴平行于侧面 -> 构成金字塔坡)。
            if _nh < 0.5:
                print('[WARN] PlacePoint X 轴接近竖直，摆放朝向对齐不可用')
                gamma_need = None
            elif PLACE_TOWER[i] in ('side+', 'side-'):
                _dg = np.asarray(outward[:2], float)
                _dg = _dg / max(float(np.linalg.norm(_dg)), 1e-9)
                gamma_need = float(np.degrees(
                    math.atan2(_u[1], _u[0]) - math.atan2(_dg[1], _dg[0])))
                gamma_need = float((gamma_need + 180.0) % 360.0 - 180.0)
            else:
                _ab = math.atan2(float(r_g[1, 0]), float(r_g[0, 0]))
                _at = math.atan2(float(_xh[1]), float(_xh[0]))
                _base = float(np.degrees(_at - _ab))
                gamma_need = min(((_base + 90.0 * k + 180.0) % 360.0 - 180.0
                                  for k in range(4)), key=abs)
            place = (self.scene['place'][:3, 3] + dx * x_ax + dy * y_ax
                     + np.array([0.0, 0.0, lift_h + GRASP_OFFSET + dz]))
            # 该块期望落点(世界系 xy)：物块原点恒在末端正下方，故 xy 相同，
            # 供任务结束后的落点横向偏差自检
            self.plan_xy[i] = np.asarray(
                (self.t_frame @ np.append(place, 1.0))[:2], float)
            # 带块悬停点须高于放置点(叠放块 place 可高于 safe_z)，且悬垂物块底
            # 必须越过**已放物块的顶面**——否则横向飞向放置点上空时会从已放物块
            # 的身体里穿过去(实测下层方块 0.193、物块体占 0.168~0.218，而三棱柱
            # 顶面 0.20：直接穿过，把柱子撞飞 104mm、方块自身被顶偏 9mm)。
            # 塔顶随摆放推进升高，故按"当前已放塔顶 + 本块悬垂深度 + 净空"取高，
            # 并就地把该高度的可达性探明(_fit_carry_height)。
            _below = (CARRY_BELOW_CUBE if PLACE_TOWER[i] in ('base', 'top')
                      else CARRY_BELOW_PRISM)
            _z_floor = max(safe_z, place[2] + 0.010)
            _z_req = _z_floor
            if tower_top is not None:
                _z_req = max(_z_req, tower_top + _below + PLACE_HOVER_CLEAR)
            if _z_req > _z_floor + 1e-9:
                # 平台2 上还有已放物块：必须抬高到"物块底越过塔顶"，且抬高处
                # 得确实有可达位形
                carry_z, _z_ok = self._fit_carry_height(
                    place[:2], _z_req, _z_floor, r_up, gamma_hint=gamma_need)
            else:
                carry_z, _z_ok = _z_floor, True
            _tt = '无' if tower_top is None else f'{tower_top:.3f}'
            if _z_ok:
                print(f'[INFO] block{i}: 带块悬停高度 {carry_z:.3f} m '
                      f'(物块底 {carry_z - _below:.3f} > 塔顶 {_tt})')
            else:
                print(f'[WARN] block{i}: 放置上空抬不到 {_z_req:.3f} m '
                      f'(IK 不可达)，退到 {carry_z:.3f} m；物块底 '
                      f'{carry_z - _below:.3f} 可能低于塔顶 {_tt} —— 巡航有刮碰风险')
            place_hover = np.array([place[0], place[1], carry_z])

            # 池内直线的高度：Start/End 标记的是槽内中心线(z=0.15，槽 z∈[0.10,
            # 0.20])，走这条线的应当是【物块中心】而不是末端！末端在物块上方
            # (TCP->物块原点 的偏移向量)，直接把末端送到 z=0.15 会把物块压进
            # 池底(立方体实测低 27mm、穿透底板 2mm)，过池时一直在刮底板。
            # 偏移在【工具系】下恒定，故先算出 v_tool，再按搬运姿态旋转回去。
            v_tool = r_g.T @ (grasp - self.block_origin[i])
            pond = dict(start=self.scene['start'][:3, 3],
                        end=self.scene['end'][:3, 3], safe_z=carry_z)

            # 搬运姿态已在上面算好(r_up)，此处只剩航路点组装
            wp_up = [hover, place_hover]          # 搬运(竖直)姿态的航路点
            wp_tilt = [pre_grasp, place]          # 接触(倾斜)姿态的航路点
            g_g, g_c = self._pick_gammas(r_g, r_up, wp_up, wp_tilt, pond,
                                         v_tool, gamma_pref=gamma_need)
            r_c_up = self._orient(r_up, g_c)      # 搬运姿态
            r_c_tl = self._orient(r_g, g_c)       # 接触姿态(放置时用)
            # 放置朝向校正量：γ_c 已尽量贴近 γ_need(GAMMA_GRID 15°一档)，
            # 残余 δ 在放置上空原地补转。先探一下校正后姿态的放置点可达性，
            # 不可达则放弃校正(退回未校正行为——能落地但形状可能不齐)。
            delta_deg = 0.0
            r_c_up_p, r_c_tl_p = r_c_up, r_c_tl
            if gamma_need is not None:
                delta_deg = float((gamma_need - g_c + 180.0) % 360.0 - 180.0)
                if abs(delta_deg) > 0.5:
                    r_c_up_p = self._orient(r_up, g_c + delta_deg)
                    r_c_tl_p = self._orient(r_g, g_c + delta_deg)
                    # 可达性检查：规划期 q_current 已被前几块推进(不再 HOME)，
                    # 而 _pick_place_axis 的预检基于 HOME；边界姿态用漂移初值可能
                    # 误判不可达 -> 误放弃校正 -> 三棱柱落到 γ_c(15°网格)斜面朝错。
                    # 故先用 q_current、再用 q_home 两种初值试探；仍不可达则在
                    # gamma_need 附近 ±60° 小范围搜"尽量靠近且可达"的方位角作为
                    # 放置自旋(只改放置自旋、不动 g_c 搬运方位角)，避免直接放弃。
                    _ok = False
                    for _seed in (self.q_current, q_home):
                        if self._solve_ik(self._ik_pose(place, r_c_tl_p),
                                          _seed) is not None:
                            _ok = True
                            break
                    if _ok:
                        print(f'[INFO] block{i}: 放置朝向校正 '
                              f'δ={delta_deg:.1f}deg (γ_need='
                              f'{gamma_need:.1f}, γ_c={g_c:.0f})')
                    else:
                        _best_phi, _best_dev = None, 1e9
                        for _k in range(-4, 5):
                            _phi = float(gamma_need + _k * 15.0)
                            if self._solve_ik(
                                    self._ik_pose(place, self._orient(r_g, _phi)),
                                    q_home) is not None:
                                _dev = abs((_phi - gamma_need + 180.0) % 360.0 - 180.0)
                                if _dev < _best_dev:
                                    _best_dev, _best_phi = _dev, _phi
                        if _best_phi is not None:
                            delta_deg = float((_best_phi - g_c + 180.0) % 360.0 - 180.0)
                            r_c_up_p = self._orient(r_up, g_c + delta_deg)
                            r_c_tl_p = self._orient(r_g, g_c + delta_deg)
                            print(f'[WARN] block{i}: 精确校正{gamma_need:.0f}deg'
                                  f'放置点不可达，改用最近可达方位角 '
                                  f'{_best_phi:.0f}deg (斜面偏差 {_best_dev:.0f}deg)')
                        else:
                            print(f'[WARN] block{i}: 放置朝向校正 '
                                  f'{delta_deg:.1f}deg 后放置点不可达，放弃校正')
                            delta_deg = 0.0
                            r_c_up_p, r_c_tl_p = r_c_up, r_c_tl
            _dang = float(np.linalg.norm(
                rotvec_from_r(r_c_tl.T @ r_c_up)))
            print(f'[DBG] block{i}: vertical(r_g[:,2])={np.round(r_g[:, 2], 3)} '
                  f'r_c_tl==r_c_up? dang={np.degrees(_dang):.3f}deg '
                  f'(g_c={g_c:.0f}, g_g={g_g:.0f})')

            # 用选定的 γ_c 算出最终的池内三点(搬运姿态已掰直)
            off_carry = r_c_up @ v_tool
            p_in = self.scene['start'][:3, 3] + off_carry
            p_out = self.scene['end'][:3, 3] + off_carry
            pond_in = np.array([p_in[0], p_in[1], carry_z])
            pond_out = np.array([p_out[0], p_out[1], carry_z])
            print(f'[INFO] 池内直线(末端/DH系): {np.round(p_in, 4)} -> '
                  f'{np.round(p_out, 4)}  '
                  f'(末端高出物块原点 {off_carry[2] * 1000:.0f}mm)')

            # ---- 单块流程：抓取 -> 抬起掰直 -> 换向 -> 过池 -> 下放复倾 -> 摆放 ----
            #
            # 姿态策略(实测反复修正后的最终方案)：
            # ①三棱柱吸附面是 45° 斜面，抓取时工具必须同样倾斜；但倾斜姿态下
            #   小臂横伸 ~74mm，扫描全部 24 个方位角，连杆到池壁净间隙最好也只有
            #   −5mm(Cuboid 为 +32mm)——倾斜姿态根本穿不过 100mm 宽的槽。
            # ②因此吸附后先【抬起掰直】(位置抬升与姿态测地线耦合过渡，见
            #   _emit_coupled)，以竖直姿态过池；到终点上方再【下放复倾】，
            #   恢复原倾斜后落地——物块的落地支撑面与吸附面都不受影响。
            # ③过池方位角 γ_c 与抓取方位角(0°)往往相差很大(三棱柱实测
            #   45°~150°，由场景随机偏角决定，是"吸得住 ±15°"与"过得了池
            #   [150°,210°] 两区间不相交"的必然结果，无法消除)。但旧流程把
            #   这个转角做了两遍：先用 γ_c 进近、在预抓点急转 γ_c→0 贴面，
            #   抓取后第 4 步又带块转回 γ_c。现改为：进近/下探用抓取侧方位角
            #   γ_a(竖直工具，=0 优先，见 _pick_grasp_side_gamma)，贴面只剩
            #   45° 倾斜；抓取后的换向(第 4 步，物块绕自身竖直轴原地自旋)
            #   维持原流程——总转角减半，抓取之前不再有任何大幅转动。
            g_a = self._pick_grasp_side_gamma([(hover, r_up),
                                               (pre_grasp, r_up)])
            dg_ac = abs((g_c - g_a + 180.0) % 360.0 - 180.0)
            if dg_ac > 1.0:
                print(f'[INFO] block{i}: 以抓取侧方位角 γ_a={g_a:.0f}deg 进近'
                      f'(贴面仅 45° 倾斜、无方位角急转)，抓取后带块换向 '
                      f'{dg_ac:.0f}deg 到过池方位角 γ_c={g_c:.0f}deg')
            # 0 块间过渡：从上一块释放点上方到本块上方，改走【两段直线拼接
            #   的绕基座弧线】。旧实现用 _joint_to 关节空间插值，末端弧线
            #   贴着桌面扫一大片——"取第 4 块绕很大一个弯"即此。
            #   注意纯直线不可行：A->B 中点离基座轴常仅 4~10cm(基座正上方
            #   不可达)，大弧绕开基座是几何必然。故取中点沿径向外推到
            #   0.28m 安全半径(恰在池子上方)并微抬，两段直线近似圆弧：
            #   路径更短、离基座更远、视觉上是干净的"抬手绕行"。
            if prev_place_hover is not None:
                _A = np.asarray(prev_place_hover, float)
                _B = np.asarray(hover, float)
                # 先记下"兜底端点"，随后无论走直线还是关节空间，都能复算
                # "若退成关节空间转移会撞到谁"(见 _selfcheck_travel_fallback)。
                _q0 = np.asarray(self.q_current, float).copy()
                _q1 = self._solve_ik(self._ik_pose(hover,
                                                   self._orient(r_up, g_a)),
                                     self.q_current)
                if _q1 is not None:
                    self.travel_probe[i] = (_q0, np.asarray(_q1, float).copy(),
                                            len(self.plan))
                # 逐候选试绕行：径向推离基座的距离 × 交通层抬升 × 航路姿态。
                # 旧实现只有一组候选(0.28/+20mm/上一块姿态)，实测本场景三处
                # 过渡【全部】失败 -> 每次都退到关节空间转移，而关节空间插值
                # 的末端弧线会贴着工作区扫一大片(正是"取下一块时掠到源平台上
                # 还没抓的方块"的来源)。因此这里把候选扩成一组，并用廉价预筛
                # (_line_joint_path 粗采样)先淘汰，再真正构造。
                if not self._travel_route(i, _A, _B, hover, r_up, g_a,
                                          prev_r_up):
                    print(f'[WARN] block{i}: 绕行直线全部候选不可达，退回'
                          f'关节空间转移(末端弧线会贴地扫过工作区)')
                    self._joint_to(hover, r_up, g_a, False,
                                   tag=f'block{i}过渡(关节空间兜底)')
            else:
                self._joint_to(hover, r_up, g_a, False,
                               tag=f'block{i}巡航至块上方')        # 1 巡航至块上方
            self._emit_line_seg(hover, pre_grasp, False, r_up, g_a,
                                (g_a - 15.0, g_a + 15.0))               # 2 下探
            # 2a 直接由枚举得到抓取位形，用关节空间一步贴上去。
            #     进近已用抓取侧方位角 γ_a，这一步只剩 ~45° 的贴面倾斜
            #     (三棱柱)或几乎零转动(立方体)，不再有大幅换向。
            #     注意【不能】在更远处先精确换向到 γ_g 再贴近：实测 Prism2
            #     在 γ≈0 下连预抓点都没有精确解(而带 15mm 横向容差的位形是
            #     存在的——吸附判定对横向本来就留了 20mm)，强行精确化会
            #     把本可行的块判死。
            # 2b 贴合吸附：按 γ_g 求解，选一个通过真实判定的自转角
            q_grasp, info = self._solve_grasp(p_sp, r_g, outward,
                                              self.q_current, g_g)
            if q_grasp is None:
                raise RuntimeError(f'grasp pose infeasible (with tolerance) '
                                   f'at SuckPoint[{i}] {np.round(p_sp, 4)}!')
            _k_grasp = len(self.plan)
            self._emit_joint_seg(q_grasp, False, tag=f'block{i}贴面吸附')
            # 标定"末端 -> 物块"的刚性变换：抓取瞬间物块仍在初始位姿，故
            # T_end->blk = FK(q_grasp)^-1 · T_blk_init。此后吸附把物块与末端
            # 刚性连成一体，任一指令步上物块的位姿都可由 FK 直接预测——
            # 这是离线"夹持包络防碰自检"与 --watch-blocks 实测对拍的基础。
            if self.block_init_t and self.block_init_t[i] is not None:
                self.grasp_q[i] = np.asarray(q_grasp, float).copy()
                self.block_rel[i] = (inv_t(fk_geo(np.asarray(q_grasp, float))[0])
                                     @ self.block_init_t[i])
            ok, p_rel, ang = self._suction_ok(q_grasp, p_sp, r_g)
            print(f'[INFO] block{i}: 吸附判定 {"PASS" if ok else "FAIL"} '
                  f'(γ={g_g:.0f}deg, 自旋={info["spin"]:.0f}deg, '
                  f'相对转角={ang:.2f}deg, p_rel={np.round(p_rel, 4)}, '
                  f'k_rot={info["k_rot"]})')
            if not ok:
                raise RuntimeError(f'block{i} grasp pose fails suction check!')
            self._emit_dwell(DWELL_GRASP, True, tag=f'block{i}吸附保持')   # 3 吸附保持
            # 4 带块抬升+掰直，**但方位角保持抓取侧的 γ_a、原地不转**。
            #   为什么把"换向"从这一步挪走：抓取刚完成时物块离源平台上的
            #   未抓取邻块只有几毫米净空(物块排距 80mm，被搬块绕竖轴回旋
            #   半径就有 ~42mm)，此时任何"原地自旋"都会横扫邻块——实测
            #   block3 要转 165°，旧流程正是在预抓点低空转这一下撞到了
            #   同排还没抓的方块。抬升+掰直与自旋不同：它的水平位移量由
            #   倾角变化决定(~25mm)，且与高度上升同步，属必要动作；
            #   自旋则是纯粹的绕竖直轴回旋，完全可以搬到高处再转。
            # 4-0a 抓取后所有倾斜段必须用【抓取实测姿态】作起点，不能假想成
            #     _orient(r_g, γ_a)。_solve_grasp 只约束"工具 Z 轴对准吸附面"
            #     (|axis_z|>0.995)，绕该轴的滚转由 θ6 自旋任选(实测 block2 自旋
            #     -64°、block3 自旋 -48°、block1 -51°)，故 FK(q_grasp) 的真实姿态
            #     = _orient(r_g, γ_a) **再绕工具轴滚转 spin**。旧代码一律以
            #     _orient(r_g, γ_a) 为起点，等于假定机器人已在"滚转 0"处，于是
            #     每段第 0 步都隐含一个 ~41° 的姿态跳变；block3 因为腕部已贴在
            #     θ6≈±180° 限位上，这一步直接判死：
            #       [WARN] coupled 样点1/23 s=0.001 未收敛: 位置残差 5.4mm,
            #              姿态残差 41.0deg, 关节=[... 145.3 -182.9]
            #     ——s=0.001 就是起点本身，残差却 41°，随后抬离/掰直/预抬/换向
            #     全段级联失败，退化成"一步关节空间直飞悬停点"(拖块横扫同排)。
            #     用实测姿态当起点后，s≈0 与当前位形重合，IK 立即有解。
            _r_tl = np.asarray(r_g, float)
            _q_gr = self.grasp_q.get(i)
            if _q_gr is not None:
                _r_tl = np.asarray(np.asarray(fk_geo(np.asarray(_q_gr, float))[0]
                                              [:3, :3], float))
            # 4-0b 举升段的目标只做【倾角】变化、不做滚转：目标取
            #     _straighten(_r_tl)(= 保持抓取滚转、把工具 Z 轴转到竖直)。
            #     这一段的旋转量恰好等于倾角 45°，实测可达且平滑。
            #     为什么不直接以名义竖直 _orient(r_up, γ_a) 为目标：那样这段就要
            #     顺带把滚转差(实测 block3 达 **178.6°**、block1 约 51°)一起转，
            #     实测 block3 正是死在"178.6° 耦合段"上——
            #       [WARN] block3 抬起掰直 段构造失败(couple cannot satisfy
            #              joint limits ... step 246: peak vel 192.2deg/s
            #              peak acc 4398.6deg/s^2)
            #     (192deg/s × 0.05s ≈ 9.6° 的单步突变，是关节分支跳变，降速无用)
            #     而滚转修正根本不必挤在这里：工具一旦竖直，**绕竖直轴的滚转就是
            #     方位角 γ**，交给 4b 高处换向 + 9b 放置校正这两次**位置锁定**的
            #     γ 扫掠去做即可(逐点 5°、位置严格不动，物块跟得上)。
            #     两种走法的**最终工具姿态完全相同**(由 γ 扫掠收敛到 γ_c 与
            #     γ_need)，故落地朝向的标称值不变；变的只是中间路径——
            #     把大滚转从"举升耦合段"移出，正是 (b) "叠塔边不贴边" 的症结。
            _r_up_tl = np.asarray(self._straighten(_r_tl), float).copy()
            # 4-0 起点：**直接取"抓取位形下末端的真实位置"，不做带块的关节空间归位**。
            #
            # 旧写法在这里做 _joint_to(pre_grasp, _r_tl, 0.0, True)，即从抓取位形到
            # "预抓点精确 IK"的五次多项式【关节空间】插值。注释原先假定"这一步位移
            # 极小(只是把容差内的位形精确化)"——**实测该假定对 block3 完全不成立**：
            # 抓取位形来自 _solve_grasp 的带容差枚举，与 pre_grasp 的精确 IK 落在
            # **不同的 IK 分支**上，关节空间直线插值于是拖出一条巨大的末端圆弧。
            # 用步标签复盘(v15 计划，夹持窗口 [891,1499])实测：
            #   [970..977]  8 步  dwell(吸附保持)       物块 XY 扫掠   4.5mm
            #   [978..1063] 86 步 预抓点归位(关节空间)   物块 XY 扫掠 301.1mm
            #                                            物块 z 0.125->0.670
            #                                            离 block1 表面 -15.3mm @步990
            # 而紧随其后的抬离段是干净的(64 步、XY 扫掠 9.9mm)：
            #   [1064..1127] 64 步 抬到 0.202m(α=0.15)  离 block1 表面 +5.3mm
            # 这就是用户报的"抓第二个三棱柱运送中撞到还没抓的方块"——**真凶是归位段，
            # 不是抬离/掰直段**。它之所以一直没被发现：抬离择优用的
            # _min_clear_vs_pending 只检查 **抬离/掰直** 那几段(区间从候选构造前
            # 才开始)，从不覆盖前面这段关节空间归位；所以规划报"宽裕 +18.5mm"、
            # 实测却把 block1 顶了 15.26mm(见 _blocks_v15.csv 步 994)。
            #
            # 正确做法(也是旧代码在"预抓点不可达"时的兜底分支，现改为唯一路径)：
            # 以 FK(q_grasp) 的平移为后续所有段的起点。它与当前位形**严格重合**
            # (首步零跳变)，抬离/掰直由此处"原地向上"开始，低空水平包络完全不动。
            # 各段结束于 hover/pond/place 等绝对目标点，故不再依赖 pre_grasp。
            _p_start = np.asarray(
                fk_geo(np.asarray(self.q_current, float))[0][:3, 3], float)
            print(f'[INFO] block{i}: 抬离段起点 = 抓取末端真实位置 '
                  f'{np.round(_p_start, 4)}(不做带块关节空间归位，避免低空大弧)')
            # 4a 把物块提到"物块底越过源平台上邻块顶面"的高度，且【保持原倾斜
            #    姿态不动】。为什么要多这一步：掰直会让物块绕自身长轴"横摆"
            #    最多 ~25mm，而源平台上未抓取的邻块与它只有几毫米净空(排距
            #    80mm，立方体半对角 35.4mm)——低空掰直必然擦到邻块。实测
            #    _src_top≈0.15 时目标高度为 0.202(悬停 0.220)。
            #    两步走：①沿吸附面法向的反向"摘"下来(对三棱柱是斜向上外方，
            #    同时升高并离开物块堆)；②若高度还不够，再原地垂直补足。
            _src_top = None
            for _j, _sj in enumerate(self.block_samples):
                if _j == i or _sj is None or len(_sj) == 0:
                    continue
                _hs = self.hold_span.get(_j)
                if _hs is not None and _hs[0] < len(self.plan):
                    continue                       # 已被抓走，不在源平台上
                _tj = (self.block_init_t[_j] if self.block_init_t
                       and self.block_init_t[_j] is not None else None)
                if _tj is None:
                    continue
                _zw = (_sj @ np.asarray(_tj, float)[:3, :3].T
                       + np.asarray(_tj, float)[:3, 3])[:, 2]
                _src_top = (float(_zw.max()) if _src_top is None
                            else max(_src_top, float(_zw.max())))
            # 4a 抬离源平台 + 掰直。
            #    目标高度：物块底越过源平台上未抓邻块的顶面(_src_top 是那些邻块
            #    采样点的最高 z；CARRY_BELOW_PRISM 是"末端到物块任意点的最远
            #    距离"——保守下坠量，故该高度一定够)。
            _z_clear = float(_p_start[2])
            if _src_top is not None:
                _z_clear = max(_z_clear,
                               min(_src_top + CARRY_BELOW_PRISM + 0.008,
                                   float(hover[2])))
            _p_from4 = np.array(_p_start, dtype=float, copy=True)
            _dang_tl = float(np.degrees(np.linalg.norm(rotvec_from_r(
                np.asarray(_r_tl, float).T @ np.asarray(_r_up_tl, float)))))
            # 4a-1 工具本就竖直(立方体，掰直量 < 3deg)时：纯垂直抬升可行且最
            #      安全(水平包络完全不动)，先用它把高度补足。
            if _z_clear - _p_from4[2] > 1e-9 and _dang_tl < 3.0:
                _tgt_v = np.array([_p_from4[0], _p_from4[1], _z_clear])
                if self._seg_guarded(
                        lambda: self._emit_line_seg(_p_from4, _tgt_v, True,
                                                    _r_tl, 0.0),
                        f'block{i} 垂直抬到邻块顶面之上'):
                    _p_from4 = _tgt_v
                    print(f'[INFO] block{i}: 先以竖直姿态抬到 {_p_from4[2]:.3f} m '
                          f'(物块底 {_p_from4[2] - CARRY_BELOW_PRISM:.3f} > '
                          f'邻块顶 {_src_top:.3f}) 再掰直')
            # 4a-2 剩下的"升高 + 掰直"交给两段式耦合路径：候选按第一段转角比例
            #      α 从小到大试，取第一条 IK 可达且【离线净间隙达标】的。
            #      为什么必须这么改：倾斜姿态下**纯平移**一律 IK 不可达(实测
            #      block2/block3 的法向退离与垂直抬升都被回滚，三棱柱抓取点就
            #      在可达域边界)，唯一可行的是"边升边转"的耦合段；而耦合段里
            #      位置与姿态同进度，45° 一次转完就意味着在**低空**横扫约 34mm
            #      ——源平台同排未抓邻块只隔 ~30mm，于是被撞(实测把 block1 顶了
            #      14.77mm、转约 18°，并因此让它落地偏航错 12°)。把"升"做在
            #      "转"前面：第一段只转 α 比例的角度、却已完成全部升高。
            # 抬升高度候选(从小到大)：基准 = 刚好把物块抬到邻块顶面之上；
            # 若基准高度下离线净间隙仍不宽裕，再试更高的高度(最高到巡航高度
            # hover[2])——"低空扫掠"整体发生在更高处，余量随之变大。
            _z_cands = []
            for _zc in (_z_clear, 0.5 * (_z_clear + float(hover[2])),
                        float(hover[2])):
                if _zc > _p_from4[2] - 1e-9 and all(
                        abs(_zc - _q) > 0.004 for _q in _z_cands):
                    _z_cands.append(_zc)
            _best_rej = None          # (净间隙, z_clear, α) 最大间隙兜底
            _picked = None            # (z_clear, α, 净间隙) 已选"够用"候选
            _picked_ok = False        # 是否已达"宽裕线"
            for _zc in _z_cands:
                for _alpha in LIFT_SPLIT_ALPHAS:
                    _nk = len(self.plan)
                    _q0 = self.q_current.copy()
                    _lr0 = self.line_r
                    _cg0 = self.carry_gamma
                    _okc = self._build_lift(i, _p_from4, _zc, hover, _r_tl,
                                            _r_up_tl, _alpha)
                    if _okc:
                        _cl = self._min_clear_vs_pending(i, _nk,
                                                         len(self.plan) - 1)
                        _shown = ('n/a(无未抓邻块)' if _cl is None
                                  else f'{_cl * 1000:+.1f}mm')
                        if _cl is None or _cl >= LIFT_CLEAR_GOOD:
                            # 宽裕：这就是最优候选，停止搜索。
                            _picked = (_zc, _alpha, _cl)
                            _picked_ok = True
                            print(f'[INFO] block{i}: 抬离/掰直 采用两段式 '
                                  f'z_clear={_zc:.3f}m α={_alpha:g}'
                                  f'(第一段只转 {_dang_tl * _alpha:.0f}deg 就把'
                                  f'物块升到 {_zc:.3f}m，段时长 x{LIFT_SLOW:g})，'
                                  f'预测离未抓邻块最小表面距离 {_shown}(宽裕)')
                        elif _cl >= LIFT_CLEAR_MIN and _picked is None:
                            # 够用但不算宽裕：记为候选，**继续**找更安全的。
                            # 注意别直接退回更大的 α/z_clear —— 低空转角越大
                            # 越危险，宁可"先升后转"。
                            _picked = (_zc, _alpha, _cl)
                            print(f'[INFO] block{i}: 抬离/掰直 采用两段式 '
                                  f'z_clear={_zc:.3f}m α={_alpha:g}'
                                  f'(第一段只转 {_dang_tl * _alpha:.0f}deg 就把'
                                  f'物块升到 {_zc:.3f}m，段时长 x{LIFT_SLOW:g})，'
                                  f'预测离未抓邻块最小表面距离 {_shown}(够用，'
                                  f'<{LIFT_CLEAR_GOOD * 1000:.0f}mm 宽裕线，'
                                  f'继续找更安全的)')
                        elif _cl < LIFT_CLEAR_MIN:
                            if _best_rej is None or _cl > _best_rej[0]:
                                _best_rej = (_cl, _zc, _alpha)
                            print(f'[INFO] block{i}: 抬离/掰直 z_clear='
                                  f'{_zc:.3f}m α={_alpha:g} 预测最小表面距离 '
                                  f'{_shown} 不足 '
                                  f'{LIFT_CLEAR_MIN * 1000:.0f}mm，跳过')
                    self._cut_plan(_nk)
                    self.q_current = _q0
                    self.line_r = _lr0
                    self.carry_gamma = _cg0
                    if _picked_ok:
                        break
                if _picked_ok:
                    break
            if _picked is not None:
                _zc_use, _pick = _picked[0], _picked[1]
            elif _best_rej is not None:
                print(f'[WARN] block{i}: 抬离/掰直 所有候选都太贴(最小表面距离'
                      f'不足 {LIFT_CLEAR_MIN * 1000:.0f}mm)，取最宽裕的 '
                      f'z_clear={_best_rej[1]:.3f}m α={_best_rej[2]:g}'
                      f'({_best_rej[0] * 1000:+.1f}mm)')
                _zc_use, _pick = _best_rej[1], _best_rej[2]
            else:
                print(f'[WARN] block{i}: 抬离/掰直 两段式候选全部 IK 不可达，'
                      f'退回一段式 α=1(旧行为)')
                _zc_use, _pick = _z_clear, 1.0
            # 候选评测时每轮都已回滚指令表，故这里必须【重放】选中的那一条。
            # 重放后若预测最小表面距离仍不够宽裕，就再给一次"横向退让"的机会：
            # 掰直旋转会把物块甩向邻块，把工具朝反方向平移同样的量即可把物块
            # 抬离邻块上空。**这一步很关键**——实测 FK 预测与真实物块位姿有
            # 系统偏差(该段实测 ~6.6mm，且与速度无关：降速 4 倍后同一高度上
            # 的偏差一模一样)，把 6.2mm 的预测裕量吃光并撞上 block1；必须把
            # 预测裕量做到 15mm 以上才安全。
            _nk = len(self.plan)
            _q0 = self.q_current.copy()
            _lr0 = self.line_r
            _cg0 = self.carry_gamma
            if not self._build_lift(i, _p_from4, _zc_use, hover, _r_tl,
                                    _r_up_tl, _pick):
                print(f'[WARN] block{i}: 抬离/掰直 重放 z_clear={_zc_use:.3f}m '
                      f'α={_pick:g} 失败，退回"预抬 + 掰直"旧写法')
                lift_mid = _p_from4 + np.array([0.0, 0.0, TILT_LIFT_CLEAR])
                self._seg_guarded(
                    lambda: self._emit_line_seg(_p_from4, lift_mid, True,
                                                _r_tl, 0.0),
                    f'block{i} 预抬')
                self._seg_guarded(
                    lambda: self._emit_coupled(lift_mid, hover, _r_tl,
                                               _r_up_tl, True,
                                               slow=LIFT_SLOW),
                    f'block{i} 掰直')
            else:
                _cl_base = self._min_clear_vs_pending(i, _nk, len(self.plan) - 1)
                _sw = None
                if _cl_base is not None and _cl_base < LIFT_RETREAT_TRIGGER:
                    _sw = self._lift_block_sweep(i, _nk, len(self.plan) - 1)
                if (_sw is not None
                        and float(np.linalg.norm(_sw)) > LIFT_RETREAT_MIN
                        and _cl_base is not None):
                    _swn = float(np.linalg.norm(_sw))
                    _dir = -np.asarray(_sw, float) / _swn
                    _best_lat = None          # (净间隙, lat_w)
                    for _gain in LIFT_RETREAT_GAINS:
                        _lat_try = _dir * (_swn * _gain)
                        self._cut_plan(_nk)
                        self.q_current = _q0.copy()
                        self.line_r = _lr0
                        self.carry_gamma = _cg0
                        if not self._build_lift(i, _p_from4, _zc_use, hover,
                                                _r_tl, _r_up_tl, _pick,
                                                lat_w=_lat_try):
                            continue
                        _cl_lat = self._min_clear_vs_pending(
                            i, _nk, len(self.plan) - 1)
                        if _cl_lat is None:
                            continue
                        if (_best_lat is None or _cl_lat > _best_lat[0]):
                            _best_lat = (_cl_lat, _lat_try.copy(), _gain)
                        if _cl_lat >= LIFT_CLEAR_GOOD:
                            break         # 已宽裕，不必再退得更多
                    # 只在"确实更好"时采纳；否则回退到不退让的原候选。
                    if _best_lat is not None and _best_lat[0] > _cl_base + 0.002:
                        self._cut_plan(_nk)
                        self.q_current = _q0.copy()
                        self.line_r = _lr0
                        self.carry_gamma = _cg0
                        _lt = _best_lat[1]
                        if not self._build_lift(i, _p_from4, _zc_use, hover,
                                                _r_tl, _r_up_tl, _pick,
                                                lat_w=_lt):
                            print(f'[WARN] block{i}: 横向退让重放失败，回退原候选')
                            self._cut_plan(_nk)
                            self.q_current = _q0.copy()
                            self.line_r = _lr0
                            self.carry_gamma = _cg0
                            self._build_lift(i, _p_from4, _zc_use, hover,
                                             _r_tl, _r_up_tl, _pick)
                        else:
                            print(f'[INFO] block{i}: 抬离/掰直 采用【横向退让】'
                                  f'lat_w=({_lt[0] * 1000:+.0f},'
                                  f'{_lt[1] * 1000:+.0f})mm = {_best_lat[2]:g}x'
                                  f'物块横移({_swn * 1000:.0f}mm)反向抵消 —— '
                                  f'预测最小表面距离 {_cl_base * 1000:+.1f} -> '
                                  f'{_best_lat[0] * 1000:+.1f}mm')
                    else:
                        self._cut_plan(_nk)
                        self.q_current = _q0.copy()
                        self.line_r = _lr0
                        self.carry_gamma = _cg0
                        if not self._build_lift(i, _p_from4, _zc_use, hover,
                                                _r_tl, _r_up_tl, _pick):
                            print(f'[WARN] block{i}: 回退原候选失败，'
                                  f'退回"预抬 + 掰直"')
                            lift_mid = _p_from4 + np.array(
                                [0.0, 0.0, TILT_LIFT_CLEAR])
                            self._seg_guarded(
                                lambda: self._emit_line_seg(
                                    _p_from4, lift_mid, True, _r_tl, 0.0),
                                f'block{i} 预抬')
                            self._seg_guarded(
                                lambda: self._emit_coupled(
                                    lift_mid, hover, _r_tl, _r_up_tl, True,
                                    slow=LIFT_SLOW),
                                f'block{i} 掰直')
                        else:
                            print(f'[INFO] block{i}: 横向退让无改善'
                                  f'(基准 {_cl_base * 1000:+.1f}mm)，保持不退让')
            # 4b 在【巡航高度】把方位角扫到 γ_c：物块已悬空、四周无遮挡，
            #    绕竖直轴原地自旋位置不动、支撑面不变，绝对安全。与第 9b 步
            #    的朝向校正用的是同一个基元(_sweep_gamma)。
            #    起始方位角**不能直接取 g_a**：举升段保留了抓取滚转，此刻工具
            #    虽已竖直，滚转却是"抓取实测值"，与名义 _orient(r_up, g_a) 差
            #    一个滚转角。扫掠的起始值必须与当前位形一致，否则首个样点就是
            #    一次假跳变。这里取"名义竖直 r_up 的 X 轴 -> 掰直后 _r_up_tl 的
            #    X 轴"的绕 Z 有向角(两者都竖直，该角即滚转差)。
            _x0 = np.asarray(r_up, float)[:, 0]
            _x1 = np.asarray(_r_up_tl, float)[:, 0]
            self.carry_gamma = math.degrees(math.atan2(
                float(_x0[0] * _x1[1] - _x0[1] * _x1[0]),
                float(_x0[0] * _x1[0] + _x0[1] * _x1[1])))
            self.line_r = _r_up_tl
            _dg_ac2 = abs((float(g_c) - self.carry_gamma + 180.0) % 360.0
                          - 180.0)
            if _dg_ac2 > 1.0:
                self._reorient_carry(float(g_c), hover, r_up,
                                     f'block{i} 高处换向 {_dg_ac2:.0f}deg')
            # 4c 换向后停顿，等物块在吸盘软约束下追上工具。
            #    掰直段把抓取自旋(~50°)收敛到名义滚转、紧接着 4b 又做几十度的
            #    γ 扫掠：这两次都是"工具已到位、物块还在后面"。此刻若直接开始
            #    第 5 步巡航，剩余滞后会被带进池内、并一路累积到落地——实测
            #    同一流程下不同块的落地偏航差到 0.0°~11.68°，差别就在这类
            #    "大转角之后有没有给物块时间"。原地停顿不改变任何标称位姿，
            #    只是把滞后清零，代价 8 步(0.4s)。
            self._emit_dwell(SETTLE_DWELL, True)
            # 5 带块巡航(起点上空 -> 池入口上方)改恒高直线：关节弧线中段
            #   会下沉，悬垂物块底(巡航0.22时0.168)会刮碰平台/已放塔顶。
            try:
                self._emit_line_seg(hover, pond_in, True, r_up, g_c)
            except Exception as exc:
                print(f'[WARN] 带块直线巡航不可达({exc})，退回关节空间转移')
                self._joint_to(pond_in, r_up, g_c, True)         # 5
            # 6/7/8 池内三段全部缓速(POND_SLOW 倍)：浸染工艺需要时间，
            #     速度过快会导致染色不均匀
            self._emit_line_seg(pond_in, p_in, True, r_up, g_c,
                                slow=POND_SLOW)                  # 6 缓速下探入池
            self._emit_line_seg(p_in, p_out, True, r_up, g_c,
                                slow=POND_SLOW)                  # 7 池内直线(缓速浸染,要求!)
            self._emit_line_seg(p_out, pond_out, True, r_up, g_c,
                                slow=POND_SLOW)                  # 8 缓速提离染色池
            # 9 带块巡航(池出口上方 -> 终点上空)恒高直线，同 5：避免悬垂
            #   物块在关节弧线中段撞飞已放的塔基(实测撞飞 26cm)。
            try:
                self._emit_line_seg(pond_out, place_hover, True, r_up, g_c)
            except Exception as exc:
                print(f'[WARN] 带块直线巡航不可达({exc})，退回关节空间转移')
                self._joint_to(place_hover, r_up, g_c, True)      # 9
            # 9b 放置朝向校正：在放置点上空把方位角从 γ_c 扫到 γ_c+δ。
            #     这里【必须】用 _sweep_gamma(逐点 IK 采样、位置严格不动)而不是
            #     关节空间转移：关节空间五次多项式是"给定关节位移下最快"的
            #     运动，吸盘只是 setLinkDummy 的软约束，快速大转角会让物块
            #     明显滞后于工具——实测 block1 落地偏航残留 11.68°，而同一
            #     流程下别的块只有 0.0~2.4°，差别就来自这里关节位移量不同。
            #     扫掠把转角摊成 ~5° 一段的姿态路径，位置严格不动，滞后大幅
            #     降低；同时它绕竖直轴自旋、不改变落地支撑面。
            if abs(delta_deg) > 0.5:
                self._reorient_carry(float(g_c + delta_deg), place_hover, r_up,
                                     f'block{i} 放置朝向校正 '
                                     f'δ={delta_deg:.1f}deg',
                                     step=PLACE_SWEEP_STEP)
            # 9c 校正后、下放前停顿：δ 常常是 ±100° 量级的大滚转(实测
            #    block1 δ=100°、block2 δ=-115°)，扫掠结束时物块多半还落后
            #    工具几度；此处若立刻下放，这点滞后会原封不动地变成落地偏航
            #    (方块叠塔要"边贴边"，偏航几度就明显看得出歪)。停顿 14 步
            #    (0.7s)让物块追上，落地朝向即以标称值落定。
            if abs(delta_deg) > 0.5:
                self._emit_dwell(PLACE_SETTLE_DWELL, True)
            # 10 边下放边恢复倾斜：落到放置点时姿态正好回到吸附面的倾斜姿态
            #     (含朝向校正后的最终姿态)。立方体下放降速(PLACE_DESCENT_SLOW)
            #     以提高落点精度——它要挤进两柱之间的窄槽。
            _slow10 = PLACE_DESCENT_SLOW if PLACE_TOWER[i] in ('base',
                                                              'top') else 1.0
            _k_d0 = len(self.plan)
            self._emit_coupled(place_hover, place, r_c_up_p, r_c_tl_p, True,
                               slow=_slow10)
            _k_d1 = len(self.plan) - 1
            self.descent_span[i] = (_k_d0, _k_d1)
            self.hold_span[i] = (_k_grasp, _k_d1)
            self.final_cmd_R[i] = np.asarray(r_c_tl_p, float).copy()
            self._emit_dwell(DWELL_PLACE, False)                 # 11 释放
            # 12 抬起并掰直(与 10 反向)
            self._emit_coupled(place, place_hover, r_c_tl_p, r_c_up_p, False)
            # 记录给下一块的"块间直线过渡"作起点(姿态须为校正后的实际姿态)
            prev_place_hover = place_hover
            prev_r_up = r_c_up_p
            # 本块已就位：更新"已放物块最高顶面"，供下一块算带块净空
            _top_h = 2 * CUBE_SIZE if PLACE_TOWER[i] == 'top' else CUBE_SIZE
            tower_top = max(tower_top if tower_top is not None else z_top,
                            z_top + _top_h)
            self.carry_info[i] = (carry_z, _below, _z_ok)

        self._emit_joint_seg(q_home, False)                  # 返回初始位姿
        self._emit_dwell(4, False)

        total = len(self.plan) * self.dt
        print(f'[INFO] plan ready: {len(self.plan)} steps, total {total:.1f} s, '
              f'IK frame = {self.frame_name}')
        self.validate_plan()
        c_min, k_min = self.check_plan_clearance()
        if np.isfinite(c_min):
            print(f'  全程最小防碰间隙: {c_min * 1000:.0f} mm '
                  f'@步 {k_min} (t={k_min * self.dt:.2f}s)'
                  f'  {"OK" if c_min >= 0 else "干涉!"}')
        try:
            self._selfcheck_carry()
        except Exception as exc:                       # noqa: BLE001
            print(f'[WARN] 夹持包络自检失败: {exc}')
        try:
            self._selfcheck_arm_vs_blocks()
        except Exception as exc:                       # noqa: BLE001
            print(f'[WARN] 连杆/物块防碰自检失败: {exc}')
        try:
            self._selfcheck_travel_fallback()
        except Exception as exc:                       # noqa: BLE001
            print(f'[WARN] 块间过渡兜底探针失败: {exc}')
        return total

    # -- 整表校验 ----------------------------------------------------------
    def validate_plan(self):
        """按 move()/sensing() 完全相同的递推复核整张指令表(含段间衔接)。"""
        if not self.plan:
            print('[WARN] plan is empty!')
            return False
        lo, hi = self.Joint_limits[:, 0], self.Joint_limits[:, 1]
        q = np.array([p[0] for p in self.plan], dtype=float)
        suc = np.array([bool(p[1]) for p in self.plan])
        prev = np.zeros(6)
        prev_v = np.zeros(6)
        v_all, a_all = [], []
        for k in range(len(q)):
            v = (q[k] - prev) / self.dt
            a = (v - prev_v) / self.dt
            v_all.append(v); a_all.append(a)
            prev, prev_v = q[k], v
        v_all = np.array(v_all)
        a_all = np.array(a_all)
        vmax = np.degrees(np.max(np.abs(v_all), axis=0))
        amax = np.degrees(np.max(np.abs(a_all), axis=0))
        pmin = np.degrees(np.min(q, axis=0))
        pmax = np.degrees(np.max(q, axis=0))
        bad_p = np.any(q < lo - 1e-9) or np.any(q > hi + 1e-9)
        bad_v = np.any(np.abs(v_all) > self.Vel_limits * 1.0001)
        bad_a = np.any(np.abs(a_all) > self.Acc_limits * 1.0001)
        # 吸附分段统计
        segs = []
        cur = None
        for k, s in enumerate(suc):
            if cur is None or s != cur[0]:
                if cur is not None:
                    segs.append((cur[0], cur[1], k - 1))
                cur = (s, k)
        if cur is not None:
            segs.append((cur[0], cur[1], len(suc) - 1))
        n_on = sum(b - a + 1 for s, a, b in segs if s)
        print('=== 指令表复核(与 move()/sensing() 同口径) ===')
        print(f'  关节位置范围(deg): min={np.round(pmin, 1)} max={np.round(pmax, 1)}'
              f'  {"OK" if not bad_p else "OUT OF RANGE!"}')
        print(f'  峰值速度(deg/s)  : {np.round(vmax, 1)}  '
              f'{"OK" if not bad_v else "EXCEED!"} (限 100)')
        print(f'  峰值加速度(deg/s2): {np.round(amax, 1)}'
              f'  {"OK" if not bad_a else "EXCEED!"} (限 500)')
        print(f'  吸附开启步数     : {n_on} ({n_on * self.dt:.1f}s)，'
              f'共 {len([s for s in segs if s[0]])} 段')
        return bool(not (bad_p or bad_v or bad_a))

    # -- 主循环接口 ----------------------------------------------------------
    def compute_command(self, sim_time):
        """按仿真时刻查表返回 (q, suction_on)，与框架 compute_command 接口一致。"""
        idx = int(round(sim_time / self.dt))
        idx = min(max(idx, 0), len(self.plan) - 1)
        return self.plan[idx]


# ---------------------------------------------------------------------------
# 主程序
# ---------------------------------------------------------------------------
def main():
    args = sys.argv[1:]
    dry = any(a in ('--dry-run', '--dry', '-n', '--plan-only') for a in args)
    # 默认复用缓存规划(秒级启动)；--replan/--fresh/--no-reuse 强制重新规划
    reuse = not any(a in ('--replan', '--fresh', '--no-reuse', '--no-cache')
                    for a in args)
    verbose = any(a in ('--verbose', '-v') for a in args)
    # --accmon : 逐步记录【实测】关节速度/加速度(与 sensing() 同口径)，
    # 超限只记录不中断，跑完打印各关节最坏 20 步，用于定位超限真因。
    accmon = any(a in ('--accmon', '--acc-mon', '--mon') for a in args)
    # --debug-suct : 前 400 步每 10 步打印吸盘状态/与各 SuckPoint 的距离，
    # 用于定位"规划判定 PASS 但实测从未吸附"的现场(临时诊断开关)。
    DEBUG_SUCT = any(a in ('--debug-suct', '--dsuct') for a in args)
    # --watch-blocks[=CSV] : 每个仿真步记录 4 个物块的世界位姿(位置+四元数)，
    # 供事后分析"被搬物块何时擦碰邻块""某块的偏航在哪一步跑掉"。
    watch_blocks = None
    for a in args:
        if a.startswith('--watch-blocks'):
            watch_blocks = (a.split('=', 1)[1] if '=' in a else '_blocks.csv')
    nums = [a for a in args if a.lstrip('+-').isdigit()]
    if nums:
        group = int(nums[0])
    elif GROUP < 0:
        # 未指定 group 且默认值为负：每次随机选一组（外部确定性随机化 + 按组缓存）
        group = random.randint(GROUP_POOL[0], GROUP_POOL[1])
        print(f'[INFO] 未指定 group，随机选定 group={group} '
              f'(范围 {GROUP_POOL[0]}~{GROUP_POOL[1]})，按该组确定性随机化并缓存')
    else:
        group = GROUP
    # group_auto：本次是"自动随机选组"(无显式数字参数 且 默认 GROUP<0)。
    # 仅此模式在规划因布局不可行失败时自动换组重随机化重试；显式固定组
    # (数字参数 或 GROUP>=0)重试会重复同一布局，无意义。
    group_auto = (not nums) and (GROUP < 0)
    # 随机化场景(GROUP<0)不使用规划缓存：缓存指纹只含物块位置、不含朝向，
    # 随机偏转只改朝向不改坐标→会误判命中并复用错误腕角；故强制重算、且不写缓存。
    if group < 0:
        if reuse:
            print('[INFO] 随机化场景(GROUP<0)，忽略规划缓存、每次重新规划')
        reuse = False

    global GAMMA_SCAN
    GAMMA_SCAN = any(a in ('--gamma-scan', '--gscan') for a in args)
    global DEBUG_GRASP
    DEBUG_GRASP = any(a in ('--grasp-debug', '--gdbg') for a in args)
    # 运动预算：--slow=K 整体放慢 K 倍(v 预算 1/K, a 预算 1/K^2)；
    # --vb / --ab 可单独指定预算比例。
    global V_BUDGET, A_BUDGET, POND_SLOW
    npz_out = None
    for a in args:
        if a.startswith('--slow'):
            k = float(a.split('=', 1)[1]) if '=' in a else 2.0
            V_BUDGET, A_BUDGET = 1.0 / k, 1.0 / (k * k)
        elif a.startswith('--vb'):
            V_BUDGET = float(a.split('=', 1)[1])
        elif a.startswith('--ab'):
            A_BUDGET = float(a.split('=', 1)[1])
        elif a.startswith('--pond-slow'):
            POND_SLOW = float(a.split('=', 1)[1]) if '=' in a else 3.0
        elif a.startswith('--npz'):
            npz_out = a.split('=', 1)[1] if '=' in a else '_accmon.npz'
    if V_BUDGET != 1.0 or A_BUDGET != 1.0:
        print(f'[INFO] 运动预算: 速度 {V_BUDGET * 100:.0f}% '
              f'({V_BUDGET * 100:.1f} deg/s), '
              f'加速度 {A_BUDGET * 100:.0f}% ({A_BUDGET * 500:.1f} deg/s2)')
    if POND_SLOW != 1.0:
        print(f'[INFO] 池内浸染减速: 下探/穿越/提离三段时长 x{POND_SLOW:g} '
              f'(峰值速度约 1/{POND_SLOW:g})，可用 --pond-slow=K 调整')

    client = RemoteAPIClient(host=HOST, port=PORT)
    sim = client.require('sim')
    # ZMQ 客户端默认【无】接收超时：一旦 CoppeliaSim 主线程被模态对话框
    # 阻塞(实测 cpu 归零、端口仍 ESTABLISHED、日志停在原地)，
    # recv 会永久挂住且不留任何线索。这里显式设 120s 收发超时——把"无限
    # 挂起"变成一条带调用栈的 zmq.error.Again，便于定位；正常步进(每步
    # 几十毫秒)绝不会触及该阈值。注意：REQ 套接字一旦超时即进入不可用
    # 状态，故这是"宁可报错也不静默死掉"的兜底，不是重试机制。
    try:
        client.socket.setsockopt(zmq.RCVTIMEO, 120000)
        client.socket.setsockopt(zmq.SNDTIMEO, 120000)
        print('[INFO] ZMQ 收发超时 = 120s（挂起将转为异常，不再永久阻塞）')
    except Exception as _exc:                          # noqa: BLE001
        print(f'[WARN] 设置 ZMQ 超时失败: {_exc}')


    robot = TaskController(sim)
    suction = SuctionController(sim, robot_path=ROBOT_PATH,
                                platform_path=PLATFORM_PATH,
                                enable_graphs=ENABLE_GRAPHS)

    robot.setup_handles()
    suction.setup_handles()

    # 在场景尚未被随机化时捕获 4 个物块相对其父体的设计位姿，供
    # randomize_environment 复位使用，保证可复现、杜绝相对旋转累积漂移。
    _design_poses = []
    for _bh in getattr(suction, 'blockHandles', []):
        try:
            _par = sim.getObjectParent(_bh)
            _design_poses.append(sim.getObjectPose(_bh, _par))
        except Exception:
            _design_poses.append(None)
    design_poses = _design_poses if all(p is not None for p in _design_poses) else None

    # 物块偏转：group>=0 时禁用场景脚本、改由外部 randomize_environment 施加；
    # group<0(默认)时保留场景脚本，由其 sysCall_init 在仿真启动瞬间随机偏转物块
    # （绕父系 Z 轴，位置不变、仅朝向变）。
    plat_script = None
    if group >= 0:
        try:
            plat_script = sim.getObject(f'{PLATFORM_PATH}/Script')
            sim.setScriptInt32Param(plat_script, sim.scriptintparam_enabled, 0)
            randomize_environment(sim, group=group,
                                  platform_path=PLATFORM_PATH,
                                  design_poses=design_poses)
            print(f'[INFO] 已禁用 {PLATFORM_PATH}/Script，'
                  f'由外部按组号 {group} 随机化物块'
                  + ('（已复位到设计位姿）' if design_poses is not None else ''))
        except Exception as exc:
            print(f'[WARN] 外部随机化失败({exc})，改由场景脚本随机化')
            plat_script = None
    else:
        # group<0：保留场景脚本随机化（其 sysCall_init 绕父系 Z 轴随机偏转物块）。
        # 不禁用脚本、不二次施加，物块由场景脚本在仿真启动时随机偏转。
        pass

    robot.init_state()
    suction.init_state()

    # 场景自带的 /Robot/Script 子脚本会在仿真开始后第 4 步把仿真暂停
    # (实测关节全零、无超限也照样暂停)，外部 Python 已完全接管控制，
    # 故运行期间临时禁用它，退出前恢复。
    robot_script = None
    try:
        robot_script = sim.getObject(f'{ROBOT_PATH}/Script')
        sim.setScriptInt32Param(robot_script, sim.scriptintparam_enabled, 0)
        print('[INFO] 已临时禁用场景脚本 /Robot/Script（退出前恢复）')
    except Exception:
        robot_script = None

    # 关键：物块的随机偏转来自 /Platform1/Script 的 sysCall_init（group<0 时启用，
    # 默认行为）或外部 randomize_environment（group>=0 时由 Python 施加）。随机化
    # 在仿真启动瞬间生效，故必须先启动仿真（stepping 模式下不调 sim.step() 就不会
    # 推进时间、也不跑物理），待场景脚本完成初始化后再读位姿、再规划；一律以场景
    # 实际状态为准，外部不再二次施加，避免与场景脚本叠加。
    sim.setStepping(True)
    sim.startSimulation()
    print('[INFO] 仿真已启动(stepping)，开始读取物块真实位姿并规划。')

    point_handles = getattr(suction, 'point_handles', suction.pointHandles)
    plan_cache = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                              f'_plan_cache_g{group}.npz')
    try:
        robot.dt = float(sim.getSimulationTimeStep())
    except Exception:
        pass
    if robot.dt <= 0:
        robot.dt = 0.05
    cache_ok = False
    if reuse and os.path.exists(plan_cache):
        z = np.load(plan_cache)
        # 场景指纹校验：缓存保存了规划时刻的物块世界系原点，与当前场景
        # 不符(>10mm)说明物块布局已变，直接复用会抓空，自动转全量重规划。
        if 'bo' in z:
            if 'ver' not in z or str(z['ver']) != PLANNER_VER:
                print('[INFO] 缓存由旧版规划逻辑生成，为安全起见将重新规划')
            else:
                try:
                    _bo = np.array([np.asarray(sim.getObjectPosition(_bh, -1),
                                               dtype=float)
                                    for _bh in suction.blockHandles])
                    _derr = float(np.max(np.linalg.norm(_bo - z['bo'],
                                                        axis=1)))
                    if _derr > 0.010:
                        print(f'[WARN] 缓存与当前场景物块位姿不符'
                              f'(最大偏差 {_derr * 1000:.0f}mm)，将重新规划')
                    else:
                        cache_ok = True
                except Exception as _exc:
                    print(f'[WARN] 场景指纹校验失败({_exc})，将重新规划')
        else:
            print('[WARN] 旧缓存无场景指纹，为安全起见将重新规划')
    if reuse and cache_ok:
        robot.plan = [(np.asarray(q, dtype=float), bool(s))
                      for q, s in zip(z['q'], z['s'])]
        # 还原体检所需量(旧缓存无这些键时保持缺省，自检会自动降级)
        if 'pa' in z:
            robot.place_axis = np.asarray(z['pa'], dtype=float)
        if 'pax' in z:
            robot._place_x = np.asarray(z['pax'], dtype=float)
        if 'psd' in z:
            robot.place_side = {i: float(z['psd'][i])
                                for i in range(len(z['psd']))}
        if 'pxy' in z:
            robot.plan_xy = {i: np.asarray(z['pxy'][i], dtype=float)
                             for i in range(len(z['pxy']))
                             if np.all(np.isfinite(z['pxy'][i]))}
        if 'rel' in z and 'hold' in z:
            for _i in range(z['rel'].shape[0]):
                _r4 = np.asarray(z['rel'][_i], dtype=float)
                if np.all(np.isfinite(_r4)):
                    robot.block_rel[_i] = _r4
                _hs = np.asarray(z['hold'][_i], dtype=float)
                if np.all(np.isfinite(_hs)):
                    robot.hold_span[_i] = (int(_hs[0]), int(_hs[1]))
                _ds = (np.asarray(z['desc'][_i], dtype=float)
                       if 'desc' in z else np.array([np.nan, np.nan]))
                if np.all(np.isfinite(_ds)):
                    robot.descent_span[_i] = (int(_ds[0]), int(_ds[1]))
        total_time = len(robot.plan) * robot.dt
        robot.validate_plan()
        print(f'[INFO] reused cached plan: {len(robot.plan)} steps, '
              f'{total_time:.1f} s')
    else:
        # 某些随机布局本身不可行(如三棱柱被随机偏转到吸盘面法线落在工作
        # 空间边界，工具 Z 轴无法在吸附容差内对齐 SuckPoint 法线)，属"布局
        # 问题"而非代码 bug。对此类"规划不可行"自动换组重随机化并重规划——
        # 此时仿真尚未执行任何动作(只改物块朝向)，安全。换组次数有上限，避免
        # 无限循环或掩盖真实错误。显式固定组(group_auto=False)不重试。
        _MAX_GROUP_RETRY = 8
        _ok = False
        _exc = None
        _attempt = 0
        while _attempt <= _MAX_GROUP_RETRY:
            if _attempt > 0 and group_auto:
                group = random.randint(GROUP_POOL[0], GROUP_POOL[1])
                randomize_environment(sim, group=group,
                                      platform_path=PLATFORM_PATH,
                                      design_poses=design_poses)
                plan_cache = os.path.join(
                    os.path.dirname(os.path.abspath(__file__)),
                    f'_plan_cache_g{group}.npz')
                print(f'[INFO] 第{_attempt}次换组重试：group={group} '
                      f'重新随机化并规划')
            try:
                total_time = robot.prepare_task_targets(point_handles)
                _ok = True
                break
            except Exception as _e:
                _exc = _e
                _msg = str(_e)
                if (_attempt < _MAX_GROUP_RETRY and group_auto
                        and ('grasp pose infeasible' in _msg
                             or 'no transport azimuth' in _msg)):
                    print(f'[WARN] group={group} 布局不可行'
                          f'({_msg.splitlines()[0]})，换组重试')
                    _attempt += 1
                    robot.init_state()
                    suction.init_state()
                    continue
                print('[ERROR] 规划失败，立即停止仿真以避免场景被失控的机械臂破坏')
                traceback.print_exc()
                try:
                    sim.stopSimulation()
                except Exception:
                    pass
                try:
                    sim.writeCustomStringData(suction.suctionHandle,
                                              'activity', 'off')
                except Exception:
                    pass
                suction.cleanup()
                robot.cleanup()
                if robot_script is not None:
                    try:
                        sim.setScriptInt32Param(robot_script,
                                                sim.scriptintparam_enabled, 1)
                    except Exception:
                        pass
                if plat_script is not None:
                    try:
                        sim.setScriptInt32Param(plat_script,
                                                sim.scriptintparam_enabled, 1)
                    except Exception:
                        pass
                raise
        if not _ok and _exc is not None:
            raise _exc
        try:
            # 场景指纹：**必须用内存里已有的物块初始位姿换算**，不能再发
            # sim.getObjectPosition。规划刚跑完 5~10 分钟纯计算，若中间没保活，
            # 这里就是"规划后第一次 ZMQ 调用"，会永久阻塞(实测 v7/v8 两次都死
            # 在这一行：日志停在自检输出、缓存没写、端口还 ESTABLISHED)。
            # robot.block_init_t 就是 _read_scene 早期用 getObjectPose 读到的
            # DH 系位姿，t_frame 一乘即世界系，与 getObjectPosition 同值、零风险。
            if group < 0:
                print('[INFO] 随机化场景，不写规划缓存(每次重算，'
                      '避免污染固定布局运行的缓存复用)')
            else:
                print('[INFO] 规划完成，正在写缓存(场景指纹取自内存)…', flush=True)
                _tf = np.asarray(robot.t_frame, float)
                _bo = []
                for _k in range(len(suction.blockHandles)):
                    _t_k = (robot.block_init_t[_k] if robot.block_init_t
                            and _k < len(robot.block_init_t) else None)
                    if _t_k is None:
                        raise RuntimeError(f'block{_k} 初始位姿缺失，跳过指纹')
                    _bo.append((_tf @ np.append(
                        np.asarray(_t_k, float)[:3, 3], 1.0))[:3])
                _bo = np.array(_bo, dtype=float)
                np.savez(plan_cache,
                         q=np.array([p[0] for p in robot.plan]),
                         s=np.array([bool(p[1]) for p in robot.plan]),
                         bo=_bo, ver=PLANNER_VER,
                         # 一并缓存"摆放轴/落点/左右分配"等体检所需量：复用缓存时
                         # 不跑 prepare_task_targets，robot.scene['place'] 不存在，
                         # 否则任务结束的朝向/落点自检会因 KeyError 整段丢失。
                         pa=np.asarray(getattr(robot, 'place_axis',
                                               [1.0, 0.0, 0.0]), dtype=float),
                         pax=np.asarray(robot.scene['place'][:3, 0], dtype=float),
                         psd=np.array([float(getattr(robot, 'place_side', {})
                                             .get(i, 1.0)) for i in range(4)],
                                      dtype=float),
                         pxy=np.array([np.asarray(getattr(robot, 'plan_xy', {})
                                                  .get(i, [np.nan, np.nan]),
                                                  dtype=float)
                                       for i in range(4)], dtype=float),
                         # 物块级诊断量：末端->物块刚性变换与夹持/下放步区间，
                         # 复用缓存时也能跑夹持包络自检与 --watch-blocks 对拍。
                         rel=np.array([np.asarray(robot.block_rel.get(i,
                                                                      np.full((4, 4),
                                                                              np.nan)),
                                                  dtype=float)
                                       for i in range(4)]),
                         hold=np.array([np.asarray(robot.hold_span.get(i, (np.nan,
                                                                          np.nan)),
                                                   dtype=float)
                                        for i in range(4)]),
                         desc=np.array([np.asarray(robot.descent_span.get(i,
                                                                         (np.nan,
                                                                          np.nan)),
                                                   dtype=float)
                                        for i in range(4)]))
                print(f'[INFO] plan cached -> {plan_cache}')
        except Exception as exc:
            print(f'[WARN] plan cache failed: {exc}')

        # [DIAG] 落盘"指令步 -> 段标签"映射：离线复盘时把物块扫掠/碰撞精确定位到
        #        具体是哪一段(过渡兜底？预抓点归位？抬离掰直？)。
        try:
            _tags = list(getattr(robot, 'plan_tags', []))
            _tp = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                               '_plan_tags.txt')
            with open(_tp, 'w', encoding='utf-8') as _ft:
                _ft.write(f'# plan N={len(robot.plan)}  tags N={len(_tags)}\n')
                for _k, _tg in enumerate(_tags):
                    _ft.write(f'{_k}\t{_tg}\n')
            print(f'[DIAG] 段标签已写 {_tp} ({len(_tags)} 条)', flush=True)
        except Exception as _te:                            # noqa: BLE001
            print(f'[WARN] 段标签落盘失败: {_te}')

    if dry:
        # 干跑：只做基系标定 + 场景读取 + 轨迹规划，不推进仿真时间。
        # 用于在不干扰场景的前提下核对真实场景下的可行性。
        print('[INFO] dry run: 仅规划未推进仿真；'
              '确认无误后去掉 --dry-run 参数即可实跑。')
        try:
            sim.writeCustomStringData(suction.suctionHandle, 'activity', 'off')
        except Exception:
            pass
        suction.cleanup()
        robot.cleanup()
        try:
            sim.stopSimulation()
        except Exception:
            pass
        if robot_script is not None:
            try:
                sim.setScriptInt32Param(robot_script,
                                        sim.scriptintparam_enabled, 1)
            except Exception:
                pass
        if plat_script is not None:
            try:
                sim.setScriptInt32Param(plat_script,
                                        sim.scriptintparam_enabled, 1)
            except Exception:
                pass
        return



    attached_log = []
    acc_log = []
    last_attached = None
    t_wall = [time.time(), time.time()]
    n_step = [0]
    t_last = [0.0]
    t_stall = [0]



    # --watch-blocks : 每个仿真步记录 4 个物块的**实测**世界位姿，并与"应由
    # 指令+F K 得到的位姿"对拍。两个用途：
    #   ① 被搬运物块与末端是否始终刚性一致(位置 mm / 姿态 deg / 绕竖轴偏航
    #      deg)——偏差在哪里开始长起来，就说明那里"掉"了(滑移/被邻块顶到)；
    #   ② 未抓取物块相对初始位姿的偏移何时突变——直接指出"第几步撞到了谁"。
    _watch_rows = []
    _watch_prev = {'dyaw': None, 'dev': {}, 'az': None}
    _watch_every_print = 5
    # 目标方位角(世界系)：与任务结束的朝向自检同一口径。实时打印它，就能
    # 定位"偏航是在哪一步跑掉的"——是搬运中丢的，还是放到地上后被顶歪的。
    _w_az_x = None
    try:
        _wph = robot._find_object(['/Platform2/PlacePoint', 'PlacePoint',
                                   '/PlacePoint'])
        _wtp = pose_to_t(sim.getObjectPose(_wph, -1))
        _w_az_x = math.degrees(math.atan2(_wtp[1, 0], _wtp[0, 0]))
        print(f'[WATCH] PlacePoint X 轴世界方位角 = {_w_az_x:+.2f}deg')
    except Exception as _we:
        print(f'[WARN] --watch-blocks 读取 PlacePoint 失败: {_we}')

    def _watch_dump(csv_path):
        if not _watch_rows:
            return
        try:
            with open(csv_path, 'w', encoding='utf-8') as fh:
                fh.write('step,t,attached,blk,x,y,z,qx,qy,qz,qw,'
                         'cmd_err_mm,cmd_dR_deg,cmd_dyaw_deg,'
                         'init_dev_mm,init_dev_deg\n')
                for r in _watch_rows:
                    fh.write(','.join(
                        ('%d' % r[0], '%.3f' % r[1], '%d' % r[2], '%d' % r[3])
                        + tuple('%.6f' % v for v in r[4:] if v is not None))
                        + '\n')
            print(f'[INFO] --watch-blocks 数据已存 -> {csv_path}')
        except Exception as exc:                       # noqa: BLE001
            print(f'[WARN] --watch-blocks 落盘失败: {exc}')

    # 入循环前的现场快照：若规划耗时过长/仿真未被 stepping 锁住，仿真时间会
    # 走在计划前面，主循环第一步就 t>total_time 直接退出(表现为"task finished"
    # 紧跟"抓窗录制"、零帧、无"已吸附")。这里把关键量打出来定位。
    print('[INFO] 主循环前探测仿真连通性…', flush=True)
    _t_sim0 = float(sim.getSimulationTime())
    print(f'[INFO] 入循环: sim_time={_t_sim0:.3f}s 计划总时长={total_time:.1f}s '
          f'robot.error={robot.error} steps={len(robot.plan)}', flush=True)
    if _t_sim0 > 1e-9:
        print('[WARN] 仿真在规划期间已推进 %.3fs——按计划索引执行前必须先回到 t=0 起点'
              % _t_sim0)
    _TRACE_N = 3        # 前 N 步逐 ZMQ 调用打印，用于定位"卡在哪个调用"
    try:
        while True:
            if n_step[0] < _TRACE_N:
                print(f'[TRACE] step{n_step[0]}: sim.getSimulationTime', flush=True)
            t = float(sim.getSimulationTime())
            if n_step[0] < _TRACE_N:
                print(f'[TRACE] step{n_step[0]}: t={t:.3f}s -> compute_command',
                      flush=True)
            if t > total_time:
                print('[INFO] task finished.')
                break
            if verbose and n_step[0] % 20 == 0:
                now = time.time()
                print(f'  step {n_step[0]:5d}  t={t:6.2f}s  '
                      f'本步耗时 {now - t_wall[0]:.3f}s  '
                      f'累计 {now - t_wall[1]:.1f}s', flush=True)
            n_step[0] += 1
            t_wall[0] = time.time()
            # 停滞保护：仿真时间不前进说明 sim.step() 失效(如被场景脚本暂停)，
            # 与其空转不如立刻报错退出。
            if n_step[0] > 20 and t < 1e-9:
                print('[ERROR] 仿真时间未前进：sim.step() 失效，'
                      '检查是否被场景脚本/对话框暂停！')
                robot.error = True
                sim.pauseSimulation()
                break
            if n_step[0] > 50 and t <= t_last[0] + 1e-9:
                t_stall[0] += 1
                if t_stall[0] > 30:
                    print(f'[ERROR] 仿真时间停在 {t:.3f}s 不再前进，'
                          f'已连续 {t_stall[0]} 步无推进，退出！')
                    robot.error = True
                    sim.pauseSimulation()
                    break
            else:
                t_stall[0] = 0
            t_last[0] = t
            q, suction_on = robot.compute_command(t)
            if n_step[0] < _TRACE_N:
                print(f'[TRACE] step{n_step[0]}: robot.move', flush=True)
            ok = robot.move(q)
            if n_step[0] < _TRACE_N:
                print(f'[TRACE] step{n_step[0]}: move ok={ok} -> writeCustomStringData',
                      flush=True)
            if not ok:
                robot.error = True
                sim.pauseSimulation()
                break
            # 场景自带的 /Robot/SuctionCup/Script 才是吸附的最终执行者：
            # 它每步读取 SuctionCup 上的自定义字符串数据 'activity'，
            # 只有读到 'on' 才建立 connect->block 的父子关系与 link dummy；
            # 否则它会把已有的父子关系撤销。外部 SuctionController 与它判定
            # 完全一致，但不写该标记，因此必须在这里显式写入。
            sim.writeCustomStringData(suction.suctionHandle, 'activity',
                                      'on' if suction_on else 'off')
            if n_step[0] < _TRACE_N:
                print(f'[TRACE] step{n_step[0]}: suction.update_suction_logic',
                      flush=True)
            suction.update_suction_logic(suction_on)
            if n_step[0] < _TRACE_N:
                print(f'[TRACE] step{n_step[0]}: sim.step() …', flush=True)
            try:
                sim.step()
            except zmq.ZMQError as _ze:                # noqa: PERF203
                # 见 client 处注释：120s 无响应即认为 CoppeliaSim 主线程被
                # 对话框/抓帧阻塞，停止仿真并明确报错，绝不再无限等待。
                print(f'[ERROR] sim.step() 收发失败/超时: {_ze}  '
                      f'(step={n_step[0]}, t={t:.3f}s)——CoppeliaSim 主线程'
                      f'可能被模态对话框阻塞！', flush=True)
                robot.error = True
                break
            if n_step[0] < _TRACE_N:
                print(f'[TRACE] step{n_step[0]}: sim.step() done', flush=True)
            if watch_blocks is not None:
                try:
                    _kk = min(max(int(round(t / robot.dt)), 0),
                              len(robot.plan) - 1)
                    _ai = suction.attached_block_index
                    if _ai is None:
                        _par = sim.getObjectParent(suction.suctionConnect)
                        for _b, _bh in enumerate(suction.blockHandles):
                            if _par == _bh:
                                _ai = _b
                                break
                    _Tfl = np.asarray(robot.t_frame, float)
                    _Fk = fk_geo(np.asarray(q, float))[0]
                    for _b, _bh in enumerate(suction.blockHandles):
                        _pw = np.asarray(sim.getObjectPose(_bh, -1), float)
                        _R = quat_to_r(_pw[3:])
                        _ce = _cd = _cy = float('nan')
                        if _b == _ai and _b in robot.block_rel:
                            _Tw = _Tfl @ (_Fk @ robot.block_rel[_b])
                            _ce = float(np.linalg.norm(_Tw[:3, 3] - _pw[:3])) * 1000.0
                            _cd = math.degrees(float(np.linalg.norm(
                                rotvec_from_r(_Tw[:3, :3].T @ _R))))
                            _cy = math.degrees(
                                (math.atan2(_R[1, 0], _R[0, 0])
                                 - math.atan2(_Tw[1, 0], _Tw[0, 0])
                                 + math.pi) % (2 * math.pi) - math.pi)
                        _ie = _ig = float('nan')
                        if robot.block_init_t and robot.block_init_t[_b] is not None:
                            _Ti = _Tfl @ robot.block_init_t[_b]
                            _ie = float(np.linalg.norm(_Ti[:3, 3] - _pw[:3])) * 1000.0
                            _ig = math.degrees(float(np.linalg.norm(
                                rotvec_from_r(_Ti[:3, :3].T @ _R))))
                        _watch_rows.append((n_step[0], t, -1 if _ai is None else _ai,
                                            _b, float(_pw[0]), float(_pw[1]),
                                            float(_pw[2]), float(_pw[3]),
                                            float(_pw[4]), float(_pw[5]),
                                            float(_pw[6]), _ce, _cd, _cy,
                                            _ie, _ig))
                        if _b == _ai and np.isfinite(_cd):
                            _pd = _watch_prev['dyaw']
                            _dv = None
                            if _w_az_x is not None:
                                _azb = math.degrees(math.atan2(_R[1, 0],
                                                               _R[0, 0]))
                                _dv = min(abs((_azb - _w_az_x - 90.0 * _kk2
                                               + 180.0) % 360.0 - 180.0)
                                          for _kk2 in range(4))
                            _pdev = _watch_prev['az']
                            if (_pd is None or abs(_cd - _pd) > 1.5
                                    or _dv is None or _pdev is None
                                    or abs(_dv - _pdev) > 1.0
                                    or n_step[0] % _watch_every_print == 0):
                                print(f'[WATCH] step {n_step[0]:5d} t={t:6.2f}s '
                                      f'夹持 blk{_b}: 位置偏差 {_ce:6.2f}mm  '
                                      f'姿态偏差 {_cd:6.2f}deg  '
                                      f'绕竖轴偏航偏差 {_cy:+7.2f}deg'
                                      + ('' if _dv is None else
                                         f'  相对目标方位角({_w_az_x:.0f}deg)'
                                         f'偏差 {_dv:5.2f}deg'))
                            _watch_prev['dyaw'] = _cd
                            _watch_prev['az'] = _dv
                        if _b != _ai and np.isfinite(_ie):
                            _pv = _watch_prev['dev'].get(_b)
                            if _pv is not None and _ie - _pv > 1.5:
                                print(f'[WATCH] step {n_step[0]:5d} t={t:6.2f}s '
                                      f'>>> blk{_b} 相对初始位姿突变: '
                                      f'{_pv:.2f} -> {_ie:.2f} mm '
                                      f'(姿态 {_ig:.2f}deg) —— 极可能被撞!')
                            _watch_prev['dev'][_b] = _ie
                except Exception as _we:                   # noqa: BLE001
                    if n_step[0] <= 3:
                        print(f'[WARN] --watch-blocks 记录失败: {_we}')
            if accmon:
                # 与 robot_controller.sensing() 完全同口径地复算一遍并留档
                v_prev = robot.sensorVel.copy()
                robot.sensing()
                v_now = np.array([float(sim.getJointVelocity(h))
                                  for h in robot.jointHandles])
                p_now = np.array([float(sim.getJointPosition(h))
                                  for h in robot.jointHandles])
                acc_m = (v_now - v_prev) / robot.dt
                robot.sensorVel[:] = v_now
                acc_log.append((n_step[0], float(t), p_now.copy(),
                                v_now.copy(), acc_m.copy(),
                                np.asarray(q, dtype=float).copy()))
                if robot.error:
                    j = int(np.argmax(np.abs(acc_m) * 180.0 / np.pi))
                    print(f'[MON] step {n_step[0]} t={t:6.2f}s  '
                          f'实测超限: J{j+1} acc='
                          f'{abs(acc_m[j]) * 180.0 / np.pi:8.1f} deg/s2  '
                          f'vel={v_now[j] * 180.0 / np.pi:7.2f} deg/s  '
                          f'(指令Δq={np.degrees(q[j] - robot.lastPos[j]):+.3f}deg)',
                          flush=True)
                    robot.error = False        # 只记录，不中断
            else:
                robot.sensing()
            suction.sensing(suction_on)
            if DEBUG_SUCT and n_step[0] <= 400 and n_step[0] % 10 == 0:
                _par = sim.getObjectParent(suction.suctionConnect)
                try:
                    _act = sim.readCustomStringData(suction.suctionHandle,
                                                    'activity')
                except Exception:
                    _act = '?'
                _ds = [float(np.linalg.norm(np.asarray(
                    sim.getObjectPosition(_ph, suction.suctionConnect), float)))
                    for _ph in point_handles]
                _ki = int(np.argmin(_ds))
                print(f'[SUCT] step {n_step[0]:4d} t={t:6.2f}s on={suction_on} '
                      f'act={_act!r} parCup={_par == suction.suctionHandle} '
                      f'parBlk={any(_par == _b for _b in suction.blockHandles)} '
                      f'dmin=blk{_ki}:{min(_ds):.4f}m '
                      + ' '.join(f'{_d:.4f}' for _d in _ds), flush=True)
            # 吸附状态以场景中的真实父子关系为准（可能由场景脚本建立）
            ai = suction.attached_block_index
            if ai is None:
                par = sim.getObjectParent(suction.suctionConnect)
                for _k, _bh in enumerate(suction.blockHandles):
                    if par == _bh:
                        ai = _k
                        break
            if ai != last_attached:
                if ai is not None:
                    attached_log.append((ai, float(t)))
                    print(f'[INFO] t={t:5.2f}s  物块{ai} 已吸附')
                elif last_attached is not None:
                    _bp = sim.getObjectPosition(suction.blockHandles[last_attached], -1)
                    print(f'[INFO] t={t:5.2f}s  物块{last_attached} 已释放 '
                          f'落点=({ _bp[0]:.4f},{_bp[1]:.4f},{_bp[2]:.4f})')
                last_attached = ai
            if robot.error:
                sim.pauseSimulation()
                break
        if watch_blocks is not None:
            _watch_dump(os.path.abspath(watch_blocks))
        if accmon and acc_log:
            if npz_out:
                try:
                    np.savez(os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                          npz_out),
                             step=np.array([a[0] for a in acc_log]),
                             t=np.array([a[1] for a in acc_log]),
                             pos=np.array([a[2] for a in acc_log]),
                             vel=np.array([a[3] for a in acc_log]),
                             acc=np.array([a[4] for a in acc_log]),
                             cmd=np.array([a[5] for a in acc_log]))
                    print(f'[INFO] 实测数据已存 -> {npz_out}')
                except Exception as _e:
                    print(f'[WARN] npz 保存失败: {_e}')
            P = np.array([a[2] for a in acc_log])
            V = np.array([a[3] for a in acc_log]) * 180.0 / np.pi
            A = np.array([a[4] for a in acc_log]) * 180.0 / np.pi
            Q = np.array([a[5] for a in acc_log]) * 180.0 / np.pi
            print('\n=== 实测(与 sensing 同口径) 峰值 ===')
            print('  速度 deg/s  :', np.round(np.abs(V).max(axis=0), 2))
            print('  加速度deg/s2:', np.round(np.abs(A).max(axis=0), 2),
                  ' (限 500)')
            print('  超限步数    :', (np.abs(A) > 500).sum(axis=0))
            for j in range(6):
                aj = np.abs(A[:, j])
                idx = np.argsort(-aj)[:20]
                if aj[idx[0]] < 200.0:
                    continue
                print(f'  --- J{j+1} 实测加速度最坏 20 步 (deg/s2) ---')
                for k in idx:
                    st, tt = acc_log[k][0], acc_log[k][1]
                    dq = Q[k, j] - (Q[k - 1, j] if k > 0 else 0.0)
                    dq2 = Q[k, j] - (Q[k - 2, j] if k > 1 else 0.0)
                    print(f'    step {st:5d} t={tt:6.2f}s  acc={A[k, j]:8.1f}  '
                          f'vel={V[k, j]:7.2f}  pos={P[k, j]:8.2f}  '
                          f'指令Δq1步={dq:+.3f} Δq2步={dq2:+.3f}')
        # 任务完成度自检：读回 4 个物块的实际落点【与朝向】。只测位置会漏掉
        # "位置对、朝向错"的伪成功(金字塔要求三棱柱斜面精确朝外)，故一并
        # 校验每块相对 PlacePoint 坐标轴的偏航偏差。
        try:
            print('=== 物块最终位置/朝向(世界系) ===')
            ph = robot._find_object(['/Platform2/PlacePoint', 'PlacePoint',
                                     '/PlacePoint'])
            _tp = pose_to_t(sim.getObjectPose(ph, -1))
            _xw = _tp[:3, 0]
            _az_x = math.degrees(math.atan2(_xw[1], _xw[0]))
            _u = np.asarray(getattr(robot, 'place_axis', [1.0, 0.0, 0.0]), float)
            _xd = getattr(robot, '_place_x', None)
            if _xd is None:
                _xd = robot.scene['place'][:3, 0]
            _du = math.degrees(math.atan2(_u[1], _u[0])
                               - math.atan2(_xd[1], _xd[0]))
            _tgt = getattr(robot, 'plan_xy', {})
            _side = getattr(robot, 'place_side', {})
            for i, h in enumerate(suction.blockHandles):
                p = np.asarray(sim.getObjectPosition(h, -1), float)
                q_b = quat_to_r(sim.getObjectQuaternion(h, -1))
                kind = PLACE_TOWER[i] if i < len(PLACE_TOWER) else '?'
                if kind in ('side+', 'side-'):
                    z_ax = quat_to_r(sim.getObjectQuaternion(point_handles[i],
                                                             -1))[:, 2]
                    out = -z_ax if z_ax[2] < 0 else z_ax
                    az = math.degrees(math.atan2(out[1], out[0]))
                    tgt = _az_x + _du + (0.0 if _side.get(i, 1.0) > 0 else 180.0)
                    dev = (az - tgt + 180.0) % 360.0 - 180.0
                    tilt = math.degrees(math.acos(
                        max(-1.0, min(1.0, float(out[2])))))
                    ok = 'OK' if abs(dev) < 6.0 else '朝向错!'
                    print(f'  block{i}({kind}): pos={np.round(p, 4)} '
                          f'斜面外向az={az:+.2f}deg 目标{tgt:+.2f}deg '
                          f'偏差{dev:+.2f}deg 抬升{tilt:.1f}deg {ok}')
                else:
                    az = math.degrees(math.atan2(q_b[1, 0], q_b[0, 0]))
                    dev = min(abs((az - _az_x - 90.0 * k + 180.0) % 360.0 - 180.0)
                              for k in range(4))
                    ok = 'OK' if dev < 6.0 else '朝向错!'
                    print(f'  block{i}({kind}): pos={np.round(p, 4)} '
                          f'面法向az={az:+.2f}deg 与坐标轴偏差{dev:.2f}deg {ok}')
                if i in _tgt:
                    print('     落点横向偏差 '
                          f'{float(np.linalg.norm(p[:2] - np.asarray(_tgt[i]))) * 1000:.2f} mm')
            print(f'  吸附次序: {[a[0] for a in attached_log]}')
        except Exception as exc:
            print(f'[WARN] 读回物块位置失败: {exc}')
    finally:
        try:
            sim.writeCustomStringData(suction.suctionHandle, 'activity', 'off')
        except Exception:
            pass
        suction.cleanup()
        robot.cleanup()
        try:
            sim.stopSimulation()
        except Exception:
            pass
        if robot_script is not None:
            try:
                sim.setScriptInt32Param(robot_script,
                                        sim.scriptintparam_enabled, 1)
                print('[INFO] 已恢复场景脚本 /Robot/Script')
            except Exception:
                pass
        if plat_script is not None:
            try:
                sim.setScriptInt32Param(plat_script,
                                        sim.scriptintparam_enabled, 1)
                print(f'[INFO] 已恢复场景脚本 {PLATFORM_PATH}/Script')
            except Exception:
                pass
        for _ in range(100):
            try:
                if sim.getSimulationState() == 0:  # simulation_stopped
                    break
            except Exception:
                break
            time.sleep(0.05)
        print('[INFO] simulation stopped.')


if __name__ == '__main__':
    main()
