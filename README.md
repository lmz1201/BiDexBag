# 面向柔性袋装物的双臂双灵巧手遥操作

**Bimanual Dexterous Teleoperation for Bagging Objects in Flexible Bags**

本项目面向将不同物品装入柔性袋的遥操作示教与数据采集。操作者需要用双手捏住袋口两侧并展开袋子，再由一只手维持开口，另一只手抓取物品、调整朝向并放入袋中。袋口会随抓取点移动而变形，因此既要保持双手的相对位置，也要准确复现手掌朝向和指尖捏合动作。

系统基于 Ubuntu 采集双腕位姿与手指骨架。每侧 UR5 有 6 个关节，LEAP Hand 有 16 个关节，双侧共 44 个自由度。柔性袋装袋任务留待实机验证。

## V4 双臂双手实机遥操作

[V4](rigid_v4/README.md) 沿用 V3.1.1 的腕部相对位移、绝对朝向映射和加权局部逆运动学。控制循环从实机读取关节角，用 Pinocchio 计算腕部位姿和雅可比矩阵，再将双臂与双手的 44 维目标交给 RobotReal。运行时无需启动 MuJoCo。

从 [run.sh](rigid_v4/run.sh) 查看启动方式，从 [native.py](rigid_v4/native.py) 查看每帧数据如何转成关节目标。外部依赖与验证范围见 [V4 模块说明](rigid_v4/README.md)。

## 运行环境

| 软件 | 版本 | 用途 |
|---|---|---|
| MANUS Core / Integrated SDK | 3.2.1 | 接收 Tracker 位姿，读取手套骨架与腕部数据 |
| libsurvive | 基于 `32cf62c52744` 的本地修订版 | 解算两台 VIVE Tracker 3.0 的位姿 |
| ROS 2 | Humble | 传输双手数据与振动指令 |
| Python | 3.10 | 运行位姿转发、映射和诊断脚本 |

## 映射版本

V1 至 V3 提供仿真控制入口，V4 接入实机。**V3** 对应实验版本 `rigid_v311`（V3.1.1）。

| 版本 | 映射脚本 | 启动脚本 | 主要区别 |
|---|---|---|---|
| [V1](rigid_v1/) | [teleop_controller.py](rigid_v1/teleop_controller.py) | [run_v1.sh](rigid_v1/run_v1.sh) | 以接管时的腕部朝向为参考，优先跟踪位置，分关节限制目标速度 |
| [V2](rigid_v2/) | [teleop_controller.py](rigid_v2/teleop_controller.py) | [run_v2.sh](rigid_v2/run_v2.sh) | 保留实际手掌朝向，自适应滤波，六维加权逆运动学和关节负载反馈 |
| [V3](rigid_v3/) | [teleop_controller.py](rigid_v3/teleop_controller.py) | [run_v3.sh](rigid_v3/run_v3.sh) | 跟踪时采用局部逆运动学，检查机械臂和手指间距，追踪异常后可重新接收腕部输入 |
| [V4](rigid_v4/) | [native.py](rigid_v4/native.py) | [run.sh](rigid_v4/run.sh) | 以实机反馈作为逆解起点，使用碰撞球检查自碰撞，通过 RobotReal 执行关节目标 |

## 基站标定与 Tracker 配置

移动基站后，用 [lighthouse_calibration.sh](calibration/lighthouse_calibration.sh) 求解基站位姿。用 [run_tracker.sh](tracker/run_tracker.sh) 读取生成的配置，检查两侧 Tracker 的位姿和移动方向。

```bash
bash calibration/lighthouse_calibration.sh
bash tracker/run_tracker.sh "$FIELD_CONFIG"
```

`FIELD_CONFIG` 指向标定脚本输出的 `config.json`。在 Integrated 模式下，[run_publisher.sh](ros2/run_publisher.sh) 可直接加载 [CAD 计算的左右手安装偏移](calibration/offset427/README.md)。

```bash
bash ros2/run_publisher.sh calibration/offset427
```

## 目录

### 标定工具

| 文件 | 作用 |
|---|---|
| [`lighthouse_calibration.sh`](calibration/lighthouse_calibration.sh) | 新建标定目录并调用 libsurvive 求解基站位姿。 |

### 采集、通信与通用工具

| 文件 | 作用 |
|---|---|
| [`tracker/run_tracker.sh`](tracker/run_tracker.sh) | 启动 libsurvive，检查基站标定和 Tracker 位姿输出。 |
| [`osc/vive_to_core_ubuntu.py`](osc/vive_to_core_ubuntu.py) | 读取 Tracker 位姿，通过 OSC 转发给 MANUS。 |
| [`ros2/run_publisher.sh`](ros2/run_publisher.sh) | 加载 ROS 2 环境和左右 Tracker 安装偏移，启动发布节点。 |
| [`ros2/src/ManusDataPublisher.hpp`](ros2/src/ManusDataPublisher.hpp) | 声明 MANUS 数据发布节点、回调和数据成员。 |
| [`ros2/src/ManusDataPublisher.cpp`](ros2/src/ManusDataPublisher.cpp) | 读取手套骨架和腕部位姿，发布 ROS 2 消息并处理振动指令。 |
| [`ros2/receive_gloves.py`](ros2/receive_gloves.py) | 接收双手消息，通过本机 UDP 转发给映射程序。 |
| [`mapping/wrist_pose.py`](mapping/wrist_pose.py) | 根据参考姿态计算腕部相对位移和旋转，输出位置与四元数。 |
| [`mapping/manus_to_leap.py`](mapping/manus_to_leap.py) | 将 MANUS 骨架映射为每只 LEAP Hand 的 16 个关节角。 |
| [`tests/test_mapping.py`](tests/test_mapping.py) | 检查腕部映射原点、位移和无效前向参考。 |
| [`tools/report_environment.py`](tools/report_environment.py) | 读取操作系统、Python、ROS 2 和本机软件包版本。 |

### V1 至 V3 仿真映射脚本

V4 的实机控制脚本单独列在 [V4 模块说明](rigid_v4/README.md)。

| 文件 | 源码 | 作用 |
|---|---|---|
| `teleop_controller.py` | [V1](rigid_v1/teleop_controller.py) · [V2](rigid_v2/teleop_controller.py) · [V3](rigid_v3/teleop_controller.py) | 处理双腕位姿与手指骨架，合并左右臂和双手的关节指令。 |
| `simulation_driver.py` | [V1](rigid_v1/simulation_driver.py) · [V2](rigid_v2/simulation_driver.py) · [V3](rigid_v3/simulation_driver.py) | 管理位置执行器、双臂进场和物体复位。 |
| `simulation_session.py` | [V1](rigid_v1/simulation_session.py) · [V2](rigid_v2/simulation_session.py) · [V3](rigid_v3/simulation_session.py) | 组织采样、校准、接管和跟踪循环。V1 的机械臂逆解也在这里计算。 |
| `calibration.py` | [V1](rigid_v1/calibration.py) · [V2](rigid_v2/calibration.py) · [V3](rigid_v3/calibration.py) | 采集稳定的双手数据，估计操作者的前向参考。 |
| `initial_pose.py` | [V1](rigid_v1/initial_pose.py) · [V2](rigid_v2/initial_pose.py) · [V3](rigid_v3/initial_pose.py) | 根据掌根间距生成双臂初始姿态候选。 |
| `kinematics.py` | [V1](rigid_v1/kinematics.py) · [V2](rigid_v2/kinematics.py) · [V3](rigid_v3/kinematics.py) | 计算关节、手掌与指尖的空间位置及雅可比矩阵。 |
| `wrist_kalman.py` | [V1](rigid_v1/wrist_kalman.py) · [V2](rigid_v2/wrist_kalman.py) · [V3](rigid_v3/wrist_kalman.py) | 估计腕部位置、朝向、线速度和角速度。 |
| `wrist_ik.py` | [V2](rigid_v2/wrist_ik.py) · [V3](rigid_v3/wrist_ik.py) | 标定手掌局部坐标轴，求解接管姿态和 V2 实时跟踪的六维逆运动学。 |
| `local_ik.py` | [V3](rigid_v3/local_ik.py) | 在 V3 中计算局部关节增量，检查机械臂间距和同手长指重叠。 |
| `input_recovery.py` | [V3](rigid_v3/input_recovery.py) | 检测腕部观测跳变，确认连续有效输入后恢复跟踪。 |
| `contact_estimator.py` | [V1](rigid_v1/contact_estimator.py) · [V2](rigid_v2/contact_estimator.py) · [V3](rigid_v3/contact_estimator.py) | V1 读取手指接触力，V2 和 V3 增加关节负载估计。 |
| `haptic_feedback.py` | [V1](rigid_v1/haptic_feedback.py) · [V2](rigid_v2/haptic_feedback.py) · [V3](rigid_v3/haptic_feedback.py) | 将各指振动强度发送给 MANUS，数据超时后清零。 |
| `diagnostics.py` | [V2](rigid_v2/diagnostics.py) · [V3](rigid_v3/diagnostics.py) | 将腕部输入、滤波结果、关节指令和实际姿态写入 CSV。 |
| `test_v2.py` | [V2](rigid_v2/test_v2.py) | 用合成轨迹检查滤波、异常恢复和逆解可达性。 |
| `test_recovery.py` | [V3](rigid_v3/test_recovery.py) | 检查重复帧、异常跳变、范围限制和断流后的恢复。 |

## V3 相对 V2 的更新

V3 延续 1∶1 腕部相对位移、绝对朝向映射和双手独立求解。主要变化集中在实时跟踪和异常恢复。

- **关节指令连续性**　接管时仍由 [wrist_ik.py](rigid_v3/wrist_ik.py) 求解初始位姿。跟踪时改用 [local_ik.py](rigid_v3/local_ik.py)，从上一帧指令出发，限制单次六关节增量的范数。整步不可行时缩小步长，允许先执行能减小综合误差的局部动作。执行器跟踪误差过大时暂停更新。
- **机械臂避碰**　根据 部件间距及其对关节角的变化率调整求解方向，复核候选姿态和路径中点。分别处理肩部安装接口与其他部件，检查同臂、跨臂及机械臂与手之间的干涉。
- **手指防穿透**　在生成手指关节指令后检查同一只手的食指、中指和无名指。出现重叠时优先调整侧摆角，必要时回退到之前的指令。拇指不参与这项修正。
- **腕部输入恢复**　[input_recovery.py](rigid_v3/input_recovery.py) 检查位置、旋转跳变和时间间隔。连续观测重新稳定后平滑恢复，保留原有标定。腕部观测被拒绝时，合格的局部手指骨架仍可继续求解。
- **诊断与标定**　增加输入拒绝原因、候选动作受阻部件、篮子接触和关节跟踪误差记录。右手翻掌补偿为可选实验项，默认关闭，补偿矩阵与标定时的佩戴方式有关。

目前仍可能在接近奇异位形或多处间距受限时停顿。避碰检查只覆盖选定的几何体和采样姿态，不能保证整条运动路径无碰撞。

<details>
<summary>V2 相对 V1 的更新</summary>

### 腕部跟踪与逆运动学

| 方法 | 相比 rigid_v1 的改动 |
|---|---|
| 绝对朝向映射 | 首次张手时估计并保存左右手各自的局部坐标轴。接管时保留手掌的实际倾角，取消强制掌心向下、中指朝前的要求。腕部仍按 1∶1 映射相对位移，手指独立求解。 |
| 自适应卡尔曼滤波 | 在原有腕部卡尔曼滤波器上，根据估计角速度连续调整旋转过程噪声。静止时抑制抖动，快速转腕时减小跟踪延迟。 |
| 马氏距离异常检测 | 用旋转新息的马氏距离平方（NIS）衡量观测与预测的偏差。超出门限时暂缓更新，结合连续三帧的运动趋势区分孤立跳变与真实转腕。断流恢复或大幅姿态修正时平滑过渡。 |
| 六维加权阻尼最小二乘逆运动学（IK） | 将原来的位置优先、零空间调姿改为同时求解位置和朝向。用特征长度（默认 0.18 m）调节两者的相对权重，使求解器兼顾转腕引起的指尖偏移。 |
| 奇异值分解（SVD）与自适应阻尼 | 每轮迭代计算加权雅可比矩阵的最小奇异值。接近奇异位形时增大阻尼，抑制微小腕部动作引起的关节大幅转动。 |
| 关节连续性与限位 | 对偏离上一帧指令和接近关节边界的运动增加惩罚。取消跟踪阶段逐关节速度截断，保留关节角范围与执行器限制。IK 误差超出接受阈值时保持上一帧有效指令。 |

### 振动反馈与诊断

- **关节负载估计**。从驱动力矩中扣除估计的空载力矩，结合关节角跟踪误差和速度，按手指汇总并平滑振动强度。默认使用该估计驱动手套振动，保留 法向接触力作为对照。
- **CSV 日志**　记录异常观测、最小奇异值、阻尼、求解耗时及跟踪误差，便于定位抖动和延迟。

</details>
