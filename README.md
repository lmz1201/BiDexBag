# 面向柔性袋装物的双臂双灵巧手遥操作

**Bimanual Dexterous Teleoperation for Bagging Objects in Flexible Bags**

本项目面向将不同物品装入柔性袋的遥操作示教与数据采集。操作者需要用双手捏住袋口两侧并展开袋子，再由一只手维持开口，另一只手抓取物品、调整朝向并放入袋中。袋口会随抓取点移动而变形，因此既要保持双手的相对位置，也要准确复现手掌朝向和指尖捏合动作。

**当前验证范围**　`rigid_v2` 在 MuJoCo 中使用刚性物体，验证双腕跟踪、手指重定向与振动反馈。柔性袋展开、撑口与实际装袋留到实机阶段验证。每侧 UR5 和 LEAP Hand 分别求解 6 个臂关节与 16 个手指关节，双侧共 44 个自由度。

## 方法来源与项目实现

BiDexBag 的手指重定向基于 Chendong Xin、Mingrui Yu、Yongpeng Jiang、Zhefeng Zhang 和 Xiang Li 的研究 [*Analyzing Key Objectives in Human-to-Robot Retargeting for Dexterous Manipulation*](https://doi.org/10.1109/RAP.2026.3656110)（IEEE Robotics and Automation Practice，2026）。感谢作者公开 [Mingrui-Yu/retargeting](https://github.com/Mingrui-Yu/retargeting) 的方法与代码。另见[论文预印本](https://arxiv.org/abs/2506.09384)和[项目主页](https://mingrui-yu.github.io/retargeting/)。

| 部分 | 来源与分工 |
|---|---|
| 手指优化 | 直接复用实验室版本中 `RobotTeleoperation.hand_retarget` 的 LEAP 目标构造逻辑、`VectorWristJointOptimizer`、`RobotAdaptor` 和 `RobotPinocchio`。手指间向量、捏合权重及其优化方法沿用该实现 |
| 双手适配 | BiDexBag 将 MANUS 骨架点对齐到参考骨架，固定参考模型的七个臂关节，分别求解左右手，再按仿真模型重排关节、校正轴向符号和角度范围 |
| 腕部控制 | 采用刚体变换、误差状态卡尔曼滤波、归一化新息检测和阻尼最小二乘等通用方法。本项目为双 UR5 组合实现绝对朝向映射、异常恢复、连续性约束及进场检查 |
| 采集与反馈 | 基于 libsurvive、MANUS SDK、ROS 2 和 MuJoCo 搭建数据链路。在仿真中以关节力矩残差估计各指负载，并与接触力对照。反馈参数和判据属于本项目的实验设计，仍需验证 |

**版本说明**　[手指适配器](mapping/manus_to_leap.py) 使用实验室 PiVLA 工程内的 `retargeting` 快照，按 SHA-256 校验 `robot_teleoperation.py` 和 `retarget_optimizer.py`。PiVLA 是此处的工程来源名称。上游仓库已重构，当前公开版的[优化器目录](https://github.com/Mingrui-Yu/retargeting/tree/3846d3fa207165bb0d498145aac8b885a28ea923/src/retargeting/core/optimizers)与本项目所用旧接口不同，不能直接替换。

## 数据链路

```mermaid
flowchart TD
    A[VIVE Tracker] --> B[libsurvive 位姿解算]
    B -->|OSC| C[MANUS Core]
    D[MANUS 手套] --> C
    C --> E[MANUS SDK 与 ROS 2 发布器]
    E --> F[同帧腕部位姿与手指骨架]
    F --> G[腕部滤波与六维逆运动学]
    F --> H[腕部局部骨架与手指重定向]
    G --> I[MuJoCo 双臂双手仿真]
    H --> I
    I --> J[关节负载估计]
    J -->|ROS 2 振动指令| D
```

Core 使用 Tracker 安装偏移统一腕部与骨架坐标。接收端从同一帧提取两路输入，先用原始腕部位姿计算手指局部坐标，再单独滤波腕部，避免滤波延迟被误解为手指运动。

## 代码分工

| 路径 | 职责 |
|---|---|
| [tracker/](tracker/) · [osc/](osc/) | Tracker 解算检查与 OSC 位姿转发。OSC 桥自身调用 libsurvive |
| [ros2/](ros2/) | SDK 数据发布、安装偏移配置、双手骨架接收和本地转发 |
| [mapping/wrist_pose.py](mapping/wrist_pose.py) | 独立输出腕部位置和四元数，保留原有相对映射 |
| [mapping/manus_to_leap.py](mapping/manus_to_leap.py) | 调用外部手指重定向目标构造与优化器，输出每手 16 个关节角 |
| [rigid_v2/run_v2.sh](rigid_v2/run_v2.sh) · [仿真驱动](rigid_v2/simulation_driver.py) | 连接接收器与仿真，管理位置执行器、进场和物体复位 |
| [simulation_session.py](rigid_v2/simulation_session.py) · [initial_pose.py](rigid_v2/initial_pose.py) · [calibration.py](rigid_v2/calibration.py) | 采样、方向参考、待机姿态与接管路径检查 |
| [kinematics.py](rigid_v2/kinematics.py) · [wrist_ik.py](rigid_v2/wrist_ik.py) | 正运动学、手掌坐标系、雅可比矩阵与加权 IK |
| [wrist_kalman.py](rigid_v2/wrist_kalman.py) · [跟踪主循环](rigid_v2/teleop_controller.py) | 双腕状态估计、异常观测处理、双手异步求解及关节顺序与符号适配 |
| [contact_estimator.py](rigid_v2/contact_estimator.py) · [haptic_feedback.py](rigid_v2/haptic_feedback.py) | 估计各指负载，记录接触力对照，发布振动强度并在超时后清零 |
| [diagnostics.py](rigid_v2/diagnostics.py) | 记录 CSV 日志，在仿真中叠加输入、滤波、求解和执行姿态 |
| [test_v2.py](rigid_v2/test_v2.py) | 用合成轨迹检查跳变、快速转腕、追踪恢复及 IK 可达性 |

## rigid_v2 更新

- 腕部由接管时旋转归零改为绝对朝向映射，保留 1∶1 相对位移和独立手指求解。
- 增加旋转自适应滤波、异常观测确认与断流恢复。
- 用六维加权 IK 取代位置优先求解，取消仿真跟踪阶段逐关节速度截断，保留角度范围及模型执行器限制。
- 新增姿态坐标轴与 CSV 诊断，区分输入、滤波、求解和执行误差。默认振动反馈改用关节负载估计。

原有独立映射入口保留在 [mapping/](mapping/)。

## 范围与依赖

本仓库归档算法和仿真脚本。运行依赖 ROS 2 Humble、MANUS SDK 与消息包、libsurvive、MuJoCo、NumPy、SciPy 和上述实验室重定向环境。场景模型、设备编号、安装偏移、滤波标定数据和运行日志由本地维护。原版脚本的离线检查已通过，现场朝向精度及负载反馈效果仍待验证。
