# 面向柔性袋装物的双臂双灵巧手遥操作

**Bimanual Dexterous Teleoperation for Bagging Objects in Flexible Bags**

本项目面向将不同物品装入柔性袋的遥操作示教与数据采集。操作者需要用双手捏住袋口两侧并展开袋子，再由一只手维持开口，另一只手抓取物品、调整朝向并放入袋中。袋口会随抓取点移动而变形，因此既要保持双手的相对位置，也要准确复现手掌朝向和指尖捏合动作。

**当前验证范围**　`rigid_v2` 在 MuJoCo 中使用刚性物体，验证双腕跟踪、手指重定向与振动反馈。柔性袋展开、撑口与实际装袋留到实机阶段验证。每侧 UR5 和 LEAP Hand 分别求解 6 个臂关节与 16 个手指关节，双侧共 44 个自由度。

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

### 腕部跟踪与逆运动学

| 方法 | 相比 rigid_v1 的改动 |
|---|---|
| 绝对朝向映射 | 首次张手时估计并保存左右手各自的局部坐标轴。接管时保留手掌的实际倾角，取消强制掌心向下、中指朝前的要求。腕部仍按 1∶1 映射相对位移，手指独立求解。 |
| 自适应卡尔曼滤波 | 在原有腕部卡尔曼滤波器上，根据估计角速度连续调整旋转过程噪声。静止时抑制抖动，快速转腕时减小跟踪延迟。 |
| 马氏距离异常检测 | 用旋转新息的马氏距离平方（NIS）衡量观测与预测的偏差。超出门限时暂缓更新，结合连续三帧的运动趋势区分孤立跳变与真实转腕。断流恢复或大幅姿态修正时平滑过渡。 |
| 六维加权阻尼最小二乘逆运动学（IK） | 将原来的位置优先、零空间调姿改为同时求解位置和朝向。用特征长度（默认 0.18 m）调节两者的相对权重，使求解器兼顾转腕引起的指尖偏移。 |
| 奇异值分解（SVD）与自适应阻尼 | 每轮迭代计算加权雅可比矩阵的最小奇异值。接近奇异位形时增大阻尼，抑制微小腕部动作引起的关节大幅转动。 |
| 关节连续性与限位 | 对偏离上一帧指令和接近关节边界的运动增加惩罚。取消仿真跟踪阶段逐关节速度截断，保留关节角范围与执行器限制。IK 误差超出接受阈值时保持上一帧有效指令。 |

### 振动反馈与诊断

- **关节负载估计**。从驱动力矩中扣除估计的空载力矩，结合关节角跟踪误差和速度，按手指汇总并平滑振动强度。默认使用该估计驱动手套振动，保留 MuJoCo 法向接触力作为对照。
- **姿态可视化与 CSV 日志**。用白、绿、蓝、红四组坐标轴分别显示原始映射、滤波目标、IK 指令和仿真实际姿态。日志记录异常观测、最小奇异值、阻尼、求解耗时及跟踪误差，便于定位抖动和延迟。

原有独立映射入口保留在 [mapping/](mapping/)。

## 范围与依赖

本仓库归档算法和仿真脚本。运行依赖 ROS 2 Humble、MANUS SDK 与消息包、libsurvive、MuJoCo、NumPy、SciPy 和外部手指重定向环境。场景模型、设备编号、安装偏移、滤波标定数据和运行日志由本地维护。原版脚本的离线检查已通过，现场朝向精度及负载反馈效果仍待验证。
