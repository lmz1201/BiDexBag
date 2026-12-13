# MANUS 双手遥操作 · Bimanual Teleoperation

通过 VIVE Tracker 采集双腕运动，通过 MANUS 手套采集手指骨架，在 MuJoCo 中控制两台 UR5 和两只 LEAP Hand。每侧独立求解 6 个机械臂关节和 16 个手指关节，双侧共 44 个自由度。

## 数据链路

```mermaid
flowchart TD
    A[VIVE Tracker] --> B[libsurvive 位姿解算]
    B -->|OSC| C[MANUS Core]
    D[MANUS 手套] --> C
    C --> E[MANUS SDK 与 ROS 2 发布器]
    E --> F[同帧腕部位姿与手指骨架]
    F --> G[腕部滤波与六维逆运动学]
    F --> H[腕部局部骨架与 PiVLA 重定向]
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
| [mapping/manus_to_leap.py](mapping/manus_to_leap.py) | 构造 PiVLA 手指优化目标，输出每手 16 个关节角 |
| [rigid_v2/run_v2.sh](rigid_v2/run_v2.sh) · [仿真驱动](rigid_v2/rigid_kalman_limit_driver.py) | 连接接收器与仿真，管理位置执行器、进场和物体复位 |
| [bag_run.py](rigid_v2/bag_run.py) · [bag_follow_pose.py](rigid_v2/bag_follow_pose.py) · [calibration.py](rigid_v2/calibration.py) | 采样、方向参考、待机姿态与接管路径检查 |
| [bag_kin.py](rigid_v2/bag_kin.py) · [v2.py](rigid_v2/v2.py) | 正运动学、手掌坐标系、雅可比矩阵、加权 IK 和误差记录 |
| [wrist_kalman.py](rigid_v2/wrist_kalman.py) · [跟踪主循环](rigid_v2/bag_pivla_kalman_limit.py) | 双腕状态估计、异常观测处理、双手异步求解及关节顺序与符号适配 |
| [bag_contact.py](rigid_v2/bag_contact.py) · [bag_vibration.py](rigid_v2/bag_vibration.py) | 估计各指负载，记录接触力对照，发布振动强度并在超时后清零 |
| [test_v2.py](rigid_v2/test_v2.py) | 用合成轨迹检查跳变、快速转腕、追踪恢复及 IK 可达性 |

## 数学原理

### 腕部与手指解耦

设 $A$ 为追踪世界到仿真世界的旋转，$C_i$ 为第 $i$ 只手从手掌局部轴到 Wrist 局部轴的固定旋转。腕部位置按接管后的位移等比例映射，朝向保留接管时的实际倾角。

$$
p_r(t)=p_r(0)+A[p_h(t)-p_h(0)],\qquad R_r(t)=A R_h(t) C_i
$$

首次接管时用张手骨架中指末节方向和食指、无名指指尖连线估计局部轴，正交化后按左右手分别保存。该估计依赖张手姿势，轴向精度仍需实测。

对世界坐标中的指尖或指节 $x$，其腕部局部坐标为 $R_h^T(x-p_h)$。共同的刚体运动在变换中抵消。PiVLA 用局部骨架优化手指，不反向改变机械臂的目标朝向。

### 旋转滤波与异常观测

卡尔曼滤波器跟踪位置、姿态、线速度和角速度。旋转误差由 $SO(3)$ 上的相对旋转转成三维旋转向量。角速度越高，旋转过程噪声越大，以减小快速运动中的滞后。

用归一化新息平方 $d^2=\nu^T S^{-1}\nu$ 衡量观测与预测的偏离程度。超过初始阈值 16.266 时暂缓更新，结合连续三帧判断运动是否连贯。断流恢复或大幅修正时平滑过渡。

### 六维加权阻尼最小二乘

每次迭代同时考虑位置误差 $e_p$ 和旋转误差 $e_R$。核心目标为

$$
\min_{\Delta q}\;\|J_p\Delta q-e_p\|^2+L^2\|J_R\Delta q-e_R\|^2+\lambda^2\|\Delta q\|^2
$$

特征长度 $L$ 默认取 0.18 m，将弧度误差换算到与位移可比的尺度。当加权雅可比矩阵的最小奇异值下降时，求解器增大阻尼，并对偏离上一帧指令和接近关节边界的运动增加惩罚。

### 振动反馈

用关节驱动力矩减去估计的空载力矩，结合关节跟踪误差和速度，按手指汇总并归一化。该信号表示负载强弱，不能直接解释为以牛顿计的指尖力。MuJoCo 法向接触力用于对照和可选的直接反馈。

## rigid_v2 更新

- 腕部由接管时旋转归零改为绝对朝向映射，保留 1∶1 相对位移和独立手指求解。
- 增加旋转自适应滤波、异常观测确认与断流恢复。
- 用六维加权 IK 取代位置优先求解，取消仿真跟踪阶段逐关节速度截断，保留角度范围及模型执行器限制。
- 新增姿态坐标轴与 CSV 诊断，区分输入、滤波、求解和执行误差。默认振动反馈改用关节负载估计。

原有独立映射入口保留在 [mapping/](mapping/)，更新前的仓库快照见 [archive/pre-rigid-v2](https://github.com/lmz1201/manus-teleop-pipeline/tree/archive/pre-rigid-v2)。

## 范围与依赖

本仓库归档算法和仿真脚本。运行依赖 ROS 2 Humble、MANUS SDK 与消息包、libsurvive、MuJoCo、NumPy、SciPy 和外部 PiVLA 环境。场景模型、设备编号、安装偏移、滤波标定数据和运行日志由本地维护。原版脚本的离线检查已通过，现场朝向精度及负载反馈效果仍待验证。
