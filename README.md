# BiDexBag · 双臂双灵巧手遥操作

BiDexBag 面向柔性袋装物任务的遥操作示教与数据采集。操作者用双手撑开袋口，再用一只手维持开口，另一只手抓取物品并放入袋中。

系统用 VIVE Tracker 采集双腕位姿，用 MANUS 手套采集手指骨架。每侧 UR5 有 6 个关节，LEAP Hand 有 16 个关节，双侧共 44 个自由度。V1 至 V3 用于仿真，V4 用于实机控制。

## 版本与入口

| 版本 | 控制程序 | 启动脚本 | 主要特点 |
|---|---|---|---|
| [V4](rigid_v4/) | [native.py](rigid_v4/native.py) | [run.sh](rigid_v4/run.sh) | 从实测关节角求解双腕目标，通过 RobotReal 控制双臂双手 |
| [V3](rigid_v3/) | [teleop_controller.py](rigid_v3/teleop_controller.py) | [run_v3.sh](rigid_v3/run_v3.sh) | 局部逆运动学、自碰撞检查和腕部输入恢复 |
| [V2](rigid_v2/) | [teleop_controller.py](rigid_v2/teleop_controller.py) | [run_v2.sh](rigid_v2/run_v2.sh) | 绝对朝向映射、六维加权逆运动学和关节负载反馈 |
| [V1](rigid_v1/) | [teleop_controller.py](rigid_v1/teleop_controller.py) | [run_v1.sh](rigid_v1/run_v1.sh) | 优先跟踪腕部位置，以接管时的朝向为参考 |

## 数据采集与标定

- **基站与定位**　[lighthouse_calibration.sh](calibration/lighthouse_calibration.sh) 调用 libsurvive 标定基站。[run_tracker.sh](tracker/run_tracker.sh) 读取标定结果并输出 Tracker 位姿。
- **安装偏移**　[左手](calibration/offset427/LeftOffset.xml)和[右手](calibration/offset427/RightOffset.xml)的 Tracker 安装偏移根据自主设计的转接件三维模型，以及 libsurvive 与 MANUS 的坐标系定义计算得出。
- **数据传输**　[vive_to_core_ubuntu.py](osc/vive_to_core_ubuntu.py) 通过 OSC 转发 Tracker 位姿。[ManusDataPublisher.cpp](ros2/src/ManusDataPublisher.cpp) 发布腕部和手指数据，[receive_gloves.py](ros2/receive_gloves.py) 将双手消息转为 UDP 数据包。

## V4 实机控制

双腕位置按 1∶1 映射操作者的相对位移，朝向按标定后的绝对姿态映射。控制器分别求解左右臂的关节增量，再与 PiVLA 输出的手指关节角合并，形成 44 维目标。

| 环节 | 核心代码 | 功能 |
|---|---|---|
| 坐标标定 | [native_capture.py](rigid_v4/native_capture.py) · [absolute.py](rigid_v4/absolute.py) | 确定操作空间方向和掌心到机器人掌根的固定旋转 |
| 机械臂求解 | [model.py](rigid_v4/model.py) · [solver.py](rigid_v4/solver.py) | 用 Pinocchio 计算位姿和雅可比矩阵，结合自适应阻尼与碰撞球间距求解关节增量 |
| 手指重定向 | [directions.py](rigid_v4/directions.py) · [reference.py](rigid_v4/reference.py) | 核对两套模型的关节轴方向，用 PiVLA 求解每只手的 16 个关节角 |
| 反馈与执行 | [native.py](rigid_v4/native.py) · [driver.py](rigid_v4/driver.py) | 读取实机关节反馈，合并双侧目标并调用 RobotReal 下发指令 |
| 触觉反馈 | [touch.py](rigid_v4/touch.py) | 读取 LEAP 电机电流，按手指估计负载并驱动 MANUS 振动 |

### V4 触觉反馈

在运行 V4 的终端中设置环境变量 `MANUS_LEFT_GLOVE_ID` 和 `MANUS_RIGHT_GLOVE_ID`，分别填写实际手套 ID（十进制或 0x 前缀）。`LEAP_TOUCH` 默认 `off`，设为 `log` 只记录负载，设为 `on` 同时启用振动。两种模式都随实机执行流程启动，接管后才采样。预览不采样。

每手通过 `leap_pos_vel_eff` 异步读取位置、速度和电流。若左右命名空间无法自动识别，分别设置 `LEAP_SERVICE_LEFT` 和 `LEAP_SERVICE_RIGHT` 为完整服务名。按食指、中指、无名指、拇指的顺序，每四个电机取电流绝对值最大值，小指不振动。

- `TOUCH_HZ` 默认每手 100 Hz。实际有效回包率每两秒打印一次，日志位于 `rigid_v4/runtime/touch_*.jsonl`。额外读取会占用驱动总线。
- `EFFORT_DIV_LEFT` 和 `EFFORT_DIV_RIGHT` 默认 1.34，适用于驱动将原始读数乘以 1.34、硬件单位为 1 mA 的配置。
- `TOUCH_LOW_MA=65`、`TOUCH_HIGH_MA=250`、`TOUCH_CAP=0.5` 为待标定初值。电流反映电机负载，不能直接代表指尖接触力。
- 离线测试可运行 `python3 -B rigid_v4/test_touch.py`。

## V1 至 V3 仿真

- **V1** 由 [simulation_session.py](rigid_v1/simulation_session.py) 组织标定、接管和跟踪，[kinematics.py](rigid_v1/kinematics.py) 计算手掌与指尖位姿。
- **V2** 由 [wrist_kalman.py](rigid_v2/wrist_kalman.py) 过滤腕部观测噪声，[wrist_ik.py](rigid_v2/wrist_ik.py) 同时优化位置和朝向，[contact_estimator.py](rigid_v2/contact_estimator.py) 估计手指负载。
- **V3** 由 [local_ik.py](rigid_v3/local_ik.py) 检查候选姿态和路径中点的部件间距，并在手指重叠时优先调整侧摆角。[input_recovery.py](rigid_v3/input_recovery.py) 在观测恢复稳定后平滑接续跟踪。

## 运行依赖与验证

采集端使用 Ubuntu、ROS 2 Humble、MANUS Core / SDK 3.2.1 和 libsurvive。V4 还依赖 Pinocchio、PiVLA、外部 `grasp_real` 工作空间，以及腕部滤波参数、掌心标定文件和机器人模型。路径配置见 [run.sh](rigid_v4/run.sh) 和 [native.py](rigid_v4/native.py)。

从仓库根目录运行 [简化模型测试](rigid_v4/offline_test.py) 或完整环境自检。两项检查均不发送运动指令。

```bash
python3 rigid_v4/offline_test.py
bash rigid_v4/run.sh check
```

V4 已通过离线自检，实机跟随和装袋任务尚待验证。当前避碰计算仅覆盖机器人自碰撞，不包含桌面和外部物体。
