# V4 双臂双手实机遥操作

V4 将 MANUS 与 VIVE 的输入转换为双 UR5 和双 LEAP Hand 的关节目标。每侧包含 6 个机械臂关节和 16 个手指关节，按右臂、右手、左臂、左手排列。

## 代码入口

| 模块 | 职责 |
|---|---|
| [run.sh](run.sh) · [env.sh](env.sh) | 选择运行模式，配置算法与 ROS 2 进程环境 |
| [native.py](native.py) | 读取双手数据和实机反馈，组织滤波、双腕求解与手指重定向 |
| [native_capture.py](native_capture.py) | 从连续静止样本估计初始位姿和操作空间方向 |
| [absolute.py](absolute.py) | 根据模型的指根和中指方向，将 V3 掌心坐标转换到左右掌根坐标 |
| [directions.py](directions.py) · [reference.py](reference.py) | 比较模型关节轴方向，调用 PiVLA 求解手指关节角 |
| [model.py](model.py) | 调用 Pinocchio 和碰撞球接口，计算腕部位姿、雅可比矩阵、间距及梯度 |
| [solver.py](solver.py) | 使用自适应阻尼、约束投影与回溯搜索求解六维腕部目标 |
| [driver.py](driver.py) | 通过 RobotReal 读取关节反馈、检查重复发布者并发送目标 |
| [offline_test.py](offline_test.py) | 使用简化线性模型检查左右臂的局部求解与越界处理 |

## 从仓库根目录调用

```bash
python3 rigid_v4/offline_test.py
bash rigid_v4/run.sh check
```

第一条测试只依赖 NumPy。第二条检查模型、关节方向、掌心坐标、雅可比矩阵、PiVLA、滤波参数和 ROS 接口导入，不向设备发令。

[run.sh](run.sh) 还提供以下实机模式。驱动启动可能使设备动作，预览和执行均需要可用的双侧反馈。

| 参数 | 行为 |
|---|---|
| `drivers` | 启动外部工作空间的 `dual_arm_hand.launch.py` |
| `preview` | 计算并显示目标与实测关节角之差，不发送运动目标 |
| `execute` | 按提示完成空间标定并回车接管，调用原生初始化后发送关节目标 |

## 依赖与验证范围

运行完整程序需要 ROS 2 Humble、MANUS 消息与接收器、PiVLA、Pinocchio，以及提供 `online_grasp`、`RobotReal`、URDF 和碰撞球配置的 `grasp_real` 工作空间。路径约定见 [run.sh](run.sh) 和 [native.py](native.py)。还需外部 V3.1.1 目录中的 `v2.py`、`input_recovery.py`、`wrist_kalman.py`、`wrist_noise/`、`palm_axes.json` 和 `model/teleop_scene.xml`。XML 仅用于读取静态几何和参考姿态。

已完成离线自检，尚未验证实机跟随与碰撞保护。绝对朝向不随接管姿态重新归零，初始角差可能引起运动。执行前先核对预览中的双腕角差和手指方向。当前只计算机器人自碰撞，未接入桌面碰撞或力保护。输入恢复后可继续跟随，退出程序不能代替硬件急停。
