# MANUS 双手遥操作数据链

Ubuntu 518 / ROS 2 Humble / MANUS Integrated SDK 3.2.1。此仓库只归档上游数据和映射，不启动 MuJoCo、UR5 或 LEAP 真机驱动。

| 部分 | 入口 | 输入 → 输出 |
|---|---|---|
| Tracker 解算 | `tracker/run_tracker.sh` | 已标定基站配置 + VIVE → libsurvive 自带位姿输出；仅调试 |
| OSC 桥 | `osc/vive_to_core_ubuntu.py` | libsurvive 解算 → MANUS Integrated OSC，默认 UDP 8000 |
| SDK → ROS 2 | `ros2/src/`、`ros2/run_publisher.sh` | MANUS SDK → ROS 2；加载两只手的 casing offset |
| 手指 | `mapping/manus_to_leap.py` | MANUS 手指节点 → 各手 16 个 LEAP 目标角（弧度），JSONL |
| 腕部 | `mapping/wrist_pose.py` | MANUS 已补偿腕心 → 位置（米）和四元数 xyzw，JSONL |

## 在 518 上使用

先确定现场基站 JSON 和双手 offset 的真实路径，再在各终端设置需要的环境变量。不要把具体序列号、手套 ID 或标定文件提交到仓库。

1. 只验证 Tracker 解算：`bash tracker/run_tracker.sh "$CAL"`。先退出它，再跑 OSC；两个进程不要同时占用同一组 USB Tracker。
2. OSC：`python3 osc/vive_to_core_ubuntu.py --config "$CAL" --left-tracker "$LEFT_TRACKER" --right-tracker "$RIGHT_TRACKER"`。加 `--check` 只检查共享库和配置，不开 USB。常规采集使用已有标定，不重写源 JSON。OSC 专用入口自己启动 libsurvive，不依赖第 1 步保持运行。
3. MANUS 发布器：`bash ros2/run_publisher.sh "$OFFSET_DIR"`。依赖 518 已安装的 MANUS ROS 工作区。若需从归档源码重建，将两份源文件与持有许可证的同版本 MANUS ROS 包一起使用，再按现有工作区构建流程编译。这里没有重新分发 MANUS SDK 二进制、头文件、ROS 消息包或校准 XML。
4. 在映射终端先 source ROS 2 和 MANUS 工作区的 setup.bash，设置 `MANUS_LEFT_GLOVE_ID`、`MANUS_RIGHT_GLOVE_ID`（十进制或 `0x...`）。手指入口用现有仿真 Python 运行 `mapping/manus_to_leap.py --check`，通过后不带 `--check` 运行。该入口自启只读 ROS 接收器；不要另外运行占用同一个 UDP 端口的仿真或预览。
5. 腕部：在可导入 ROS 2、NumPy 和 SciPy 的 Python 环境运行 `python3 mapping/wrist_pose.py`。默认保留 MANUS ROS 世界坐标；`--forward-xy X Y` 指定正前方在该帧水平面的方向；`--relative` 可分别以两腕首帧为零点。不重复叠加 tracker offset，不做平滑、限速、插值、IK 或电机驱动；仅拒绝无效数据。接入仿真时可用 `map_pose` 传入仿真腕部的初始参考位姿，不必把仿真双腕都设为世界原点。

## 版本与依赖

- OSC 与 ROS 发布器来自 518 先前的审查快照，非当前机器文件的实时镜像。未在本仓库重新实测基站或手套。
- 手指求解沿用 PiVLA 参考源的 LEAP 目标构造和优化器，默认路径为 `~/teleop/PiVLA-feat-object-center-correction/retargeting`，可用 `PIVLA_RETARGET_ROOT` 或 `--urdf` 指定路径。入口会核对两份关键参考源码的 SHA-256。依赖原项目 Python 环境（含 NumPy、SciPy、Pinocchio、NLopt、PyTorch 和 scikit-learn），不启动旧仓的真机入口。输出沿用 PiVLA LEAP 关节顺序及符号，接入具体左/右手模型前需核对模型的关节轴方向。
- 手指用已补偿腕部当局部坐标参考，但不输出臂关节或腕目标。独立腕入口不等手指求解，也不依赖识别到所有指尖。
- 离线检查：`python -m unittest discover -s tests`。这不代替现场 Tracker、SDK 和 ROS 2 联调。
