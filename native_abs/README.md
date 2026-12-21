# 518 双 UR5 + 双 LEAP 独立接入
在 ~/manus 下解压。依赖原 rigid_v311 内的 v2.py、input_recovery、wrist_kalman、wrist_noise 和 ~/manus/manus_pivla_retarget.py。读取实验室 grasp_real 源码与资产。无需启动旧版仿真或安装 ROS 包。

## 无硬件自检
    cd ~/manus/native_abs
    bash run.sh check
检查 44 维模型、腕部数值雅可比、零误差 IK、球对、PiVLA 模板、Kalman 参数及 ROS 消息导入。不会创建 RobotReal 或发布控制消息。若系统 Python 的 yaml 不在默认搜索路径，算法进程在末尾追加 /usr/lib/python3/dist-packages。
## 现场
按实验室流程确认 UR5 配对、手指电机和工作区，急停可用。原驱动可能使手动作。先开 MANUS 双手发布与 Tracker，不要开 run_v2.sh、rev3、其他控制发布者或第二个 receive_gloves。
终端一（已有原驱动时跳过）
    bash ~/manus/native_abs/run.sh drivers
终端二（预览须有双臂、双手反馈）
    bash ~/manus/native_abs/run.sh preview
先双手张开掌向下，再右手上抬和前移，最后回到与实机相符的姿态，按提示回车。预览构造时不运行原生保持发令。逐侧检查手指、电机方向、手腕姿态及差值。Ctrl+C 退出预览。
实际执行模式
    bash ~/manus/native_abs/run.sh execute
重新标定，核对所有目标后保持静止，最后回车调用原生初始化并进入跟随。手指采用 PiVLA 绝对目标，初始不一致会跳动。Ctrl+C 仅结束桥接，不是硬件急停。驱动另按实验室流程停机。

## 实现与边界
本程序不导入 MuJoCo，不做物理步进。MANUS 接收器为 60 Hz，实际循环受 PiVLA、球对、反馈服务与 ROS 影响。RobotReal ctrl_freq=60，插值器配置 100 Hz。每轮读取实机 44 维关节作为下一轮 IK 起点，检查名称顺序，不叠加关节偏移。两侧顺序发布。原生初始化前不发送。
实机掌根为 rh_palm_lower/lh_palm_lower。目标位置为初始实测掌根加标定后人腕位移，旋转为 A R(t) palm_axes[i] C[i]。C 把实验室掌根坐标转换至旧掌心坐标，按中指伸展轴和三指根横轴计算。只读原 rigid_v311/model/teleop_scene.xml 的静态几何及 ready 和 palm_axes.json，不启动仿真。自检在三个关节姿态验证坐标对应。初始角差只显示，不用于重新定义朝向。若初始偏差大，接管时会主动转向目标，先预览核实。
从 V3.1.1 local_ik 移植加权局部 IK、原求解步长信赖域、回溯、间隙约束和手指回退。改用实验室球对与忽略表，未复现原网格距离，未接入桌面、物体、力保护。保留 V3 输入有效性和恢复逻辑，不附加 rev2 的行程和速度限制。数据中断后不发新目标，恢复后可继续。手指限位按模型，按 PiVLA 和实验室 URDF 关节轴自动核对方向，必须实测确认。未做现场验证。
