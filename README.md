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

## 数学原理

下文使用列向量。R 将局部向量旋转到世界坐标系，Exp(u) 将旋转向量转换为旋转矩阵，Log(R) 返回对应的三维旋转向量。长度用米，角度用弧度。

### 1. 腕部映射与手指解耦

腕部位置按接管后的位移等比例跟踪，手掌朝向保留接管时的倾角。先在同一帧内算出手指相对腕部的位置，再独立滤波双腕，减少手腕运动对手指映射的干扰。

<details>
<summary>展开腕部映射与手指解耦的数学推导</summary>

追踪空间的竖直方向为 z。把右手前伸位移 d 投影到水平面，归一化得到前向 x，再以叉积构造侧向 y。三个轴作为行向量组成追踪世界到仿真世界的旋转矩阵 A。

```math
x=\frac{d-(z^\top d)z}{\|d-(z^\top d)z\|},\qquad
y=z\times x,\qquad A=[x\;y\;z]^\top
```

设接管时刻为 t<sub>0</sub>，下标 h 表示人手，r 表示机器人目标。双腕初始间距取自人手，随后按 1∶1 复现位移。朝向使用固定的局部轴变换 C<sub>i</sub>，其中 i 区分左右手。

```math
\begin{aligned}
p_r(t)&=p_r(t_0)+A\big[p_h(t)-p_h(t_0)\big],\\
R_r(t)&=A R_h(t) C_i.
\end{aligned}
```

首次张手时，代码在 Wrist 局部坐标系中用中指末节方向构造前向，将食指与无名指的指尖连线正交化得到侧向，按左右手调整符号，再取叉积得到第三轴。三个轴组成 C<sub>i</sub> 并保存。它描述同一只手内部的坐标关系，接管时已经存在的世界倾角得以保留。手指弯曲会影响首次估计，需用实际掌面方向核验。

对同一帧中的骨架点 x<sub>j</sub>，先用未经后端滤波的腕部位姿计算局部坐标 u<sub>j</sub>。如果腕部和骨架同时经历旋转 B 与平移 b，则

```math
\begin{aligned}
u_j&=R_h^\top(x_j-p_h),\\
u'_j&=(BR_h)^\top\big[(Bx_j+b)-(Bp_h+b)\big]\\
&=R_h^\top B^\top B(x_j-p_h)=u_j.
\end{aligned}
```

这说明共同的刚体运动会抵消。若先单独平滑腕部，再与当前帧的指尖相减，时间差会被误认为手指运动。

</details>

### 2. 旋转空间中的自适应卡尔曼滤波

滤波器在静止时抑制抖动，在快速转腕时提高对新观测的响应。对明显偏离预测的姿态，结合后续观测区分短暂跳变与持续转动。

<details>
<summary>展开旋转空间中的自适应卡尔曼滤波的数学推导</summary>

每只手维护位置、朝向、线速度和角速度 (p, R, v, ω)。姿态本身用旋转矩阵表示，误差用三维小旋转表示，误差状态共 12 维。经过采样间隔 Δt，常速度模型给出

```math
p^-=p+v\Delta t,\qquad
R^-=\mathrm{Exp}(\omega\Delta t)R.
```

旋转过程噪声强度随上一次估计的角速度连续变化。设 s = ‖ω‖，q<sub>0</sub> 为各手的标定基准，则

```math
q_{\mathrm{rot}}(s)=q_0\left(0.25+3.75\frac{s^2}{s^2+0.8^2}\right).
```

静止时取 0.25q<sub>0</sub>，高速时趋近 4q<sub>0</sub>。使用已估计的角速度可以避免单个异常测量直接放大自身权重。令 W = diag(q<sub>p</sub> I<sub>3</sub>, q<sub>rot</sub> I<sub>3</sub>)，连续白加速度模型离散化后得到

```math
Q=\begin{bmatrix}
\frac{\Delta t^3}{3}W & \frac{\Delta t^2}{2}W\\
\frac{\Delta t^2}{2}W & \Delta t W
\end{bmatrix},\qquad
P^-=FPF^\top+Q.
```

F 为误差状态转移矩阵。位置误差由速度误差积分，旋转块使用本步旋转及 SO(3) 左雅可比传播。设测量协方差为 V，观测矩阵 H = [I<sub>6</sub>  0]，新息及其协方差为

```math
\nu=\begin{bmatrix}
p_m-p^-\\
\mathrm{Log}(R_m(R^-)^\top)
\end{bmatrix},\qquad
S=HP^-H^\top+V.
```

**异常观测检测。** 取后三维旋转新息 ν<sub>R</sub> 及其协方差块 S<sub>R</sub>，计算归一化新息平方

```math
D^2=\nu_R^\top S_R^{-1}\nu_R.
```

在模型匹配、误差近似高斯时，D<sup>2</sup> 近似服从三自由度卡方分布。代码以 16.266 为初始门限。超限只表示与预测不符，快速转腕也可能触发。连续三帧疑似异常时，比较相邻两段角速度和位置变化，确认静稳或运动连贯后重新初始化。断流超过 0.35 s 或确认后的大幅姿态修正会触发 0.25 s 平滑过渡。

**正常测量更新。** 通过卡尔曼增益得到误差修正量，旋转部分左乘到预测姿态上。

```math
\begin{aligned}
K&=P^-H^\top S^{-1},\qquad \delta x=K\nu,\\
p^+&=p^-+\delta p,\qquad
R^+=\mathrm{Exp}(\delta\theta)R^-,\\
v^+&=v^-+\delta v,\qquad \omega^+=\omega^-+\delta\omega.
\end{aligned}
```

协方差先按 Joseph 形式更新，再用左雅可比将误差重置到新姿态的切空间。

```math
P_J=(I-KH)P^-(I-KH)^\top+KVK^\top.
```

</details>

### 3. 六维加权阻尼最小二乘逆运动学

手腕转动几度就可能让指尖偏离袋口。求解器用特征长度统一位置与角度误差的尺度，并在接近奇异位形时增大阻尼，减少关节突变。

<details>
<summary>展开六维加权阻尼最小二乘逆运动学的数学推导</summary>

**为什么同时优化位置和朝向？** 撑住袋口时，腕部位置不变也可能发生指尖偏移。若指尖到旋转轴的垂直距离为 r，转角为 θ，则位移为 2r sin(|θ|/2)。以 r = 0.18 m 为例，转动 5° 就会产生约 15.7 mm 的指尖位移。这是几何示例，实际偏移随指形和旋转轴变化。

#### 从正运动学到局部线性方程

设一侧机械臂的关节角为 q ∈ ℝ<sup>6</sup>，正运动学给出当前手掌位姿 (p(q), R(q))，映射目标为 (p<sup>∗</sup>, R<sup>∗</sup>)。用世界坐标系中的位置差和旋转向量表示误差。

```math
e_p=p^\ast-p(q),\qquad
e_R=\mathrm{Log}\left(R^\ast R(q)^\top\right).
```

对小关节增量 Δq，一阶近似为

```math
\begin{aligned}
p(q+\Delta q)&\approx p(q)+J_p\Delta q,\\
R(q+\Delta q)&\approx\mathrm{Exp}(J_R\Delta q)R(q).
\end{aligned}
```

因此需要同时满足 J<sub>p</sub> Δq ≈ e<sub>p</sub> 和 J<sub>R</sub> Δq ≈ e<sub>R</sub>。用特征长度 L 将角度误差换成等效位移，构造

```math
J_w=\begin{bmatrix}J_p\\ LJ_R\end{bmatrix},\qquad
e_w=\begin{bmatrix}e_p\\ Le_R\end{bmatrix}.
```

默认 L = 0.18 m，此时 1° 的朝向误差等效于约 3.14 mm 的位置误差。增大 L 会提高姿态项在误差取舍中的权重。

#### 从目标函数推导关节增量

接近奇异位形时，某些末端运动方向只能通过很大的关节变化实现。对增量加入二次惩罚，得到阻尼最小二乘问题。

```math
\boxed{
\min_{\Delta q}\ \Phi(\Delta q)=
\|J_w\Delta q-e_w\|_2^2+\lambda^2\|\Delta q\|_2^2
}
```

在本轮迭代中，加权雅可比矩阵 J<sub>w</sub>、加权误差向量 e<sub>w</sub> 和阻尼系数 λ 保持不变。展开平方范数可得

```math
\begin{aligned}
\Phi(\Delta q)
&=(J_w\Delta q-e_w)^\top(J_w\Delta q-e_w)
+\lambda^2\Delta q^\top\Delta q\\
&=\Delta q^\top(J_w^\top J_w+\lambda^2I)\Delta q
-2e_w^\top J_w\Delta q+e_w^\top e_w.
\end{aligned}
```

对 Δq 求梯度并令其为零。

```math
\begin{aligned}
\nabla_{\Delta q}\Phi
&=2J_w^\top(J_w\Delta q-e_w)+2\lambda^2\Delta q=0,\\
(J_w^\top J_w+\lambda^2I)\Delta q&=J_w^\top e_w.
\end{aligned}
```

当 λ > 0 时，系数矩阵正定，因此本步的无约束解唯一。

```math
\boxed{\Delta q=(J_w^\top J_w+\lambda^2I)^{-1}J_w^\top e_w}
```

这给出一次线性化的解。更新关节角后需要重新计算位姿和雅可比矩阵，逐步求解原来的非线性问题。

#### 奇异值与自适应阻尼

设 J<sub>w</sub> = UΣV<sup>T</sup>，将奇异值分解代入上式可得

```math
\Delta q=\sum_j\frac{\sigma_j}{\sigma_j^2+\lambda^2}
v_j u_j^\top e_w.
```

无阻尼时，非零奇异值对应的增益为 1/σ<sub>j</sub>。加入阻尼后，当 σ<sub>j</sub> 趋近零时，增益也趋近零。求解器根据最小奇异值调整阻尼。

```math
\lambda=0.002+0.024\left[\max\left(0,1-\frac{\sigma_{\min}}{0.03}\right)\right]^2.
```

#### 实际实现中的连续性和关节限位

设 q<sub>0</sub> 为上一帧指令，d = q − q<sub>0</sub> 为当前迭代点相对它的偏移。令 D = diag(b<sub>j</sub>)，其中 b<sub>j</sub> 反映第 j 个关节接近角度边界的程度。

```math
b_j=\max\left(0,1-\frac{\min(q_j-q_j^{\min},q_j^{\max}-q_j)}{0.15}\right).
```

在基础目标中加入连续性项和边界项，取 μ = 4 × 10<sup>−6</sup>、η = 4 × 10<sup>−4</sup>。

```math
\Phi_{\mathrm{impl}}=\Phi+\mu\|d+\Delta q\|^2+\eta\|D\Delta q\|^2.
```

沿用前面的求导步骤，就得到 [wrist_ik.py 中 solve 函数](rigid_v2/wrist_ik.py) 实际求解的线性系统。

```math
\boxed{
\left[J_w^\top J_w+(\lambda^2+\mu)I+\eta D^\top D\right]\Delta q
=J_w^\top e_w-\mu d
}
```

实现通过线性方程求解器直接得到增量，再将 q + Δq 投影到关节角范围内。每帧最多评估 18 个候选姿态，以加权位姿残差和相对上一帧的关节偏移选优。位置误差不超过 2 mm 且角度误差不超过 1° 时接受结果，否则保留上次指令。这两个阈值是求解器判据，不能视为机器人实际跟踪精度。

</details>

### 4. 手指重定向与 LEAP Hand 适配

每只手用八个骨架点描述四指运动。外部重定向算法求解手指关节，项目适配层将结果转换到左右 LEAP Hand 的关节顺序与方向。

<details>
<summary>展开手指重定向与 LEAP Hand 适配的数学推导</summary>

每侧取拇指、食指、中指和无名指的指尖及其父节点，共八个局部点。将它们按行组成 U<sub>h</sub> ∈ ℝ<sup>8×3</sup>。用人手参考基 B<sub>h</sub> 与 参考机器人模型的局部基 B<sub>m</sub> 对齐方向，得到参考点集

```math
U_m=1.5\,U_h B_h B_m^\top.
```

这里的 1.5 是手指局部骨架的尺度系数，腕部位移仍按 1∶1 映射。项目适配层将这些点填入参考骨架，固定原模型的七个机械臂关节，仅优化手指关节。向量匹配的基本形式可写成

```math
\min_{q_f^{\min}\le q_f\le q_f^{\max}}
\sum_{(a,b)}w_{ab}\left\|
[p_b(q_f)-p_a(q_f)]-[u_b-u_a]\right\|^2.
```

上式说明向量约束的几何含义，具体目标项和权重由实验室版本的外部重定向代码构造。求解结果经过关节重排、轴向符号修正和限位后送给 LEAP Hand。每侧输出 [q<sub>arm</sub>; q<sub>f</sub>] 共 22 个关节角。操作者只改变捏合手势时，手指优化器不会修改腕部目标。

</details>

### 5. 关节负载估计与振动反馈

从执行器力矩中扣除估计的空载力矩，再结合速度和跟踪误差计算振动强度。仿真接触力提供独立对照，便于检查空载误振和接触漏检。

<details>
<summary>展开关节负载估计与振动反馈的数学推导</summary>

从关节速度差分估计加速度，用仿真动力学预测空载所需驱动力矩。M 是质量矩阵，h 为偏置力，τ<sub>passive</sub> 为被动力矩。

```math
\begin{aligned}
\widehat{\ddot q}_k&=(\dot q_k-\dot q_{k-1})/\Delta t,\\
\hat\tau_{\mathrm{free}}&=M(q)\widehat{\ddot q}+h(q,\dot q)-\tau_{\mathrm{passive}},\\
r&=\tau_{\mathrm{actuator}}-\hat\tau_{\mathrm{free}}.
\end{aligned}
```

在手指关节上取残差绝对值，用目标角与实际角偏差增加受阻动作的权重，并降低快速运动时的响应。

```math
\ell_j=|r_j|\frac{0.4+0.6\min(1,|q_j^{\mathrm{cmd}}-q_j|/0.04)}
{1+0.08|\dot q_j|}.
```

每根手指取四个关节中的最大值，再通过死区 a、饱和值 b 和时间常数 0.04 s 的一阶平滑得到反馈强度。

```math
\begin{aligned}
s_f&=\mathrm{clip}\left(\frac{\max_{j\in f}\ell_j-a}{b-a},0,1\right),\\
y_{f,k}&=y_{f,k-1}+(1-e^{-\Delta t/0.04})(s_f-y_{f,k-1}).
\end{aligned}
```

y<sub>f</sub> 表示负载强弱，不能直接解释为牛顿数。捏住薄膜和两指直接接触可能产生相似的负载，因此仅凭振动无法确认袋口已被抓住。仿真保留法向接触力作为独立对照，便于评估误触发、漏检和响应延迟。

</details>

## 范围与依赖

本仓库归档算法和仿真脚本。运行依赖 ROS 2 Humble、MANUS SDK 与消息包、libsurvive、MuJoCo、NumPy、SciPy 和上述实验室重定向环境。场景模型、设备编号、安装偏移、滤波标定数据和运行日志由本地维护。原版脚本的离线检查已通过，现场朝向精度及负载反馈效果仍待验证。
