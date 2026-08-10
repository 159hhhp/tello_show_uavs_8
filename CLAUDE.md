# CLAUDE.md

本文件为 Claude Code (claude.ai/code) 在本仓库工作时提供指导。

## 项目概述

多无人机演示系统：一套 MATLAB 实时控制程序，驱动 **8 架 DJI Tello 无人机**完成编队、对冲（迎面穿越）、十字路口、杂乱飞行等编排动作，通过 **CBF（控制障碍函数）安全滤波器** 实现避碰。无人机位置由 **OptiTrack 动作捕捉系统**（NatNet SDK 4.1）提供，控制指令通过 **UDP**（端口 8889，`rc` 指令）下发。Xbox 手柄用于切换演示状态机。代码中的注释均为中文。

所有 `.m` 代码都是**脚本/函数式 MATLAB**——没有构建系统、没有测试套件、没有包结构。入口直接在 MATLAB 编辑器中运行。

## 如何运行

分三个层级，从"无需硬件"到"真实飞行"：

**1. 离线仿真 / 可视化演示**（无需无人机、OptiTrack、手柄）：
- `cbf_2d/multiagent_safetest.m` —— 在 10 个智能体上仿真 CBF 安全滤波器的周期性对冲。**无需硬件时测试安全滤波器的最佳方式。**
- `Visualv1.2/demo1.m`、`demo2.m`、`demo3.m` —— `drawfunction` 二维可视化的独立演示。
- `testTrajectory.m` —— 动画演示"杂乱飞行"模式所用的 `trajectory()` 路径点。
- `formation_1/run.m` —— 旧的 5 机编队仿真（一阶积分器，非真实控制）。

**2. 日志后处理**（`draw_log.m`、`draw_log2.m`）：先修改硬编码的 `load('E<yyMMdd_HHmmss>.mat')` 文件名，再运行，即可对比某次飞行记录的设定轨迹与实际轨迹及控制量。

**3. 完整硬件演示**：`main.m` —— 需要 8 架 Tello 开机并 ping 通、OptiTrack 主机在网、已连接 Xbox 手柄。`puanduanIP(ip)` 会阻塞等待每架无人机 IP 都能 ping 通后才继续。`test.m` 是旧版入口，用阻塞循环调用 `timer_callback`，而非 `timer` 对象。

## 运行时架构

`main.m` 即整个实时系统。初始化阶段：

1. 将 `optitrack_c`、`velocity_controller`、`peripheral`、`follow_or_surround`、`cbf_2d`、`Visualv1.2` 加入路径。
2. 打开 UDP 命令端口（8889），列出 8 架无人机的 IP（`192.168.1.111/122/113/114/115/116/117/119`），创建手柄句柄（`vrjoystick(1)`），连接 OptiTrack 客户端，创建可视化窗口。
3. 通过 `tello_init_struct` 构建 `tello_s` 结构体数组（每架无人机一个元素）。
4. 以 `ctrl_period = 50e-3` 启动 `timer`，其回调 `timer_callback` 即控制流水线。
5. 主 `while true` 循环根据 `run_state` 发送 `takeoff`/`land`/`rc …` UDP 指令；按手柄 BACK 时把 `tello_s_buffer` 记录到 `E<yyMMdd_HHmmss>.mat`；并刷新可视化。

**每周期控制流水线**（`main.m` 中的 `timer_callback`，`test.m` 中也有）：

1. `update_from_optitrack` —— 拉取每架无人机的最新位姿。**按 OptiTrack 刚体 `ID` 索引，必须与 `tello_s` 的下标（1..8）一致。**
2. `gamepad2uavcmd` —— 读取手柄；按键组合选择 `run_state`（1=飞行，0=降落，2=中心对冲，3=编队，4=一字对冲，5=十字路口，6=杂乱飞行）。每个状态又是一个子状态机（`formation_state`、`collision_avoidance_state`、`min_state`、`run_flag`），按 A 键推进。
3. 按当前状态下的轨迹公式为每架无人机设置设定值 `p_ref`。
4. 位置控制：`u_aim(:,i) = -1.0 * (p - p_ref)`（纯比例，x-y-z）。
5. **安全滤波**：仅在水平面（x-y）上执行 `distributed_safety_filter(p_2d, u_aim_2d, safe_distance, 100)`；z 通道不滤波直接透传。`safe_distance` 是全局变量，随运行状态在 0.1–0.5 m 间变化。
6. `tello_update_velocity_controller` —— 每架无人机速度 PID（`velocity_controller_run`），输出限幅到 ±100 → UDP `rc roll pitch throttle yaw` 指令。

## 关键数据结构

- **`tello_s`** —— 结构体数组，每架无人机一个元素（见 `tello_init_struct.m`）：`.ip`、`.v_ctrl`（速度 PID 状态）、`.u_safe`、`.p_ref`、`.safe_distance`、`.ctrl_period`、`.info`。`.info` 是 `plant_info.m` 维护的机体状态：`.p/.v/.a`（位置/速度/加速度，速度与加速度由 OptiTrack `fTimestamp` 差分求得）、`.q` 四元数、`.angle` 欧拉角（ZYX），以及 `_last` 历史字段。
- **`cmd`** —— 手柄结构体（`gamepad2uavcmd.m`）：`.yaw/.throttle/.roll/.pitch` 摇杆轴，`.A/.B/.X/.Y/.LB/.RB/.back/.start` 按键。`.back` = 降落并保存日志，`.start` = 起飞。
- **全局变量** —— `main.m`/`test.m` 主循环与 `timer_callback` 之间几乎全部通过 `global` 变量共享状态（`tello_s`、`cmd`、`run_state`、`p_ref`、`safe_distance`、`t_formation`、`t_collision_avoidance`、`formation_state`、`collision_avoidance_state`、`min_state`、`run_flag`、`main_begin`、`t_controller`）。新增/修改全局状态需谨慎——所有使用点都要靠全文搜索确认。

## 功能模块

- **`optitrack_c/`** —— NatNet 客户端封装。`init_optitrack(host_ip, client_ip)`（组播）、`update_from_optitrack`/`getdata_from_optitrack` 取帧、`plant_info` 做状态估计。**两个取帧函数都重复实现了同一套坐标系变换** `p = [x; -z; y]` 加固定 π/4 四元数旋转和 −π/2 偏航偏移，用于把 OptiTrack 世界系映射到控制系——改一个务必同步另一个。`NatNetSDK/` 是随附的 SDK；`lib/` 存放原生 DLL（由 `assemblypath.txt` 注册）。
- **`velocity_controller/`** —— 速度 PID。调好的增益在 `velocity_controller_init.m`（当前生效的是"2024.04.01 ver 3.0"块，其余为注释掉的调参历史）。`velocity_controller_run` 先用实测偏航角把全局系速度设定值旋转到机体系再进 PID；`pid_run` 对偏航通道使用环绕角差（`is_angle=true`）。
- **`cbf_2d/`** —— 安全滤波器，即研究核心。`centralized_safety_filter.m` 对所有智能体加场地边界求解一个 QP（`quadprog`，Optimization Toolbox）；`distributed_safety_filter.m` + `DG_lamda.m` 做 50 次分布式 ADMM 式迭代求解各智能体的 QP。`main.m` 当前调用的是**分布式**版本（集中式调用已注释）。两者都把智能体视为半径 0.15 的圆盘；`radius_agent`、`safe_distance` 与 α 衰减逻辑都在此调参。
- **`Visualv1.2/drawfunction.m`** —— 二维实时可视化：无人机画成三角形，带速度箭头和碰撞预警弧（黄→红）。注意其源码注释是乱码（编码问题），但代码本身有效。其中的 `safeDistance`/`alertThreshold` 常量与控制滤波器的参数互相独立。
- **`trajectory.m`** —— 分段路点生成器（返回 2×8 位置），用于"杂乱飞行"模式；`getPositions.m` 是另一套路点。

## 约定与注意事项

- **没有测试。** 验证方式是先在离线环境跑 `multiagent_safetest.m` 仿真，再做真实飞行。凡改动控制增益、安全滤波器或坐标变换，都应先离线仿真验证。
- **两个入口的无人机 IP 不一致**：`main.m` 中 2 号机是 `192.168.1.122`；`test.m` 中是 `192.168.1.112`。在两套入口间切换时注意对齐。
- **OptiTrack 刚体 ID 必须与下标 1–8 对应**（见 `update_from_optitrack`）。
- **日志文件**：仓库里提交了大量 `E<yyMMdd_HHmmss>.mat`（每个 1–6 MB，内含 `tello_s_buffer` 数组）。它们是飞行数据而非源码，不要改动；注意它们显著增大了仓库体积。
- **`main.asv`** 是 `main.m` 的 MATLAB 自动保存副本，已过期；`Copy_of_main.m`、`final.m`、`backup.m`、`safety_filter.m`、`decentralized_safety_filter.m`、`half_space_2D.m`、`Extremumseeking1.m`、`formation_1/`、`follow_or_surround/`、`identi_result/` 都是旧实验代码，不在当前演示链路中——仅作参考阅读。
- 依赖 MATLAB 工具箱：Optimization Toolbox（`quadprog`）、Navigation/Aerospace 四元数函数（`quat2eul`、`eul2quat`、`quatmultiply`、`quat2angle`），以及 `vrjoystick`/`udpport`/`timer`。
