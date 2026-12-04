# TRON2_Monitor
A ROS 2-based monitoring and diagnostics framework for TRON2 robots, integrating real-time motion visualization, policy telemetry, state estimation, external force monitoring, and multi-robot collaboration analysis.

## 仓库结构

源码按实验功能组织，当前通过一个 ROS 2 包 `tron2_monitor` 构建和发布。新增节点、配置或测试时，在对应模块开发，并在 `src/tron2_monitor/CMakeLists.txt` 注册安装或测试目标。

```text
TRON2_Monitor/
├── src/tron2_monitor/          # ROS 2 包清单与构建入口
├── third_party/
│   ├── ros2-bridger/           # 预留厂商 bridge 集成
│   └── robot-visualization/    # 预留第三方可视化集成
├── tron2_description/          # SFYG 官方模型安装规则
│   ├── urdf/                   # 预留实验室自有模型描述
│   └── meshes/                 # 预留与自有模型匹配的网格
├── tron2_telemetry/
│   ├── sdk_bridge/             # 关节与 IMU 接入、演示源与字段转换测试
│   ├── policy_monitor/         # P2 策略推理、动作与目标遥测
│   └── motor_monitor/          # 电机状态、温度和反馈采集
├── tron2_visualization/
│   ├── rviz/                   # 单机模型布局
│   ├── plotjuggler/            # 预留实机关节与策略曲线布局
│   └── launch/                 # 实时、录制与回放启动文件
├── tron2_diagnostics/
│   ├── telemetry_health/       # SFYG 分组在线自检、诊断配置及回归测试
│   ├── tracking_error/         # 指令与反馈误差
│   ├── latency_monitor/        # 采样、推理与传输时延
│   └── stability_monitor/      # 支撑与稳定性指标
├── tron2_state_estimation/     # P3 基座状态、接触观测与漂移评估
├── tron2_force_estimation/
│   ├── gmo/                    # 广义动量观测器
│   └── force_visualization/    # 估算力与参考坐标系显示
├── tron2_multi_robot/
│   ├── formation_monitor/      # 编队相对位姿与同步
│   └── payload_monitor/        # 协同搬运载荷
├── recording/                  # rosbag2 录制与回放 QoS
├── analysis/                   # 离线 MCAP 质量检查
└── README.md
```

只含 `.gitkeep` 的目录用于后续开发。当前官方 URDF、网格和授权文件仍从锁定版本的 `.model-cache` 安装；实验录包保存在本地 `bags/`。安装后的包名、配置路径、可执行文件名和模型资源 URI 与 P0/P1 一致。

## 单机运行（P0 / P1）

当前目标模型为 **SFYG_TRON2A，双足、单支六轴机械臂和双指夹爪**。启动前核对铭牌的 A/B 后缀。仓库提供 ROS 2 Humble 包 `tron2_monitor`。同一份 RViz 配置适用于合成数据、真机和离线回放。模型以机身为固定坐标系，当前画面显示关节运动，场地中的基座轨迹留给 P3。

### 构建与首次录制

以下命令在 Ubuntu 22.04、ROS 2 Humble 环境下从仓库根目录执行。模型单独获取，只检出已锁定版本的 SFYG URDF 和网格。已有对应模型时可在构建命令末尾加 `--cmake-args -DMODEL_ROOT=/absolute/path/to/robot-description`。

```bash
source /opt/ros/humble/setup.bash
sudo apt install python3-colcon-common-extensions ros-humble-rviz2 ros-humble-robot-state-publisher ros-humble-rosbag2 ros-humble-rosbag2-storage-mcap ros-humble-diagnostic-updater ros-humble-diagnostic-aggregator
git clone --filter=blob:none --sparse https://github.com/limxdynamics/tron2-robot-description.git .model-cache
git -C .model-cache checkout --detach 72450f9a0e610d623e6b8eeff300b930067282d9
git -C .model-cache sparse-checkout set tron2a/SFYG_TRON2A/urdf tron2a/SFYG_TRON2A/meshes
colcon build --base-paths src --packages-select tron2_monitor
source install/setup.bash
mkdir -p bags
ros2 launch tron2_monitor monitor.launch.py source:=demo bag:="$PWD/bags/sfyg_demo"
```

看到完整模型、左膝和机械臂运动后按 Ctrl+C，等待 recorder 写完。示例产生 50 Hz 的合成关节与静止 IMU 数据。省略 `bag` 可只看实时画面，`rviz:=false` 适用于无显示器的采集机。每次录制选新目录，单文件达到 2 GiB 时分卷。

### P0 真机接入

1. 登记铭牌构型、固件、SDK/bridge 版本、运行主机和时间戳时钟域。使用与机器人相同的 DDS 域检查 `ros2 topic list -t`、`ros2 topic info -v <topic>`、`ros2 topic echo --once <topic>`，分别确认腿、臂、夹爪和 IMU 的数据来源。现场对每组反馈核对采样时间、关节名称、顺序、正方向和单位。
2. **已有标准 ROS 话题**时用 bridge 模式。将下例参数替换为现场的 `sensor_msgs/msg/JointState` 和 `sensor_msgs/msg/Imu` 话题。腿与臂独立发布时通过 `arm_topic:=/actual/arm_states` 接入第二路具名关节消息。两路使用同一时钟域且关节集合互斥。位置与速度采用 rad、rad/s，滑动关节采用 m、m/s。IMU 要求数据已表达在官方模型的 `base_imu` 或 `r1/base_imu` 轴系，单位为 rad/s、m/s²。
3. **直接使用 LimX Python SDK** 时先在运行节点的 Python 环境安装与固件、架构匹配的厂商 wheel。适配器调用 `subscribeRobotState` 和 `subscribeImuData`，保留 SDK 纳秒源时间，将 wxyz 转成 ROS 四元数字段。反馈自带与 URDF 对应的电机名时，可省略 `mapping`；否则提供按实际 SDK 数组索引排序的 JSON 数组。每项格式为 `{"name":"knee_L_Joint","sign":1,"offset":0.0}`，示例只说明一行，实际文件每个通道一行。位置换算为 `sign*q + offset`，速度与估算力矩乘以同一符号。机械臂若走独立 ROS 驱动，同样可传入 `arm_topic`。未接入的关节保持缺测。[LimX SDK 指南](https://www.limxdynamics.com/en/documents/856848486581276672)

```bash
# 选与现场接口相符的一种
ros2 launch tron2_monitor monitor.launch.py source:=bridge joint_topic:=/actual/joint_states imu_topic:=/actual/imu bag:="$PWD/bags/sfyg_bridge_01"
ros2 launch tron2_monitor monitor.launch.py source:=sdk robot_ip:=10.192.1.2 mapping:=/absolute/path/to/verified_mapping.json bag:="$PWD/bags/sfyg_sdk_01"
```

可通过 `notes:='firmware=... sdk=... clock=... calibration=...'` 将实验条件随包记录。P0 先取一段静止数据和已知的单关节动作，逐项对照 RViz 方向、零位及 IMU 重力轴，再进入连续录制。标准化输出为 `/r1/joint_states`、`/r1/imu`；`effort` 在 SDK 模式下表示电机估算输出力矩。夹爪缺测会在验包报告中列出。

### 在线遥测自检（ROS 2 Humble）

实时启动模式默认运行独立自检节点。节点订阅标准关节与 IMU 反馈，按左腿、右腿、六轴臂、夹爪及 IMU 发布到 `/diagnostics`。每个关节独立计时；腿部持续上报时，机械臂断流仍可单独检出。实时录制自动保存原始诊断。回放时播放包内已有的诊断，旧包仍可用于查看姿态和传感器数据。

```bash
ros2 launch tron2_monitor monitor.launch.py source:=demo aggregate:=true
# 在同一 DDS 域的另一个终端查看
ros2 topic echo /diagnostics --once
ros2 topic echo /diagnostics_agg --once
```

安装了 `rqt_robot_monitor` 的工作站可以打开聚合树 `/r1/Telemetry`。状态字段 `missing` 表示尚未收到有效样本，`stale` 列出超时关节，`oldest_valid_age_s` 给出组内最久未更新的已观测通道年龄。最近 32 个有效到达时刻用于估计各通道接收频率，组内取最低值。到达间隔使用本机单调时钟，源时戳单独统计重复和倒退。统计范围从标准化话题的订阅端开始；上游适配器已丢弃的样本只会表现为反馈减少或中断。

自检默认每 0.2 秒发布一次，超时初值为 1 秒，最低频率告警默认关闭。按现场数据修改 `tron2_diagnostics/telemetry_health/sfyg.yaml` 的副本，通过 `health_config:=/绝对路径/sfyg.yaml` 加载。例如在 `ros__parameters` 下添加 `arm.timeout_s: 0.5` 或 `arm.minimum_hz: 10.0`。以上数值仅为配置示例。夹爪默认可选，从未提供夹爪反馈时状态显示为可选数据缺失；实验依赖夹爪时设置 `gripper.required: true`。

### 离线复盘与 P1 验收

在已停止实时采集的环境或独立 ROS_DOMAIN_ID 中执行。回放启动 rosbag2 player 与 RViz，从包中恢复关节、IMU、模型描述和两类 TF。回放机需安装同版本监控包以解析模型网格。

```bash
source install/setup.bash
export ROS_DOMAIN_ID=73
ros2 bag info bags/sfyg_demo
ros2 run tron2_monitor inspect_bag.py bags/sfyg_demo
ros2 launch tron2_monitor monitor.launch.py source:=replay bag:="$PWD/bags/sfyg_demo"
```

正式验收时录制略多于 10 分钟，运行 `ros2 run tron2_monitor inspect_bag.py bags/<run> --min-seconds 600`。验包工具按采样时戳输出每组关节与 IMU 的数量、时长、平均频率、最大间断、无效样本和非递增时间戳，校验双腿和六轴臂的覆盖、IMU frame、动态与静态 TF 和模型描述。独立腿臂话题按各自的关节集合统计。标准传感器消息没有源序号，缺包量需要用设备计数器另外核实。MCAP 保存的接收时间可用于与源时间对照。

若工作站装有 rqt_plot，可在与回放相同的 DDS 域运行以下命令，边看 RViz 中的动作边查 IMU 三轴加速度。

```bash
ros2 run rqt_plot rqt_plot /r1/imu/linear_acceleration/x /r1/imu/linear_acceleration/y /r1/imu/linear_acceleration/z
```

### 通用工具分工

2026-11-29 在 ROS 2 Humble 容器用合成数据完成单机验证。连续录制 609.260 s，关节和 IMU 各 30,460 帧，两路平均 49.99 Hz、最大采样间隔 35.84 ms，18 个活动关节及对应 TF 齐全。另用短包在独立 DDS 域启动 RViz 离线回放，确认双足和机械臂模型可见，并测试了双腿、机械臂分路输入。上述数值来自软件测试，真机采样性能需在现场另测。

| 工具 | 引入阶段 | 在本项目中的用法 |
|---|---|---|
| RViz2 | P1 默认 | 检查 SFYG 模型、关节方向、TF 和回放。默认布局已随包安装。[RViz2](https://github.com/ros2/rviz) |
| rosbag2 + MCAP | P1 默认 | 负责录制、分卷和原速回放；其他查看器共享同一份实验文件。[rosbag2](https://github.com/ros2/rosbag2) |
| PlotJuggler | P1 实验工作站可选，P2 策略曲线复用 | 用 ROS 2 Topic Subscriber 订阅关节及 IMU，或在离线回放时订阅相同话题。首次实验按名称选择左膝、腕关节位置与 IMU 三轴量，核准映射后保存现场布局。[ROS 插件](https://github.com/PlotJuggler/plotjuggler-ros-plugins) |
| rqt | P0 联调可选 | 用 rqt_graph 查发布者和订阅者，用 Topic Monitor 看类型、消息字段与连接。P2 可接诊断面板。[rqt](https://github.com/ros-visualization/rqt) |
| Foxglove | P1 可选工作站查看器 | 先用本地 MCAP 做图表复盘。需要远程实时查看时再部署开源 Foxglove Bridge。现行 Foxglove 应用与开源 bridge 分别评估许可。[Foxglove ROS 2](https://docs.foxglove.dev/docs/getting-started/frameworks/ros2) · [Bridge 源码](https://github.com/foxglove/foxglove-sdk) |
| Rerun | P1 可选离线查看器，P3/P4 分析 | 直接打开 MCAP 检查支持的标准消息；多机相对轨迹、接触事件等派生结果后续通过其 SDK 记录。[Rerun ROS 2 集成](https://rerun.io/docs/howto/integrations/ros2-nav-turtlebot) |

## 真机实验开发路线

调研日期为 2026-11-29。P0/P1 的单机包已实现，现场标定和真机验收待完成。P2 起将策略遥测关联到同一实验时间轴。

### 开源选型与迁移边界

| 能力 | 直接引入的项目 | 本仓库负责的工作 |
|---|---|---|
| 真机数据接入 | 优先核发现机已安装的厂商 ROS 2 bridge，缺字段时用 SDK 只读订阅。官方 RobotState 含 stamp、q、dq 和估算输出力矩 tau，另有 IMU 回调。[LimX SDK 指南](https://www.limxdynamics.com/en/documents/856848486581276672) | 建实际机型的关节索引、符号、零位与单位表，保留原始时间戳、时钟来源和力矩语义。SDK 二进制作为外部依赖。 |
| 实时运动可视化 | 选对应构型的官方模型，用 robot_state_publisher 将关节状态转成 TF，用 RViz2 显示模型、轨迹和力箭头。[TRON2 模型](https://github.com/limxdynamics/tron2-robot-description) · [robot_state_publisher](https://github.com/ros/robot_state_publisher) · [RViz](https://github.com/ros2/rviz) | 保存显示布局，校验关节方向和 IMU 安装位姿。基座在场地内的运动由里程计或外部定位提供。 |
| 曲线与实验回放 | PlotJuggler 配 ROS 插件画实时曲线，rosbag2 配 MCAP 插件录制及回放。[PlotJuggler](https://plotjuggler.com/) · [ROS 插件](https://github.com/PlotJuggler/plotjuggler-ros-plugins) · [rosbag2](https://github.com/ros2/rosbag2) | 配置话题白名单、QoS、分卷和曲线布局。每次实验附上模型、策略、配置版本及校准编号，录入静态 TF，验证离线重建。 |
| 运行健康与策略监测 | ROS diagnostics 提供状态消息和聚合工具。官方 Python 部署示例提供 ONNX 策略运行入口，可参照实际部署代码选取采样位置。[ROS diagnostics](https://github.com/ros/diagnostics) · [TRON2 策略部署示例](https://github.com/limxdynamics/tron2_rl_deploy_python) | 自研策略埋点、丢帧和过期检查。记录输入样本序号、推理起止、原始动作、限幅后下发目标与反馈；按控制模式比较同单位的目标和实测值。 |
| 状态估计 | 有可靠里程计和 IMU 时用 robot_localization 建融合基线；足式构型可用接触辅助 InEKF 实现作算法起点。[robot_localization](https://index.ros.org/p/robot_localization/) · [legged_state_estimator](https://github.com/mayataka/legged_state_estimator) | 轮足实现轮速里程计及打滑判定；平足实现支撑脚识别、运动学观测和滑移降权。输出基座位姿、速度、协方差和有效标志。以场地参考轨迹验证漂移。 |
| 外力监测 | 有六维力传感器时，复用 ROS 的 WrenchStamped 表示力与力矩，RViz 显示方向。模型法可参考开源接触力求解实现。[iCub 接触力求解](https://robotology.github.io/robotology-documentation/doc/html/iDynContact_8h_source.html) | 有传感器先做零偏、工具重力和力矩参考点补偿。仅有电机估算力矩时，先输出关节残差和异常事件；已知接触位置、支撑条件且可观测时，再估计指定部位外力。用独立测力计验证幅值、方向和误报。 |
| 多机器人协同分析 | 复用 TF、RViz 和 rosbag2 展示同一时间轴上的多台机器人。Open-RMF 的 fleet adapter 面向车队接入与调度，若将来出现交通调度需求再评估。[Open-RMF 集成说明](https://osrf.github.io/ros2multirobotbook/integration_fleets.html) | 自研跨机对时质量、共同坐标标定、相对位姿误差、任务阶段时差。搬运实验增加物体坐标系和两端载荷占比，缺少可验证力数据时标为不可用。 |

### 数据接口和部署

- 机载采集仅订阅现有反馈。策略进程将带序号的快照写入有界队列，由后台发布；队列满时统计丢帧。工作站负责 RViz、曲线、分析与回放。实测无线丢包影响复盘时，原始高频数据在机载端落盘，工作站订阅降采样流。
- 建议每机使用独立命名空间，如 /r1/joint_states、/r1/imu、/r1/policy_step、/r1/odom。TF frame 名也显式加前缀，如 r1/base_link。两机各自维护 odom；取得场地标定后再接到共同的 lab 坐标系。标准消息优先，策略步骤单独定义带版本的消息。
- 每次运行生成 run_id，记录机型、固件、SDK、关节表、策略模型哈希、动作缩放和采样配置。实验内使用设备采样时间对齐，另外记录接收时间排查排队；推理耗时采用同机单调时钟。跨机记录时钟偏差和不确定度，超过任务预算的区间跳过协同时差计算。
- 发行版先以现机 SDK/bridge 支持矩阵为准。官方指南提供 Humble 环境示例，项目锁定版本前要在目标架构验证 ROS 包、MCAP 插件和消息兼容性。模型与 SDK 的再分发许可分别核对。[LimX SDK 指南](https://www.limxdynamics.com/en/documents/856848486581276672)

### 实施顺序与验收

以下为单人开发、有真机时段条件下的粗估。每个阶段保留一段有实验标注的回放数据，后续阶段用同一数据做回归。

| 阶段 | 交付 | 完成条件 |
|---|---|---|
| P0，1–2 天 | 构型与接口清单、短录包。登记是否有里程计、接触信号、六维力传感器、动捕，以及各路实测频率和时间域 | 静止与单关节动作能对应到正确关节、轴和符号；列出无法取得的信号及受影响的指标。 |
| P1，约 1 周 | 单机启动配置、RViz 和 PlotJuggler 布局、MCAP 录制配置 | 建议以连续 10 分钟录制验收。断开真机后能重建姿态与关节曲线，报告各流实际频率、最大间断、丢帧数或可用性。 |
| P2，约 1 周 | 策略遥测、诊断聚合和实验摘要 | 对标注的限幅或超时事件，能从策略输入追到下发目标与反馈。对比启用前后的控制周期及推理耗时 p99，由实机基线确定可接受开销。 |
| P3，约 2–3 周 | 单一构型状态估计、外力实测或残差监测 | 用静止和已知距离轨迹报告速度偏置、终点漂移；用已知载荷及无外载动作报告力误差或事件检出率、误报率。分别标注支撑切换和滑移区间。 |
| P4，约 1–2 周 | 双机同场回放和协同实验报告 | 让两机观测同一同步事件，量化对时误差；用已知相对位姿检验场地标定。一次协同任务可重算队形误差、阶段时差以及数据有效区间。 |

取得第一份现场 SFYG 录包后冻结关节映射、频率预算和诊断阈值。
