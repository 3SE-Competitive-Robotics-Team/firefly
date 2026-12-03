# Firefly 系统架构

## 部署与验证边界

| 环境 | IMU 和相机从哪里来 | 谁产生杆量，谁驱动电机 |
|---|---|---|
| 实机 | Orange Pi 的 `pilot` 从 Matrix USB 接收 BMI270 样本并发布 `Firefly/Imu`。Linux `camera` 按装配启用。 | 板上发布者向 `Firefly/Sticks` 写四通道杆量。`pilot` 下发给 Matrix，由 Betaflight 自稳、混控并输出 DShot。 |
| Mac 软件在环（SIL） | MuJoCo 生成 IMU 和机体状态，`render` 生成双目和下视图像。Mac `fc` 用仿真 IMU 估计姿态，以 100 Hz 发布 `Firefly/FcAttitude`。 | `pilot --simulation` 将任务参考转换成杆量。Mac `fc` 用杆量和仿真 IMU 计算四电机推力，MuJoCo 推进动力学。 |
| USB 硬件在环（HIL） | Mac 通过 USB 桥把 IMU、图像和 `Firefly/FcAttitude` 发给 Orange Pi 的 `camera --hil`，由它发布到板端 IPC。 | 任务、感知、规划和仿真 pilot 在 Orange Pi 运行。`motor --hil` 回传杆量，Mac `fc` 解算推力。宿主机 Mimir 同时录制板端遥测与仿真真值。 |

实机已在台架上验证 Matrix → pilot → RootSLAM 的 IMU 链路。固件还以 5 Hz 回传飞控诊断快照，pilot 通过 `Firefly/VizScalars` 发布给 Mimir。daemon 受理实机任务所需的机体参数与任务状态反馈仍待接入。SIL 和 HIL 提供这两项反馈。[台架结果](hw/spec.md#飞控电调板) · [板端进程](https://github.com/3SE-Competitive-Robotics-Team/firefly/blob/main/configs/processes.toml) · [HIL 进程](https://github.com/3SE-Competitive-Robotics-Team/firefly/blob/main/configs/processes-hil.toml)

## Matrix USB 会话

Orange Pi 的 `pilot` 独占 Matrix 的 USB 数据口。MSPv2 用于请求切换，收到 ACK 后，双方通过同一端口收发 `firefly_serial_protocol` 帧。

```mermaid
stateDiagram-v2
    state "Betaflight 配置模式" as Config
    state "Firefly 收发 IMU、诊断和杆量" as Firefly
    [*] --> Config
    Config --> Firefly : 飞控已上锁，pilot 请求切换并收到 ACK
    Firefly --> Config : 上行静默一秒
    Firefly --> Config : 重新插入 USB 或飞控重启
```

pilot 用 800 Hz 的 `FI` 帧建立 Orange Pi 单调时钟锚点，发布加速度（m/s²）和角速度（rad/s）。100 Hz 的 `FA` 姿态帧复用该锚点映射捕获时间，发布到 `Firefly/FcAttitude`。实机杆量发布者按横滚、俯仰、偏航、油门填写四个通道，`state_time` 使用 Orange Pi 单调时钟的秒数。

单独读取 IMU 时，pilot 每 250 ms 发送一次心跳。杆量有独立的 100 ms 超时，只有新的有效控制帧能续期。实体遥控器负责解锁并授权接管。ANGLE 模式下，横滚和俯仰给定倾角，偏航给定转速，油门给定推力。[帧格式和控制条件](https://github.com/3SE-Competitive-Robotics-Team/betaflight/blob/46710e33d2ae8eb3ee45f19f94c4ebf1f08a179f/docs/firefly_serial_protocol.md#usb-connection)

## SIL 与 HIL 的任务数据流

操作员用 `ffctl mission` 提交计划、查询回执或取消任务。SIL 的任务进程运行在 Mac，HIL 的任务进程运行在 Orange Pi。两种环境都由 Mac 的 `fc` 驱动 MuJoCo。图中话题省略了 `Firefly/` 前缀。实机的杆量和遥控器解锁路径见上文的 Matrix USB 会话。[IPC 话题目录](observability.md#ipc-topic-catalog)

### 解锁与 Pad 控制

```mermaid
flowchart LR
    camera[下视相机] -->|CameraDown| landing[landing]
    fc[Mac fc] -->|FcAttitude| landing
    fc -->|FcAttitude| pilot[pilot --simulation]
    daemon[firefly-daemon] -->|LandingCommand 和 LANDING 租约| landing
    daemon -->|LANDING 租约和 Command| pilot
    landing -->|LandingStatus| daemon
    landing -->|PadReference| daemon
    landing -->|PadOdometry| daemon
    landing -->|PadOdometry 和 PadReference| pilot
    pilot -->|FcStatus| daemon
    pilot -->|FcStatus| landing
    pilot -->|Sticks| fc
    fc -->|Control| sim[MuJoCo]
```

daemon 在解锁前启动 RootSLAM 和下视测量。有航点时，planner 和 traj 随本架次的 VIO 一起重启，局部地图和轨迹属于同一架次。daemon 按顺序执行各架次的进程启停请求，先完成上一架的停止请求，再启动下一架的感知进程。下视持续出帧、本架次的起飞里程计可用且飞控报告可解锁后，Pilot 使用里程计控制初始爬升。机体在低位悬停且 H 观测稳定后，landing 取得 Pad 租约。

### 感知初始化与航点控制

```mermaid
flowchart LR
    imu[IMU] --> vio[RootSLAM]
    camera[camera / render] -->|双目| vio
    camera -->|同步双目| depth[depth]
    vio -->|Odometry| planner[planner]
    vio -->|Attitude 和 Odometry| daemon[firefly-daemon]
    depth -->|Depth| daemon
    depth -->|Depth| planner
    daemon -->|Goal 和 PadAlignment| planner
    planner -->|PlannerStatus| daemon
    planner -->|轨迹和心跳| traj[traj]
    vio -->|采样时钟| traj
    traj -->|Reference| daemon
    traj -->|Reference| pilot[pilot --simulation]
    vio -->|VIO 位置反馈| pilot
    daemon -->|Command| pilot
    pilot -->|FcStatus| daemon
```

### 坐标、时间与地图所有权

| 数据 | 使用约定 |
|---|---|
| `odom` | 本次 VIO 初始化建立的连续局部坐标。每一架次重新记录起飞点，任务偏移沿同一组轴相加。规划器、精降和 FC 使用局部反馈。 |
| pilot 控制姿态 | `Firefly/FcAttitude` 给出机体到飞控本地水平系的旋转。建立位置反馈时，pilot 用近同时的里程计和飞控航向锁存水平换基；控制姿态继续按飞控样本更新。VIO 后验时效和会话用于检查位置反馈，角速率取最新的 `Firefly/Imu`。 |
| 相机与机体 | 相机 ID 统一使用光学轴（右、下、前），机体轴为前、左、上。默认外参由 `firefly_base::rig::body_from_optical` 提供，Bevy 在相机挂载处转换渲染轴。在线深度沿左目光轴计米，离线渲染深度以独立深度机位为原点。建图和精降按采集时间配对机体位姿，再应用各自的相机外参。 |
| `map` 与 `world` | `Navigation` 携带地图对里程计的对齐。可选外部定位用 `PoseObservation` 与局部里程计更新对齐。启用时由 localization 独占导航和校正里程计发布。`world` 是模拟器真值系，评分器以首架次起飞锚点建立固定对齐。 |
| 测量时间与运行时间 | 图像配对、位姿插值、轨迹采样使用测量时间，RRD 以 `sim_time` 保存。新鲜度、看门狗和耗时采用进程单调时钟。RRD 的 `wall_time` 保存墙钟时间。 |

RootSLAM 的可选稀疏地标地图服务于定位。planner 的局部占据图服务于碰撞查询，由深度帧和同一发布端的里程计生成。已登记的场地以独立固定层参与碰撞查询。里程计发布端变化时，接收器停止提供状态与插值历史。USB HIL 关闭 RootSLAM 的稀疏建图和回环，同时运行 planner 的深度建图。[地图管理](map-management.md) · [在线估计配置](rootslam.md#online-operation-and-validation) · [外部定位](https://github.com/3SE-Competitive-Robotics-Team/firefly/blob/main/apps/firefly/localization/src/main.rs) · [HIL 进程清单](https://github.com/3SE-Competitive-Robotics-Team/firefly/blob/main/configs/processes-hil.toml) · [评分对齐](https://github.com/3SE-Competitive-Robotics-Team/firefly/blob/main/apps/firefly/firefly-verify/src/flight.rs)

RootSLAM 在静止窗口中估计重力方向，首帧航向确定 `odom` 的水平轴。精降用下视图像中的 H 标志、尺寸、相机标定和拍摄时的姿态求目标位置。planner 融合深度与里程计生成局部占据图，traj 在里程计的测量时间上采样已提交的轨迹。[在线估计](https://github.com/3SE-Competitive-Robotics-Team/firefly/blob/main/apps/firefly/rootslam/src/online.rs) · [精降跟踪](https://github.com/3SE-Competitive-Robotics-Team/firefly/blob/main/apps/firefly/landing/src/tracking.rs) · [深度融合](https://github.com/3SE-Competitive-Robotics-Team/firefly/blob/main/apps/firefly/planner/src/depth_mapping.rs)

## 系统运行、架次和任务

一次开机可以执行多项任务，每架次在解锁前启动新的 VIO 会话。每项计划用独立 ID 提交，daemon 在交接 A 记录本架次的 odom 起飞点。实测升高超过 0.15 米且飞控已进入飞行模式时分配架次号。地面取消仍有回执，架次号为空。VIO 会话在飞行中改变时，daemon 中断任务。

### 多任务触发与 H 起飞交接

任务调度由 daemon 单独持有。RootSLAM 提供初始爬升的位置反馈。landing 在低位接管后提供 Pad 参考。悬停点到位后，daemon 启动 depth。下表是 H 模式的接入契约。

| 触发场景 | 任务侧需求 | 定位侧动作 |
|---|---|---|
| 从 H 坪提交悬停或巡航 | 受理要求机体参数和新鲜的 FC 上锁回报 | 下视持续出帧、RootSLAM 就绪且 FC 允许解锁后，daemon 发送 ARM。landing 在低位悬停稳定后接管并锁存飞控航向。 |
| 客户端超时、重发相同 ID 和计划 | 返回原回执，包含当前进度；同 ID 改计划报冲突 | 沿用已记录的开始时间、已确认观测和中止结果。 |
| A 活动时提交 B，或 B 尝试取消 A 以外的 ID | 拒绝竞争提交，取消按 ID 定位。需要排队的客户端等 A 终态后再提交 B | A 保持控制权；迟到的 A 事件只属于 A。 |
| 上升、交接或飞行中取消 | 低位交接前由 FC 执行普通降落。交接后由 landing 引导降落。航点飞行阶段先返场。地面取消保留回执。 | landing 确认触地后由 daemon 请求上锁。任务保留取消结果。 |
| A 降落后立即或长停再提交 B | LAND 获确认且持续上锁 0.75 秒完成上一趟；B 重新检查地面条件 | 每架次在解锁前启动新的 VIO 会话。B 重新建立 home、H 确认计数、时间预算和坐标变换。 |
| 航点完成或请求返航 | 由本任务导航、接近与降落阶段消费对应观测 | 交接 B 把控制权交回 landing，并锁存当时的实际航向。 |

交接高度与任务目标高度分开。计划用 `pad_hold = [x, y, z]` 设置 Pad 悬停点。水平偏移范数至多 0.5 m，高度为 0.8～2.0 m。VIO 需要连续 1 s 健康。Depth 以 15 Hz 为标称输出。daemon 用格式正确的新帧数量和时序判断 Depth 就绪，要求新帧连续覆盖至少 1 s，最近 1 s 至少 10 帧。像素处理归下游深度消费者。航点任务在 VIO 健康计时期间准备交接。daemon 以时间差至多 50 ms 的 H 和 VIO 位姿确定固定的 `pad ← odom` 快照。daemon 按 H 图像的采集时刻匹配当前 VIO 会话的里程计历史。规划器用该快照绑定场地固定层，先按 Pad 悬停点和航向生成静止参考。两路感知就绪、当前测量配对且规划参考与 Pad 参考连续时才释放 Pad 控制权。飞控确认交接后才发布首个航点，航点坐标沿 odom 轴定义。

daemon 在两次交接中比较同一变换下的位置、速度和航向参考。交接 A 的 `FcStatus` 确认 Pilot 已用匹配代次的 odom 参考生成杆量。交接 B 确认 Pilot 选择了当前 Pad 指令。返场阶段先沿 odom 到计划返场点，再由 traj 进入 H 中心上方的接管高度。H 与映射后的 VIO 测高在接管前独立互校，差值须小于 20 cm。返场目标的高度偏移取九帧通过互校的配对测量的中位数，相邻帧间隔至多 0.3 秒。规划器报告到达且机体速度降至 0.12 m/s 以内时，再用九帧复核。偏移变化超过 5 cm 时更新高度目标，重新确认两路参考连续后交接。具体门限见 [Pad 飞行状态机](https://github.com/3SE-Competitive-Robotics-Team/firefly/blob/main/plan/pad-flight-state-machine.md)。

H 的观测契约为 `T_body_H`。平移单位为米，机体系为 FLU，四元数按 xyzw 排列。H 的 X 轴横跨两根竖划，Y 轴沿竖划，Z 轴朝坪面上方。重力辅助估高分别拟合原图轮廓的四个端点和外接矩形，采用通过重投影门限且误差最小的解。landing 用拍摄时刻的完整飞控姿态把 H 平移换算到水平坐标系。爬升期间的航向偏差以低位接管时的航向为基准。

在线接入时，landing 负责受控上升、定高、返场接近和触地判定；daemon 负责受理、取消、恢复、感知进程启停和落地回执。初始爬升使用 VIO 反馈。返场交接后，内环使用 Pad 反馈。低位 H 与同会话 VIO 测高一致时，飞控以普通降落完成相机盲区内的末段下降和触地确认。

### 板上服务与控制权

`firefly.service` 的主进程 `ffctl process supervise` 按进程清单启动设备和算法。独立的 `firefly-daemon.service` 监听 `/run/firefly/mission.sock`。systemd 在 daemon 停止响应时单独重启它。`ffctl mission status` 在传感器上线前也可查询。`ready` 表示已有机体参数和新鲜的 FC 上锁回报。带航点的计划还需要 planner 心跳。SIL 和 HIL 都由 daemon 通过 supervisor 按阶段启动和停止 RootSLAM 与 depth。[服务单元](https://github.com/3SE-Competitive-Robotics-Team/firefly/blob/main/configs/firefly-daemon.service) · [任务接口](https://github.com/3SE-Competitive-Robotics-Team/firefly/blob/main/crates/firefly-mission/src/lib.rs)

正常停止 Pad 任务服务时，daemon 发送 Abort，持续续租，等连续 0.75 s 的 DISARMED 回报后释放 Pad 控制权并退出。Abort 回报确认 landing 已暂停动作。Pad 停机等待期间，daemon 向 systemd 报告状态并定期发送 `EXTEND_TIMEOUT_USEC`。停止父服务时，systemd 先等待 daemon 退出，再停止提供反馈的 `firefly.service`。进程故障仍受 watchdog、管理器超时和租约到期约束。[服务停止时限](https://www.freedesktop.org/software/systemd/man/latest/systemd.service.html#TimeoutStopSec=) · [服务停止顺序](https://www.freedesktop.org/software/systemd/man/latest/systemd.unit.html#Before=)

USB HIL 的 IMU 和 FC 状态来自 Mac。切换到完整仿真清单之前，旧服务须已停止。切换程序在本次开机的 `/run` 登记 HIL 会话，daemon 在启动时读取身份。USB 看门狗判定主机失联后，只对该会话发出停止请求。daemon 验证启动身份和当前仿真清单，将未结束的仿真任务记为中断，然后退出。看门狗在服务停止后恢复实机清单和 ADB。[USB 看门狗](development.md#usb-看门狗)

回执保存在 `state/missions/<boot-id>/<mission-id>.json`。同一开机内重试相同 ID 和计划会得到已有回执。首次受理落盘后才发送 ARM，架次号落盘后才发布离地事件。daemon 重启时从持久回执恢复，未完成任务进入收尾。桌面 SIL 用独立安装目录区分同一次 Mac 开机内的不同场景。[任务实现](https://github.com/3SE-Competitive-Robotics-Team/firefly/blob/main/apps/firefly/firefly-daemon/src/flight.rs)

| 对外阶段 | daemon 推进条件 |
|---|---|
| `arm` | 启动 RootSLAM，发 Hold 指令预热下视测量。下视帧持续更新、起飞里程计有效且 FC 报告 `can_arm` 后请求解锁。 |
| `takeoff` | FC 按相对解锁点 40 cm 的目标爬升并进入 HOLD。高度误差小于 5 cm、两路估计速度都低于 0.15 m/s，且连续 350 ms 收到可见 H 和配对反馈后，daemon 允许 landing 接管。 |
| `pad_takeoff` | FC 从低位 HOLD 进入 TRACK。landing 引导爬升到 `pad_hold`。到位要求水平与垂直残差至多 5 cm，航向偏差至多 3°。起飞超时 8 秒、航向偏差超过 10° 持续 1 秒或 H 连续 1 秒不可见时转着陆。 |
| `sensing_init`、`sensing_timeout` | 在 pad 悬停点启动 depth，检查当前 RootSLAM 会话。交接时核对感知健康和参考连续性。每轮期限 30 秒，最多重试两次，深度未就绪时重启 depth。空中保持同一 VIO 会话，重试耗尽后返场降落。 |
| `flight` | 航点任务跟踪规划参考。请求跟踪或航点跟踪持续 100 秒超时后，任务记录失败航点并转返航。无航点任务保持悬停点，计满 `hover_seconds` 后返场。 |
| `waypoint_stop`、`dwell` | 航点停稳后确认 FC 进入 HOLD，再按计划停留。 |
| `hold` | 感知或规划异常时暂停任务。健康恢复后继续飞行。健康状态允许时可返场，无法继续时等待操作员。 |
| `return` | 航点完成、航点超时或操作员请求返航后，traj 跟踪计划返场点。返场点跟踪超时后进入 `needs_operator`。 |
| `pad_approach` | traj 引导机体到 H 上方。landing 预发参考，配对测高、参考连续和 H 可见窗口通过后取得租约。收到 Pilot 对当前指令的跟踪确认后才下降。H 连续 3 秒不可见时等待操作员。 |
| `pad_land` | landing 以有限速率下降，H 触地候选与 FC 当前指令的 `can_disarm` 同时通过后请求上锁。H 丢失时停止推进高度。Pilot 最多用 3.5 秒惯性推算保高，随后进入已有飞控降级。高于 0.3 m 且失标持续 1 秒时进入 `needs_operator`。 |
| `ground` | 以首份 DISARMED 飞控回报为起点。连续上锁回报覆盖 0.75 秒时记为完成。按飞控测量时间计时，漏报后重新计时，状态异常或遥测过期进入恢复。 |
| `recover`、`needs_operator` | Pad 故障时保留位置反馈并发送 Abort。恢复期核对新鲜的 Pad 测量和指令确认后可发出新的 Pad 降落指令。等人工处理时保持 Abort，收到连续上锁回报后结束中断任务。 |
| `complete`、`interrupted` | 持久回执分别记录正常完成和中断收尾。每项已受理任务均可按 ID 查询。 |

`acquire`、`navigate` 和 `land` 保留为历史回执的阶段名。

任务收尾以飞控回报记录触地后的阶段时间。下一架次在解锁前重新启动 RootSLAM，建立自己的 odom 坐标系。

SIL 的 `log_0064` 记录过贴地解锁超时。场景机体在 H 中心正上方启动，落稳后下视光心距标记平面约 2 cm。该距离下 CIF 相机在标记平面的视野约 35×28 mm，场地模型中的 H 约为 163×195 mm。贴地全标记测量超出当前相机视野。初始爬升使用双目里程计。

Pad 高度以标定的接触平面为零点。pilot 按 H 图像的曝光时刻从里程计历史中取同刻高度。需要插值时，两侧已初始化的样本间隔至多 50 ms。最新里程计与曝光时刻相差至多 150 ms。两种高度之差给出地面在里程计中的高度。返场目标沿用离坪航向。进入末段下降时，daemon 保持续租，直至飞控确认 LAND。pilot 随后在里程计坐标系中用最近一次配对结果更新地面高度，以当前高度和垂速衔接下降参考。

普通 LAND 缓降时，飞控连续 1 秒同时满足以下条件才自动上锁：相对地面高度至多 6 cm、垂速绝对值和水平速度分别至多 0.15 m/s、上一控制周期的集合推力低于触地门限、独立 IMU 新鲜且比力模长接近重力、角速度低。证据中断后重新计时。惯性推算首次满足接地减载和低推力条件时，用接触平面高度和零垂速修正一次垂向状态。随后的运动继续由 IMU 积分测量。

缓降仍在请求下降、速度和 IMU 均满足触地判据时，如果位置控制器自身请求的推力已降至悬停推力的 85% 以下，pilot 平滑减载。额外减载每秒最多减去半个悬停推力，到原有低推力门限为止。反弹、滑动、传感器失效或控制器重新需要悬停推力时，下一个控制周期恢复按位置控制器的请求输出。上锁前仍需验证连续的低推力和运动证据。

RootSLAM 随姿态预测发送本次后验中左右相机共同看到的既有地标数。至少 6 个且后验在 150 ms 内时，飞控使用 VIO 速度。飞控在同一段连续 IMU 积分中，用相隔 1 至 1.15 秒且各自有双目支持的两次 VIO 速度估计短时加速度偏差。偏差模长至多 0.15 m/s² 且校正仍新鲜时，距起飞平面 30 cm 以内的有效观测还可作为惯性推算起点。双目支持不足或视觉后验超过 150 ms 时，飞控从最近的有效起点最多用 5 秒独立 IMU 增量延续垂速和高度，供缓降控制与触地判断共同使用。在起点用两路机体姿态对齐坐标系，把经校正的速度增量按方向加回起点速度，保留刹停和反弹。失去同步、新鲜 IMU、里程计或有效起点时，停止使用惯性推算，暂停触地确认。

若降落面高于起飞点，普通降落可能持续等待触地。精降采用识别出的停机坪高度。收尾时，飞控进入 `ATTITUDE_FALLBACK` 或 45 秒内未确认上锁，回执进入 `needs_operator`，直至飞控持续报告上锁。

## 航点执行

规划器保留收到的任务目标。目标落入膨胀障碍区时，机体沿已规划路径在可达点停稳，任务继续等待。原目标恢复净距后规划器重新规划，到达原目标才报告完成。

停稳点等待规划完成、里程计进入 0.15 米且速度不超过 0.12 m/s，持续 0.5 秒后切入 HOLD。任务按飞控反馈的时间计算悬停时长。每段巡航以两端较低的高度减去 0.4 米作为规划下界，同时保留地图的地面约束。途经点和后继位置一起投递。planner 在实测位置进入途经点 0.35 米球内时切换到后继目标、更新该段下界并锁存 `passed`，任务在 TRACK 下继续。后继目标默认停稳。连续途经时任务用下一条带后继位置的命令接续。目标身份采用命令时间戳，任务按访问序号区分相同坐标。

`STOP` 的底层 Goal 可携带终点 yaw。任务文件的 Waypoint 只有三维偏移和到达方式。最终可达段把位置和航向放在同一时间轴上，traj 同时采样两条曲线。重规划延续既有航向的角度、角速度和角加速度。目标方向超出前视范围时也可先制停转向。心跳过期时 traj 执行已提交的制停尾段，在尾段结束后停止提供参考。[任务字段](https://github.com/3SE-Competitive-Robotics-Team/firefly/blob/main/crates/firefly-mission/src/lib.rs) · [Goal 契约](https://github.com/3SE-Competitive-Robotics-Team/firefly/blob/main/crates/firefly-pubsub/src/goal.rs) · [航向规划](https://github.com/3SE-Competitive-Robotics-Team/firefly/blob/main/crates/firefly-planner/src/motion.rs) · [采样与心跳](https://github.com/3SE-Competitive-Robotics-Team/firefly/blob/main/crates/firefly-planner/src/traj_server.rs)

### 从一次运行到验收结果

1. daemon 将请求和阶段写入任务回执，Mimir 把任务事件、机载状态和配置写入本次运行目录的 `rrd/` 分段。前者供服务恢复，后者供回放与验收。板端按开机身份归档，同一次桌面命令的子进程共享运行目录。
2. verify 按运行、任务和架次检查阶段顺序、会话与 FC 实测模式。SIL/HIL 再把 `odom` 目标变换到仿真 `world`，计算途经点距离与速度、返航误差及落地后的稳定性。
3. xtask 核对提交结果、进程退出、任务 ID 和评分器退出状态。Rerun 可沿同一测量时间查看图像、估计、轨迹与真值，定位哪一步产生了偏差。[录制契约](mimir.md) · [真值评分](https://github.com/3SE-Competitive-Robotics-Team/firefly/blob/main/apps/firefly/firefly-verify/src/flight.rs) · [运行入口](development.md#运行)
