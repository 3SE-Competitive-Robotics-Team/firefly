# 开发指南

以下构建、仿真和部署命令都在 Mac 的仓库根目录执行。标有 Orange Pi 的命令在板上执行。

## 构建

```bash
git submodule update --init
uv sync --locked --all-packages --extra test
cargo xtask release
```

Orange Pi 程序用 Apple `container` 构建。只需生成板端二进制时运行以下命令。部署命令也会执行这一步。

```bash
container system start
cargo xtask release --target board
```

Matrix BMI270 固件使用单独的 `linux/amd64` 镜像。容器构建说明给出了镜像、可刷写 HEX 的位置和协议测试入口。[Matrix 固件构建](https://github.com/3SE-Competitive-Robotics-Team/firefly/blob/main/apps/third-party/README.md#%E7%BC%96%E8%AF%91-matrix-bmi270-%E5%9B%BA%E4%BB%B6)

## 运行

在实际运行仿真的 Mac 上解锁本地控制台，再执行 `cargo xtask sil` 或 `cargo xtask hil`。两条命令在创建归档、启动进程或检查 HIL USB 之前读取该 Mac 的 IORegistry。控制台锁屏时本次运行跳过。没有本地 GUI 会话或无法确定锁屏状态时，命令报告原因并退出。格式检查、Clippy、构建和无图形单元测试可在锁屏时运行。

### Mac 软件在环（SIL）

准备 GPU 图形会话、[场地资产](https://github.com/3SE-Competitive-Robotics-Team/firefly/blob/main/packages/firefly-cad/README.md)和任务所需模型。从一次悬停任务开始。

```bash
cargo xtask sil configs/mission/hover.toml
```

SIL 从 `configs/processes-sil.toml` 读取感知进程清单。landing 始终参与 Pad 起降。RootSLAM 和 depth 在感知初始化阶段启动。任务文件用 `pad_hold = [0.0, 0.0, 1.0]` 设置悬停点，单位为米。返场时，规划器先飞到 `return_offset` 和 `altitude` 指定的位置，再到 H 中心上方的 `pad_hold[2]` 高度交给 landing。

可在同一次调用中依次验收多个计划，例如 `cargo xtask sil configs/mission/square.toml configs/mission/cuboid.toml`。各架次在感知初始化阶段建立自己的 odom 坐标系。每次落稳上锁后，任务服务等到一条晚于上架结束时刻的 DISARMED 回报，再接受下一项任务。若已有飞行进程占用 IPC，用 `cargo xtask processes .` 查看 PID。

`configs/mission/` 存放任务计划。棒棒糖形水平圈使用 `circle.toml`，绕机体前后轴的竖圈使用 `vertical-circle.toml`，平面和三维李萨如分别使用 `lissajous.toml` 和 `lissajous-3d.toml`。三维李萨如的最高航点是 3.2 m，复现该 HIL 任务时，板端规划器使用试飞时的 3.7 m 高度上界。

### USB 硬件在环（HIL）

Mac 运行 MuJoCo、render、模拟飞控和 Mimir。Orange Pi 运行任务和在线算法。Mac 与 Orange Pi 之间的 USB 连接传输仿真测量、杆量和遥测。Mac 枚举到 USB 接口后，等待板端第一帧遥测，再开始下发仿真测量。首帧等待上限为 20 秒。[部署分工](architecture.md#%E9%83%A8%E7%BD%B2%E4%B8%8E%E9%AA%8C%E8%AF%81%E8%BE%B9%E7%95%8C)

```bash
cargo xtask deploy-hil
cargo xtask hil configs/mission/square.toml
```

#### 离线回放历史 TAKEOFF 观测

选取已封口归档和采集时钟上的起止秒数。窗口可以跨多趟任务。导出器复制下视原图，配对各帧之前的传感器样本，并提取截至窗口结束的任务 home、阶段事件。回放按开机、任务 ID、估计会话归属观测。单架次与多架次回放都读取导出器生成的 `frames.json`。

```bash
uv run python scripts/export_takeoff_replay.py logs/runs/log_0161 1.3 7 logs/algorithm-perf/pad-launch-1
cargo run --release -p landing -- --takeoff-replay logs/algorithm-perf/pad-launch-1/frames.json
```

同一个目录可复制到 Orange Pi，用板端 `landing --takeoff-replay <目录>/frames.json` 回放。每行 JSON 输出一帧的时间、H 坪坐标系下的机体位置（米）、状态和首次接管候选的坐标变换。坐标原点是停机坪中心处的触地机体原点，竖直轴向上，水平朝向取自归档中的飞控姿态。H 高度使用已标定的 H 尺寸、相机内外参和飞控姿态。归档中的该姿态约 10 Hz，适于评估平缓直升。

历史回放窗口需要阶段开始后收到新鲜的 FC `TAKEOFF` 回报，年龄至多 0.25 秒。此后 `TAKEOFF` 和 `HOLD` 均可维持窗口。连续三帧确认 H。H 高度进入 0.9～1.1 米、VIO 后验年龄在 150 ms 内、至少 8 个双目匹配和 6 个地标、估计速度至多 0.25 m/s 时开始比较。窗口开始时固定 VIO 到局部水平系的变换和 H 在 VIO 系中的位姿。连续 0.5 秒内，位置差须在 6 cm 内，完整三维旋转差须在 5° 内，按 H 的半周对称性比较。纯视觉法向与独立重力夹角超过 25° 时暂停交接。JSON 给出原始视觉和重力辅助的机体 ← H 变换。平移以米计，旋转为 xyzw 四元数。

任务回放从归档中的起飞阶段事件计时。1.5 秒内未确认 H、跟踪后超过 0.25 秒没有连续有效观测，或 6 秒内未形成接管候选，进入相应的中止状态。导航、精降、恢复和取消关闭窗口，下一项任务重新确认。即使图像断流，回放也会在截止时刻输出一次 `kind=timeout`。

在线起飞先用 FC `TAKEOFF` 爬升到 25 cm。FC 进入 HOLD 且 H 稳定后，任务进入 `pad_takeoff`，由 landing 给出 TRACK 参考。历史回放仍以 `TAKEOFF` 回报开启候选窗口，因此仅用于离线检查历史观测及 H 几何。在线起飞和交接过程可在任务归档中回放。[Pad 飞行状态机](https://github.com/3SE-Competitive-Robotics-Team/firefly/blob/main/plan/pad-flight-state-machine.md)

#### USB 看门狗

板端部署会安装并启用 `firefly-usb-watchdog.service`。开机时，原厂 `adbd.service` 准备 ADB 和 FunctionFS。随后 systemd 停止原厂的 UDC 轮询脚本，在 CPU 0 上启动一个 `hil-gadget watchdog`。用 `systemctl status firefly-usb-watchdog` 查看服务，用 `journalctl -b -t firefly-hil-gadget` 查看切换和重绑记录。

看门狗每 5 秒尝试取得 USB 切换锁。锁忙时等下一轮。持锁时按以下规则操作。

| 板端状态 | 看门狗动作 |
| -- | -- |
| HIL 已配置 | 板端持续收到主机数据时，每 500 ms 向 `/run/firefly-hil-heartbeat.sock` 非阻塞发送一个心跳。独立看门狗合并本轮收到的心跳，使用单调时钟计时。进入 HIL、重启看门狗或观察到新心跳后有 60 秒宽限。心跳停滞后结束仿真并恢复实机进程清单和 ADB。 |
| 本次开机的显式切换中断 | 取得锁后观察 60 秒，仍有未完成标记就执行同一恢复流程。 |
| 唯一配置仅链接 `ffs.adb`，`ep1` 和 `ep2` 就绪，`UDC` 明确为空，唯一控制器报告 `not attached` 或 `configured` | 将控制器名称写入 `UDC`，回读确认。A733 在解绑后可能保留上次的 `configured` 链路状态。飞行进程和 `adbd` 持续运行。 |
| ADB 仍绑定、USB 挂起、配置混合、读取失败或端点未就绪 | 保持现状。ADB 可以长期空闲。 |

USB 切换先确认旧服务已停止，再装载完整的仿真 HIL 清单，并在 `/run` 登记本次 HIL 会话。看门狗在切换锁内用同一会话请求结束仿真。只有启动时已读到该会话、当前仍使用出厂 HIL 清单的 daemon 才接收该请求。Mac 消失后，板端可以将仿真任务记为中断并退出，无需等待 Mac 的 FC 回报。

恢复时每次等待 systemctl 客户端最多 20 秒。普通任务的停机保护仍由 daemon 和 systemd 执行。如果无法确认服务已经停止，看门狗报告错误并释放切换锁，等下一轮。成功停止后才恢复清单、重建并绑定 ADB，再启动正常服务。桌面 SIL 的清理期限属于该次启动器创建的本地仿真进程。

SIL 和 HIL 收尾时向标准输出写入运行摘要。`commands_completed` 表示所有任务命令均等到完成回执，`cleanup_errors` 列出收尾错误，`recording` 指向本次运行目录。任务命令和收尾均成功时退出码为 0。[运行归档与回放](mimir.md#%E5%BD%95%E5%88%B6%E4%B8%8E%E8%AF%BB%E5%8F%96)

### 板上任务服务

用 `ffctl mission status` 查看能否提交任务。任务服务需要最新的机体参数、已上锁的飞控和下视图像。下视帧的接收时间距现在须在 150 ms 内，采集时间与飞控时间之差也须在 150 ms 内。相机启动期间，`waiting` 显示 `waiting for fresh down-camera frames`。带航点的任务还需要规划器心跳。

用 `adb devices` 核对 Orange Pi 的设备号。在仓库的 `models/` 下备齐精降的 `h-marker.nb`、`viplite.json` 和板端双目深度模型 `zipdepth/metric-center-fine4-640x240.nb`。部署会停止服务，更新 `/opt/firefly` 的程序、配置和模型，再启动服务。[打包文件清单](https://github.com/3SE-Competitive-Robotics-Team/firefly/blob/main/xtask/src/deploy.rs) · [板端模型准备](#%E6%9D%BF%E7%AB%AF%E6%A8%A1%E5%9E%8B)

先确认机体已上锁，再停止或更新任务服务。Pad 任务仍在空中时，正常停止会等待飞控持续确认上锁。期间可用 `systemctl status firefly-daemon` 查看停机状态。

```bash
container system start
cargo xtask deploy --device firefly-0001
adb -s firefly-0001 shell
```

在 Orange Pi 上运行 `ffctl process status` 检查 `pilot` 和 `firefly-rootslam`，用 `ffctl mission status` 查询任务服务。HIL 提供任务所需的机体参数和飞控状态反馈。用 `ffctl mission submit inspection-001 configs/mission/square.toml` 提交计划，再用 `ffctl mission status inspection-001` 查询回执。相同 ID 和计划可重试。飞行中用 `ffctl mission return inspection-001` 请求返航，用 `ffctl mission cancel inspection-001` 取消任务并执行 pad 收尾。[任务阶段和回执](architecture.md#%E7%B3%BB%E7%BB%9F%E8%BF%90%E8%A1%8C%E6%9E%B6%E6%AC%A1%E5%92%8C%E4%BB%BB%E5%8A%A1)

进程启用项、命令和 CPU 亲和性以[实机清单](https://github.com/3SE-Competitive-Robotics-Team/firefly/blob/main/configs/processes.toml)和 [HIL 清单](https://github.com/3SE-Competitive-Robotics-Team/firefly/blob/main/configs/processes-hil.toml)为准。装好相机后用 `ffctl process enable camera` 启用。板端需要 RRD 时手动启动 `firefly-mimir.service`，HIL 由 Mac 录制。

每份计划最多 16 个航点，起飞和返航高度为 0.5–2 米。航点水平半径最多 10 米，首点距起飞点的水平距离至少 1 米。每段三维距离为 0.5–10 米，航点高度为 0.5–3.3 米。停留时间大于 0 秒且不超过 600 秒，返航平面偏移不超过 0.3 米。[计划校验](https://github.com/3SE-Competitive-Robotics-Team/firefly/blob/main/crates/firefly-mission/src/lib.rs)

### 验证 Matrix IMU

这项检查只需 Matrix 和 Orange Pi。拆桨并让飞控保持上锁，Matrix 的 USB 数据口接 Orange Pi 的 Host 口，Mac 通过另一根 USB 线连 Orange Pi。在板上执行：

1. 运行 `ls -l /dev/serial/by-id/`，将实际设备路径与 `/opt/firefly/configs/pilot.toml` 的 `device` 对照。
2. 在空闲台架上用 `ffctl process stop pilot` 停止采集。用 `ffctl process restart firefly-rootslam` 开始一轮独立计数，再用 `ffctl process start pilot` 建立会话。
3. 查看本次开机运行目录的 `text/pilot.*.log` 和 `text/firefly-rootslam.*.log`。等本轮出现 `Matrix USB session ready` 和 `gravity initialized`，让板子静置至少 120 秒。
4. 停止 pilot，再重启 RootSLAM。查看刚退出实例的 `IMU accepted=` 汇总和 pilot 的 `stick frames sent`。核对整个窗口只有一次会话，按样本数和实际采集时长估算频率。纯接收测试应有 0 帧杆量。用 `ffctl process start pilot` 恢复采集。[运行目录](mimir.md) · [本批次台架实测](hw/spec.md#%E9%A3%9E%E6%8E%A7%E7%94%B5%E8%B0%83%E6%9D%BF)

要用 Mac 上的 Betaflight Configurator，先停止 pilot 并等一秒多，再把 Matrix 的 USB 数据线接到 Mac。配置完成后接回 Orange Pi 并启动 pilot。[USB 会话状态图](architecture.md#matrix-usb-%E4%BC%9A%E8%AF%9D)

## 板端模型

### A733 精降模型

`scripts/export_landing_viplite.py` 从现有 FP32 ONNX 拆出检测框和置信度两个输出，让两者分别量化。使用 `se3_yolo` 的导出环境和训练时的标定集准备工作目录，然后在全志的 x86 Linux ACUITY 镜像 `ubuntu-npu:v2.0.10.2` 内编译。下例中的 `/work` 是该工作目录在容器内的挂载位置。

```bash
python scripts/export_landing_viplite.py --dataset ../se3_yolo/datasets/h_marker --output target/npu-runtime/h-marker
cp scripts/compile_landing_viplite.py target/npu-runtime/h-marker/
# 在配有 ACUITY_PATH 和 VIV_SDK 的容器 shell 中运行
cd /work
python3 compile_landing_viplite.py
```

标定集的 `manifest.json` 用 `frames[].image` 指定图片路径，两个导出脚本都使用 `split` 为 `train` 的帧。VIPLite 准备阶段读取模型目录中的 `fp32.onnx` 和 `manifest.json`。

将工作目录 `bundle/` 下的 `h-marker.nb` 与 `viplite.json` 一起放入 `models/h-marker-yolo26n-cif/`。板端 `landing --image` 可用 352×288 图像验证 VIPLite 推理。桌面 `landing --simulation --image` 使用同一检测器的 ONNX 版本进行对照。

### ZipDepth 双目深度

模型随离线包分发。在仓库根目录解包 `zipdepth-metric-center-fine4-640x240.tar.gz`，再用仓库内的校验清单验证运行产物和重编输入。

```bash
tar -xzf /path/to/zipdepth-metric-center-fine4-640x240.tar.gz
shasum -a 256 -c docs/zipdepth-models.sha256
```

将混合精度 A733 模型放入 `models/zipdepth/metric-center-fine4-640x240.nb`。输入 `pair` 是一张 640×240 UINT8 灰度图，每行左目在前。左右目按物理位置命名。正视差 `d = x_left − x_right`，左图每个像素在右图的 `x_left − d` 处匹配。粗匹配和 4×4 图块细化都在左侧边界屏蔽越界候选。输出为左目 320×240 FP32 轴向米制深度。[ZipDepth 源权重](https://github.com/fabiotosi92/ZipDepth/tree/91f3fd21e131641f51e8d35736d1958350180e3a/checkpoints)

实机、HIL 和桌面 SIL 均运行 `depth`。实机与 HIL 使用 A733 NPU。相机发布经过极线校正的 `Firefly/CameraStereo` 样本。实机 USB 双目发布和深度选帧均以采集时钟零点为起点。每个 30 Hz 窗口发布第一张有效双目图。每个 15 Hz 窗口覆盖两个双目窗口，深度进程选取其中第一张收到的合格帧，将整帧复制到已绑定的 VIPLite 输入缓冲，释放 IPC 样本并刷新缓存后提交推理。主线程在推理期间继续接收通知，合并待处理请求。输出保留采集时间，距离在 (0, 5\] 米的像素写入 `Firefly/Depth`，其余写零。规划器收到发布通知后按深度时间插值位姿并融合，HIL 桥将同一深度图送回 Mimir。

桌面 SIL 使用 `models/zipdepth/metric-center-fine4-640x240.onnx`。ONNX Runtime 接收 `pair` 为 `uint8[1,1,240,640]`，输出 `metres` 为 `float32[1,1,240,320]`。SIL 和板端共用选帧和深度发布逻辑。

在 `ubuntu-npu:v2.0.10.2` 的 amd64 容器中，用平面输入 ONNX 和冻结的 ACUITY 混合精度图重建两份模型。冻结目录包含 `graph.quantize.json`、`graph.data`、`graph.quantize`、`in.yml` 和 `out.yml`。脚本生成横拼输入、正视差搜索和对应的边界掩码，并输出源文件及产物的 SHA-256。

```bash
container run --rm --arch amd64 --memory 8G \
  --volume "$PWD:/work" --workdir /work \
  --env ACUITY_PATH=/root/acuity-toolkit-whl-6.30.22/bin \
  --env VIV_SDK=/root/Vivante_IDE/VivanteIDE5.11.0/cmdtools \
  ubuntu-npu:v2.0.10.2 python3 scripts/compile_zipdepth_packed.py \
  models/zipdepth/metric-center-fine4-320.onnx \
  models/zipdepth/planar-acuity models/zipdepth/packed-build
```

校验散列后，将 `packed-build` 中的两份 `metric-center-fine4-640x240` 模型安装到 `models/zipdepth/`。

## 测试

```bash
cargo fmt --all --check
cargo clippy --all-targets -- -D warnings
cargo test --all-targets
uv run --all-packages --extra test pytest -q -p no:cacheprovider
cargo test -p firefly-pubsub --test python_interop -- --ignored
```

用 `cargo test -p firefly-daemon depth_readiness` 检查 Depth 启动门禁。用例覆盖帧尺寸、重复和过期帧、连续时间窗，以及像素内容变化时的帧计数。

常规 pytest 收集单元测试。已有桌面 release 后，可运行 `uv run pytest tests/system/test_matrix_pilot.py -q`，用伪终端检查 USB 握手、心跳、有效杆量和过期杆量。系统验收按 `tests/system` 下的文件或用例名显式运行。
有场地资产和图形会话时，先退出其他仿真进程，再检查传感器启动和录制：

```bash
uv run --all-packages --extra test pytest tests/system/test_sensor_startup.py -q
```

以下系统测试需要 GPU 和量化模型，用于检查精降推理资源的回收和重新启用。

```bash
uv run --all-packages --extra test pytest tests/system/test_landing_lifecycle.py -q
```

以下 Rust 专项回归从仓库根下的固定位置读取外部数据。准备好对应输入后，用 `cargo test` 选择该用例并传 `-- --ignored`。

| 用例 | 输入及来源 |
| -- | -- |
| `frozen_original_tracks_match_setup_and_optimizer_stages` | `datasets/basalt-reference/mapper/` 内放同一批次的边缘化缓存 `cache/`、Basalt 的 `tumvi_512_config.json` 和 `tumvi_512_ds_calib.json`，以及用这三项输入运行上游 Mapper 对照程序 `--freeze` 得到的 `frozen.json`。 |
| `fixed_input_patch_intermediates` | `datasets/basalt-reference/optical_flow_patch_trace.json`，由 C++ 光流探针读取 TUM VI room1 双目数据和对应配置生成。Mapper 与光流探针源码见本仓库提交 `7ffdb4d` 的 `crates/firefly-basalt/tests/reference/{mapper,optical_flow_patch_trace}.cpp`。 |
| `frozen_single_precision_system_meets_unchanged_gradient_criterion` | `datasets/rootslam-reference/linear_system.json`，使用单精度 LSQR 求解失败时由 `linear_system_archive` 导出的原始矩阵和残差。 |

## 预览和构建文档站

从仓库根目录运行 `prek run markdown-format --all-files`，统一自有 Markdown 的列表、表格、代码块和段落间距。提交钩子会格式化暂存的文档，CI 用同一规则检查全仓。RootSLAM 站点入口只包含引入指令，格式化作用于它引用的 README。第三方原样引入的 `vendor/` 文件沿用上游格式。

安装 [uv](https://docs.astral.sh/uv/getting-started/installation/) 后，在干净检出中运行以下命令。uv 会按锁文件安装文档工具，Zensical 会在终端打印本地预览地址。修改 `docs/` 下的 Markdown 即可查看更新。

```bash
uv run --locked --only-group docs zensical serve
```

按 Ctrl+C 结束预览。运行与 CI 相同的严格构建，静态站点会写入 `site/`。

```bash
uv run --locked --only-group docs zensical build --clean --strict
```

新增页面时在 `zensical.toml` 的 `nav` 中登记。站内页面使用相对链接，RootSLAM 测评页在构建时读取 `apps/firefly/rootslam/README.md`，更新正文时编辑这份 README。源码链接使用 GitHub 文件地址。文档 PR 会自动构建，合入 `main` 后发布到 GitHub Pages。首次发布时，在仓库 **Settings → Pages → Source** 选择 **GitHub Actions**。

## 错误处理

Rust 应用和跨 crate 的业务接口用 `firefly_error::Result<T>` 传播失败。实现 `Read`、`Write`、Serde 或设备库接口时，遵循该接口的错误类型。在了解操作含义的一层将外部错误转为 `firefly_error::Error`。[共享错误 API](https://github.com/3SE-Competitive-Robotics-Team/firefly/tree/main/crates/firefly-error/src)

1. 用 `ErrorKind` 表示失败原因。例如，配置值无效用 `InvalidArgument`，输入数据损坏用 `InvalidData`，操作中断用 `Interrupted`。调用方根据错误分类、操作是否可安全重复以及剩余时间，决定是否重试和何时停止。
2. 在知道路径、设备名或话题名的地方补充上下文。文件操作可写成 `File::open(path).at_path("open recording", path)?`，需要引入 `firefly_error::IoResultExt`。其他外部错误用 `Error::caused_by(kind, message, source)` 保留原始错误。传递已有的 Firefly 错误时直接用 `?`，或用 `with_context` 补充信息。
3. 用线程的返回值或通道传递错误。线程退出后，由所有者收回线程并完成清理。需要多个读者查看同一次失败时，可克隆 `Error`。产生错误的一侧测试分类、原始原因和关键上下文，执行重试的一侧测试重试条件和停止条件。
4. 在进程入口调用 `firefly_error::report("应用名", result)`。成功返回 0，运行失败把诊断写入 stderr 并返回 1。已经接入进程日志的入口可用 `report_with` 写日志，并在退出前排空队列。命令行解析器负责用法错误。Python 仿真保留原生异常，在 CLI 入口报告运行失败。

调用方读取任务回执或运行摘要 时，沿用已发布的字段和退出码。只在生成协议响应、运行摘要或日志时将错误转成文本。对协议的回归测试应从实际命令读取 stdout、stderr 和退出码。

## Rust 命令行

`camera`、`motor`、`traj`、`mimir`、`landing`、`localization` 和 `hil` 的配置文件位于安装目录的 `configs/<进程名>.toml`。`ffctl process supervise` 读取当前生效的 `configs/processes.toml`。切换到 HIL 时，板端 gadget 将 HIL 清单安装到这个路径。

所有 Rust 应用、`xtask`、示例和自定义基准程序都用 `usage-rs` 解析命令行参数。在所属 crate 的 `[dependencies]` 中写入 `usage-rs.workspace = true`。如果只有示例或基准程序需要解析参数，将这行放在 `[dev-dependencies]`。

在参数结构体上派生 `usage_rs::Cli`，有子命令时在枚举上派生 `usage_rs::Subcommands`。在 `main` 中先调用 `Arguments::parse()`，再读取配置、连接 IPC 或打开设备。这样用户运行 `--help` 时就能直接看到用法。文件路径用 `PathBuf`，默认配置路径用 `firefly_config::paths::config` 取得。可参考[最小示例](https://github.com/3SE-Competitive-Robotics-Team/firefly/blob/main/crates/firefly-config/examples/minimal.rs)和 [xtask 的子命令](https://github.com/3SE-Competitive-Robotics-Team/firefly/blob/main/xtask/src/main.rs)。

修改 CLI 后，运行对应命令的 `--help` 核对用法，用 `__usage_spec__` 查看参数声明。测试中调用 `parse_from`，检查必填参数、互斥选项和每个选项接受几个值。声明语法见 [usage-rs 参数指南](https://usage.jdx.dev/rust/args-and-flags)。
