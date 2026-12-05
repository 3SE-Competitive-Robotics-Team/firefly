---
name: calibrate-camera
description: 准备 Firefly 双目标定用的棋盘格录制，或从已有 RRD 求左右相机的内参、畸变和相对位姿时使用。
---

# Firefly 双目标定

**录制。** 使用横向 10 格、纵向 7 格的棋盘（9×6 个内角点）。实测格长应为 25 mm，格长决定双目基线的尺度。固定相机，改变棋盘的距离、倾角和画面位置，每次停稳，让两眼同时看清整块棋盘。

**输入。** 选一个已封口的 Mimir `.rrd` 文件。`/cameras/stereo/image` 须为 640×240 的 8 位灰度图，左半幅是左眼，右半幅是右眼，每眼 320×240。

**运行。** 在仓库根目录执行，路径换成实际录制文件。首次使用时按[开发指南](../../../docs/development.md#%E6%9E%84%E5%BB%BA)同步依赖。

```bash
cargo xtask calibrate-camera logs/runs/log_0001/rrd/000001.rrd
```

成功后，`configs/camera/stereo.json` 包含两眼的内参、畸变和相对位姿。用实测镜头间距核对基线长度。
