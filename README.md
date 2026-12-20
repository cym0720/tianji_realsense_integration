# RealSense integration: camera capture

The camera module acquires frames independently at the configured SDK stream FPS (`free_run`). It is not per-frame software triggering, external triggering, or hardware synchronization. The project uses software-configured fixed target frame rates and does not implement hardware triggering. Camera commands do not connect to or move the robot.

## Setup

```bash
.venv/bin/pip install -e '.[test]'
.venv/bin/python tools/inspect_devices.py
cp configs/cameras/cameras.example.yaml configs/cameras/cameras.local.yaml
# Fill in the three unique, quoted device serials in devices.
.venv/bin/python tools/capture.py configs/cameras/cameras.local.yaml --duration 30
.venv/bin/pytest
```

The default profile `color` enables color only, using D435i as the reference. Select `--profile preview_usb2`, `depth_usb2`, `rgbd_usb2`, or `rgbd_aligned_usb2` on capture/preview commands; each profile is in the same YAML file. This is a software observation anchor, not a hardware trigger. The driver requests RGB8 and the configured FPS; supported profiles and actual FPS must be checked on each camera. Start with one camera or reduced profiles if USB bandwidth is insufficient. Each device has a bounded 15-frame cache; oldest frames are overwritten.

`CameraManager.latest_frame(name)` returns a read-only RGB frame. `latest_frameset()` attempts a match using host monotonic **reception** times, rejects stale frames and excessive skew, and may return `None`. Calling it repeatedly can return the same reference frame; consumers can deduplicate on `(generation, number)`. SDK device timestamps and domains are preserved but are not treated as comparable clocks. Reception skew is not exposure skew and does not establish synchronization accuracy. Frames are copied from SDK memory for safe lifetime.

Sampling uses independent capture threads. A frame wait timeout increments the timeout counter, marks the stream stalled, and continues waiting; other SDK read failures mark the camera offline, clear its cache, and stop its worker. Automatic reconnect is not yet implemented. Stop and restart the manager after resolving the failure. On startup a missing device fails the whole group and closes already opened cameras. Where supported, the RealSense inter-camera sync option is set to 0. Legacy `trigger: free_run` configuration remains accepted.

Native depth capture and RGB-D software matching are optional; see [深度图与 RGB-D API](docs/深度图与RGBD接口.md). Open-RAIL / hiRobot adapters, ROS 2/Foxglove integration, and IMU are not implemented. The Tianji Python driver has been exercised on the physical robot with small single-joint movements, and a separate C++ test has exercised dual-arm drag; these short tests do not validate full operating or safety behavior. See [天机驱动说明](docs/天机驱动说明.md). WSL may expose USB devices without a functional UVC driver: `lsusb` alone is not proof that librealsense can stream.

## Discover and create the local configuration

After all three cameras are visible to the SDK, run:

```bash
.venv/bin/python tools/configure_cameras.py --fps 30
```

This creates `configs/cameras/cameras.local.yaml` exactly once and never overwrites an existing file. It requires exactly one D435i, two D405 and three unique SDK serial numbers. D405 A/B are sorted by serial only: identify their physical placement before connecting them to robot roles. Requested width, height and FPS are not validated against the hardware until capture starts.

## 中文设计与使用文档

- [整机方案与固定帧率采集](docs/整机方案与固定帧率采集.md)
- [相机模块说明](docs/相机模块说明.md)

- [深度图与 RGB-D API](docs/深度图与RGBD接口.md)

## 天机下位机自检与拖拽状态

先前的天机下位机 Upstart 自检任务已注销；历史日志保留在 `/mnt/cym-tianji/logs/selfcheck.log`，当前没有部署开机自检或拖拽服务。C++ 示例默认执行只读自检；原 `--prepare` 模式切换入口已禁用，待按钮触发及控制权交接方案确认。旧版 C++ 测试曾在现场验证双臂末端按钮拖拽。有关代码、日志、控制器环境及限制，见 [下位机 C++ 示例](examples/tianji_autostart/README.md) 和 [天机驱动说明](docs/天机驱动说明.md)。

- [天机控制器状态帧协议与被动监听实验](docs/天机控制器状态帧协议.md)

- [大寰夹爪驱动和接口](docs/大寰夹爪驱动.md)

2026-12-18：已部署 `cym-tianji-observer` 下位机被动按钮观测服务（只观测，不占 SDK 控制连接、不自动拖拽），实际开机重启和控制权交接尚未验证。天机 Python 驱动已完成双臂各七关节 2° 单轴往返短测；大寰夹爪的具体型号和接线仍待确认。

2026-12-20：两步实机联调完成——双夹爪小幅开合验证通过，三路 RGB + 双臂关节位置速度 + 双夹爪状态联合采样通过；`check_observation.py --controller-events` 三相机实时跨机事件对齐复测通过（10 组观测全部匹配控制器帧事件）。对照实验确认 `color` 模式三路 640×480/30 超 USB 2.1 带宽，三相机必须用 `preview_usb2`。反复开关流约 10–25 次后相机固件会 STALL UVC 协商导致 EIO 卡死且不自愈；新增 `tools/recover_cameras.py` 一键诊断恢复，`sync.usb_recovery: true` 可让 manager 启动时自动恢复，根因与细节见[相机模块说明](docs/相机模块说明.md)。

2026-12-20（v1）：新增 `Rig` 门面（`src/robot_integration/rig.py` + `tools/rig.py`）——一个对象编排天机连接、双夹爪与可选相机，提供 gdk 风格读取（`get_joint_states/get_end_state/get_whole_body_status/get_observation`）和基础控制（`move` 爪先臂后、`stop` 软急停、`initialize_grippers`）；生命周期带回滚、幂等 close 与 GC 泄漏警告。真机验收全部通过：connect→close 3 轮、`kill -9` 崩溃重连、`stop`、双爪往返、单臂 ±2° 往返、组合 `move(双臂+双爪)` 一次调用同时下发。版本划分见[版本规划](docs/版本规划.md)。
