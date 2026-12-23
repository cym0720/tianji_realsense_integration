# 深度图与 RGB-D 接口

## 采集模式

每台相机可独立选择 `enable_color` 与 `depth.enabled`：

| 模式 | `enable_color` | `depth.enabled` | 接口 |
|---|---:|---:|---|
| 彩色 | true | false（默认） | `CameraManager.latest_frame()` / `latest_frameset()` |
| 深度 | false | true | `DepthCameraAPI.latest_frame()` / `latest_frameset()` |
| 彩色 + 深度 | true | true | 分别调用上述接口，或调用 `RGBDCameraAPI.latest_frameset()` 获取配对结果 |

每个物理设备只由**一个 `CameraManager` 中的一个 SDK pipeline 打开一次**；各 API 是该 manager 上的轻量读取视图，不会独立启动、关闭或重复占用设备。不要为同一相机另外启动一个独立预览或采集进程。

配置统一放在 `configs/cameras/cameras.local.yaml`：设备序列号只写一次，通过 `--profile depth_usb2`、`rgbd_usb2` 或 `rgbd_aligned_usb2` 选择模式。模板为 `cameras.example.yaml`，默认 `color` 关闭深度；本地文件含序列号，不纳入版本控制。

每台相机的颜色和深度分辨率、帧率分别配置，流组合是否可用由 RealSense SDK 决定。以下为统一文件中深度独立采集的配置片段（适用于所有设备）：

```yaml
profiles:
  depth_usb2:
    defaults:
      width: 424      # 彩色流参数；此模式下关闭
      height: 240
      fps: 30
      enable_color: false
      depth: {enabled: true, width: 480, height: 270, fps: 15}
```

## 深度数据含义

`DepthFrame.image` 是只读、连续 `uint16` 数组，格式为 `z16`；默认采用设备原生深度分辨率。无效深度值为 0。每台相机的 `depth_scale_m` 都从该设备深度传感器取得；`frame.to_meters()` 返回独立的 `float32` 米制数组，0 保持 0。

不要把不同相机的原始深度数值直接视为毫米。现场测得 D435i 单位约为 0.001 米、两台 D405 约为 0.0001 米；以设备实际返回值为准。默认彩色与深度保持各自原生坐标和分辨率，不能直接用 RGB 像素坐标索引原生深度图。可选地设置 `depth.align_to_color: true`（要求同时开启 RGB 和深度），由 RealSense SDK 将深度空间配准到该相机彩色图的像素网格；此时 `DepthFrame.aligned_to == "color"`、深度图尺寸为彩色分辨率。默认值为 false，`aligned_to` 为 `None`。空间配准可能出现遮挡、空洞和边缘误差，也不等同于曝光时间同步。

## 单独取深度

```python
from robot_integration.camera.depth import DepthCameraAPI
from robot_integration.camera.manager import CameraManager
from robot_integration.parameters.camera import load_settings

manager = CameraManager(load_settings("configs/cameras/cameras.local.yaml", profile="depth_usb2"))
depth = DepthCameraAPI(manager)
try:
    manager.start()
    if manager.wait_until_ready(10):
        frame = depth.latest_frame("d435i")
        if frame is not None:
            raw_z16 = frame.image
            meters = frame.to_meters()
            print(raw_z16.shape, frame.depth_scale_m, meters.dtype)
        group = depth.latest_frameset()
        if group is not None:
            print(group.skew_ns, group.frames.keys())
finally:
    manager.stop()
```

`latest_frame(name)` 不阻塞，深度未开启或尚无帧时返回 `None`；未知名称抛 `KeyError`。它返回缓存最新帧，调用者若要求新鲜度需要检查 `received_monotonic_ns`。`latest_frameset()` 要求每台配置的相机均开启深度，以参考相机深度帧为锚点，返回满足 `max_age_ms`、`max_skew_ms` 的三路组，否则返回 `None`。

## 彩色与深度一起同步输出

在同一配置中给每台相机启用 `enable_color: true`、`depth.enabled: true`，启动一个 manager：

```python
from robot_integration.camera.depth import DepthCameraAPI
from robot_integration.camera.manager import CameraManager
from robot_integration.camera.rgbd import RGBDCameraAPI
from robot_integration.parameters.camera import load_settings

manager = CameraManager(load_settings("configs/cameras/cameras.local.yaml", profile="rgbd_usb2"))
depth = DepthCameraAPI(manager)
rgbd = RGBDCameraAPI(manager)
try:
    manager.start()
    # 在采集循环中调用，不阻塞；首次调用可能返回 None。
    group = rgbd.latest_frameset()
    if group is not None:
        print(group.color_skew_ns, group.depth_skew_ns)
        for name, pair in group.frames.items():
            color_rgb8 = pair.color.image
            depth_m = pair.depth.to_meters()
finally:
    manager.stop()
```

`RGBDCameraAPI.latest_frameset()` 以参考相机**彩色帧**的主机接收单调时间为锚点，从每台相机的两个缓存各取最近帧，验证每帧年龄和相对参考的偏差；任何一帧缺失、过期或超差返回 `None`。`color_skew_ns` 和 `depth_skew_ns` 分别给出接收时间偏差。`DepthCameraAPI` 可以继续独立读取同一 manager 的深度缓存。

设备时间戳和时间戳域各自保留；当前没有跨设备时钟映射，且同一次 SDK frameset 的彩色、深度帧记录相同的主机返回时间。**接收时间接近不保证曝光同时，也不自动开启颜色/深度空间配准。** 需要对应像素时，按上述方式显式开启 `depth.align_to_color`。

## 测试与查看

```bash
# 三路深度流与 FPS、配组诊断
.venv/bin/python tools/capture.py configs/cameras/cameras.local.yaml --profile depth_usb2 --duration 15

# 三路 RGB-D 的颜色/深度 FPS 与配组状态
.venv/bin/python tools/capture.py configs/cameras/cameras.local.yaml --profile rgbd_usb2 --duration 15

# 三路 RGB-D，同时将深度配准到各自的彩色图
.venv/bin/python tools/capture.py configs/cameras/cameras.local.yaml --profile rgbd_aligned_usb2 --duration 15

# 三路深度可视化（仅显示伪彩色，原始数据不受显示范围影响）
.venv/bin/python -m robot_integration.camera.depth_preview configs/cameras/cameras.local.yaml --profile depth_usb2 --min-m 0.05 --max-m 1.0

# 测试
.venv/bin/python -m pytest -q
```

预览需要 `opencv-python` 和可用显示环境；按 Q / Esc 退出。`--min-m`、`--max-m` 只调整伪彩色显示范围，0 像素显示为黑色。预览逐路显示最新帧，不等于同步帧组。

### 现场测试记录（2026-12-16）

三台通过 WSL USB 2.1 连接。深度独立模式使用 Z16 480×270、目标 15 FPS，连续采集约 12 秒，三路均取得非零深度和配组结果。RGB-D 模式使用 `rgbd_usb2` 配置，D435i RGB 424×240、两台 D405 RGB 480×270，以及三路 Z16 480×270、目标均 15 FPS；约 15 秒内三路同时收到了彩色与深度，软件 RGB-D 配组成功。开启 `align_to_color` 的三路组合也进行了约 12 秒短测：三路彩色与深度均有帧，配组成功，输出深度尺寸与各自彩色图一致。D435i 深度时钟或帧序号曾触发一次重置告警；这不应被忽略，需后续排查。此为短时功能测试，不代表实际接收 FPS、曝光同步精度或长期稳定性满足部署要求。

WSL 下尝试组合流时 D435i 曾出现 `VIDIOC_S_FMT` I/O 错误，并影响后续深度流；仅重新附加该相机的 USB/IP 连接后恢复。若复现，先检查相机是否已被其他进程占用、USB 链路和 SDK 支持的流组合；不要同时运行多个打开同一相机的程序。SDK 异常或持续无新帧时，`CameraManager` 尝试重启对应相机的采集子进程，但无法替代 USB/IP 重新附加或保证恢复 UVC EIO 故障。WSL 下已有手动重新附加后的单次拔插恢复短测，原生 Ubuntu 和长期、多次拔插仍待验收，详见[相机模块说明](相机模块说明.md)。
