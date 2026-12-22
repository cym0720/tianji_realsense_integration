# 天机、夹爪与 RealSense 集成

本仓库整合天机双臂、大寰夹爪和 D435i/D405 相机的软件接口。相机支持彩色、深度及 RGB-D 采集；上位机 Python 包含天机状态/位置驱动、夹爪驱动、观测采样和 `Rig` 门面。控制器侧 C++ 子项目位于 `controller/`。各模块成熟度不同，具体实测范围和未完成事项见下方文档；计划内容不代表已经部署或验收。

目前仓库没有可直接使用的统一生产部署流程。相机采集不连接或控制机器人；相机配对按主机接收时间，不是硬件同步或曝光时间同步。控制器已部署共享拖拽、夹爪恢复、状态和实验性网络运动控制服务；使用 Platform 等直接连接 SDK 的客户端之前需要先停止该服务。

## 快速开始：相机

需要 Python 3.10+、可工作的 RealSense SDK/设备访问，以及与相机连接相符的 USB 带宽。首次准备环境并发现设备：

```bash
cd /home/cym/Projects_2026/tianji_realsense_integration
python3 -m venv .venv
.venv/bin/python -m pip install -e '.[test]'
.venv/bin/python tools/inspect_devices.py
```

发现恰好一台 D435i、两台 D405 后生成本机配置（不会覆盖已存在的文件）：

```bash
.venv/bin/python tools/configure_cameras.py --fps 30
```

当前实测环境三台相机连接为 USB 2.1。三路联合预览使用低带宽配置：

```bash
.venv/bin/python tools/capture.py configs/cameras/cameras.local.yaml --profile preview_usb2 --duration 30
.venv/bin/python tools/preview_cameras.py configs/cameras/cameras.local.yaml --profile preview_usb2
```

`capture.py` 和 `preview_cameras.py` 都会打开相机，请勿同时运行；`capture.py` 无需 OpenCV。预览需图形桌面，并需额外安装 GUI 版 OpenCV：`.venv/bin/python -m pip install opencv-python`。`preview_usb2` 为软件设置的连续采集档位，具体帧率和可用流档位取决于设备与总线。关闭默认配置下的深度流；RGB-D 用法见[深度图与 RGB-D 接口](docs/深度图与RGBD接口.md)。本地配置含设备序列号，不应提交。

控制器共享服务运行且网络可达时，可使用 [`Rig.from_controller()` 只读示例](docs/整机中间件设计.md#控制器职责和控制权)读取双臂和夹爪。该接口不发送运动或停止命令，TCP 状态端口无鉴权，应只在可信网络使用。共享服务持有天机 SDK，使用直接连接 SDK 的诊断或 Platform 前需先停止共享服务。

## 文档索引

| 文档 | 内容 |
|---|---|
| [整机方案与固定帧率采集](docs/整机方案与固定帧率采集.md) | 系统边界、分层和后续整机工作；方案与已实现功能分开描述。 |
| [相机模块说明](docs/相机模块说明.md) | 相机模块、配置、命令、缓存/配对语义和 USB 现场记录。 |
| [深度图与 RGB-D 接口](docs/深度图与RGBD接口.md) | 深度格式、尺度、空间配准及 Python 读取接口。 |
| [天机驱动说明](docs/天机驱动说明.md) | 上位机天机驱动、只读与控制接口、实机验证范围。 |
| [天机姿态测试](docs/天机姿态测试.md) | 姿态 YAML、离线预览和受配置约束的执行流程。 |
| [大寰夹爪驱动](docs/大寰夹爪驱动.md) | Modbus 驱动、天机 485 透传、型号限制及验证情况。 |
| [天机 SDK 记录](docs/tianji_sdk.md) | 厂商 SDK 来源、项目内安装及版本注意事项。 |
| [控制器状态帧协议](docs/天机控制器状态帧协议.md) | 特定 SDK/固件的协议源码分析与被动观察记录，不是控制协议。 |
| [跨机事件对齐](docs/跨机事件对齐.md) | 时钟映射实验、观测结果及同步精度限制。 |
| [版本规划](docs/版本规划.md) | 现状摘要与未来版本规划；其中规划条目尚未实现。 |
| [整机中间件设计](docs/整机中间件设计.md) | 第一版上下位机职责、控制权、时间语义和实测边界。 |
| [控制器程序](controller/README.md) | 控制器 C++ 源码结构、构建说明和部署状态记录。 |
| [大寰 AG 系列手册](docs/AG-系列操作手册_V2.5MODBUS-版-.pdf) | 大寰 AG 系列 Modbus 厂商手册。 |
| [Marvin 系列手册](docs/Marvin系列机器人使用说明书_1121200066_V2.2.pdf) | Marvin 系列机器人厂商手册。 |

## 目前边界

- 共享服务的只读状态与三路 RGB 已进行短时联合实测；跨机采样时间对齐和生产级整机采集尚未完成；网络运动控制已完成有限短测，详见[版本规划](docs/版本规划.md)。
- 相机 SDK 在独立子进程运行；WSL 中已短测三路采集、单子进程重建，以及单台 D405 拔插并手动重新附加后的恢复。目标原生 Ubuntu 的拔插和长期运行仍需实测。
- Open-RAIL、ROS 2/Foxglove、IMU、硬件触发和数据集录制尚未实现。
- 机器人与夹爪控制须按各模块文档核对本机配置与实机条件。模拟测试和有限短测不等于完整安全验收。
