# 天机、夹爪与 RealSense 集成

本仓库整合天机双臂、大寰夹爪和 D435i/D405 相机的软件接口。相机支持彩色、深度及 RGB-D 采集；上位机 Python 包含下位机状态与运动客户端、观测采样和 `Rig` 门面。控制器侧 C++ 子项目位于 `controller/`。各模块成熟度不同，具体实测范围和未完成事项见下方文档；计划内容不代表已经部署或验收。

目前仓库没有可直接使用的统一生产部署流程。相机采集不连接或控制机器人；相机配对按主机接收时间，不是硬件同步或曝光时间同步。控制器已部署共享拖拽、夹爪恢复、状态和实验性网络运动控制服务；本项目上位机不直连天机 SDK，外部维护工具不得与共享服务并用。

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
.venv/bin/python tools/configure_cameras.py
```

当前实测环境三台相机连接为 USB 2.1。三路联合预览使用低带宽配置：

```bash
.venv/bin/python tools/capture.py --profile preview_usb2 --duration 30
.venv/bin/python tools/preview_cameras.py --profile preview_usb2
```

`capture.py` 和 `preview_cameras.py` 都会打开相机，请勿同时运行；`capture.py` 无需 OpenCV。预览需图形桌面，并需额外安装 GUI 版 OpenCV：`.venv/bin/python -m pip install opencv-python`。`preview_usb2` 为软件设置的连续采集档位，具体帧率和可用流档位取决于设备与总线。关闭默认配置下的深度流；RGB-D 用法见[深度图与 RGB-D 接口](docs/devices/深度图与RGBD接口.md)。本地配置含设备序列号，不应提交。

控制器共享服务运行且网络可达时，可使用 [`Rig.from_controller()` 只读示例](docs/architecture/整机中间件设计.md#上位机入口迁移)读取双臂和夹爪。该接口不发送运动或停止命令，TCP 状态端口无鉴权，应只在可信网络使用。也可运行 `.venv/bin/python tools/rig.py status`。旧 `tools/rig.py stop` 已停用，不会发送停止指令。

## 文档索引

**架构与规划：**[整机中间件设计](docs/architecture/整机中间件设计.md)、[整机方案与固定帧率采集](docs/architecture/整机方案与固定帧率采集.md)、[版本规划](docs/architecture/版本规划.md)。

**设备与驱动：**[相机模块](docs/devices/相机模块说明.md)、[深度与 RGB-D](docs/devices/深度图与RGBD接口.md)、[天机驱动](docs/devices/天机驱动说明.md)、[大寰夹爪](docs/devices/大寰夹爪驱动.md)、[天机 SDK](docs/devices/tianji_sdk.md)。

**部署与使用：**[MD 部署与网络](docs/guides/MD部署与机器人网络.md)、[OpenRAIL 适配](docs/guides/OpenRAIL适配.md)、[天机姿态测试](docs/guides/天机姿态测试.md)、[控制器程序与日志](controller/README.md)。

**协议与时间：**[控制器状态帧协议](docs/protocols/天机控制器状态帧协议.md)、[跨机事件对齐](docs/protocols/跨机事件对齐.md)。

**厂商手册：**[大寰 AG 系列](docs/AG-系列操作手册_V2.5MODBUS-版-.pdf)、[Marvin 系列](docs/Marvin系列机器人使用说明书_1121200066_V2.2.pdf)。

## 目前边界

- 共享服务的只读状态与三路 RGB 已进行短时联合实测；跨机采样时间对齐和生产级整机采集尚未完成；网络运动控制已完成有限短测，详见[版本规划](docs/architecture/版本规划.md)。
- 相机 SDK 在独立子进程运行；WSL 中已短测三路采集、单子进程重建，以及单台 D405 拔插并手动重新附加后的恢复。目标原生 Ubuntu 的拔插和长期运行仍需实测。
- OpenRAIL 双臂及双夹爪适配已完成状态读取与小幅实机控制验证，细节和限制见 [OpenRAIL 适配](docs/guides/OpenRAIL适配.md)；相机尚未接入。ROS 2/Foxglove、IMU、硬件触发和数据集录制尚未实现。
- 机器人与夹爪控制须按各模块文档核对本机配置与实机条件。模拟测试和有限短测不等于完整安全验收。
