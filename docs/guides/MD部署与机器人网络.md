# MD 部署与机器人网络

MD 工作目录为 `~/cym_ws`：`tianji_driver` 是本中间件，`openrail` 是 OpenRAIL，两者分别使用 `envs/tianji` 和 `envs/openrail` Python 环境。OpenRAIL 天机适配和当前限制见 [OpenRAIL 适配](OpenRAIL适配.md)；相机尚未接入，夹爪通过共享服务的运动通道控制。

MD 有线网卡为 `enp131s0`。已存在的 `netplan-enp131s0` 配置使用 `10.42.0.111/24`，供另一台机器人使用。天机控制器使用 `192.168.1.190`，对应新建 `tianji-192` 配置，MD 地址为 `192.168.1.188/24`。两个配置都不依赖有线网关；天机配置设置 `never-default`，保持 Wi-Fi 默认路由。

在 MD 终端运行，首次创建和每次切换需要管理员密码：

```bash
cd ~/cym_ws/tianji_driver
bash tools/switch_robot_network.sh tianji  # 切到天机；首次创建配置
bash tools/switch_robot_network.sh other   # 切回原 10.42.0.111 配置
bash tools/switch_robot_network.sh status
```

切换只激活不同的 NetworkManager 配置，不修改原配置。两台机器人接在同一个有线口时，连接相应网线后选择对应配置；如果使用交换机或其他设备，应先确认天机侧没有其他设备占用 `192.168.1.188`。如果提示网卡无链路，先检查网线、网口和机器人供电。

天机网络接通后可先用 `ping -c 2 192.168.1.190` 测试链路，再用中间件只读状态接口检查。运动控制通道只监听控制器本机，需使用 SSH 转发；首次连接前需独立核对控制器 SSH 主机密钥。

2026-12-23 在 MD 实测：两个网络配置可以互相切换，Wi-Fi 仍为默认路由；切回天机后能直接读取双臂和夹爪状态。MD 通过 SSH 转发和共享服务发送了双臂第 7 关节各约 0.5° 的低速往返，共 271 个目标点，反馈峰值约 0.495°、最终最大关节误差约 0.0011°。完成后双臂错误码为 0、双夹爪均已初始化。测试只覆盖这次小幅动作，不证明其他轨迹或夹爪控制已完成联调。测试日志位于 MD 的 `~/cym_ws/tianji_driver/outputs/live_control_20261223/`。
