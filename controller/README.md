# 天机控制器端程序

本目录包含在天机控制器上运行的 C++ 自检、夹爪初始化和按钮拖拽实验，以及 Upstart 部署文件。它通过天机 SDK 访问控制器，不实现底层伺服闭环。原 `examples/tianji_autostart` 已迁移到此处；设备无关的被动帧解析仍在 `src/robot_integration/body/tianji/passive/`。

本目录作为控制器独立构建和部署的子项目，是 `AGENT.md` 中业务逻辑统一放在 `src/` 的经用户确认的例外：控制器使用不同架构、编译器和运行环境；仓库内其构建会复用 `src/` 中的帧解析。迁移目录不会更新或替换机器人上已安装的程序。

## 本机验证

```bash
make -C controller observer-test ag-test drag-test
make -C controller drag-service
```

`drag-service` 需要 SDK 库，控制器端编译需设置 `SDK_DIR`，且应将所依赖的帧解析源文件一同部署。仅构建成功不表示机器人运行时行为已验证。

2026-12-23 已将共享拖拽和双夹爪恢复的程序部署到控制器原有 `cym-tianji-drag` Upstart 服务。服务启动后持续持有本机 SDK 会话，拖拽和夹爪事务在同一事件循环中执行；使用 Platform 或其他 SDK 客户端前必须先停止该服务，之后再启动。已现场测试双臂拖拽、双夹爪拔插和自动回零，真实整机断电重启及长期运行仍待验证。服务松开拖拽后请求状态 0；具体机械表现以现场为准，不应将它等同于位置保持。

开机自检与夹爪初始化入口见 `src/main.cpp`；`--ag-com1` 可能使夹爪运动。共享服务的 `run-drag` 会等待本次开机自检任务结束，避免竞争 SDK；夹爪恢复逻辑在 `src/ag_recovery.cpp`。日志位于 `/mnt/cym-tianji-drag/logs/drag.log`，SDK 高频 485 消息已关闭，保留自身状态、动作和错误记录；离线重试日志限频，并由启动脚本定期检查轮转。关闭 SDK 本地日志也会隐藏厂商 SDK 的本地告警，不能以没有告警证明通信正常。

`telemetry_readonly` 是另一个手动只读诊断程序，不能与共享服务同时占用本机 SDK。共享服务暂不提供该 TCP 状态接口。构建、使用条件和验证边界见[整机中间件设计](../docs/整机中间件设计.md)。
