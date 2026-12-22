# 天机控制器端程序

本目录包含在天机控制器上运行的 C++ 自检、夹爪初始化和按钮拖拽实验，以及 Upstart 部署文件。它通过天机 SDK 访问控制器，不实现底层伺服闭环。原 `examples/tianji_autostart` 已迁移到此处；设备无关的被动帧解析仍在 `src/robot_integration/body/tianji/passive/`。

本目录作为控制器独立构建和部署的子项目，是 `AGENT.md` 中业务逻辑统一放在 `src/` 的经用户确认的例外：控制器使用不同架构、编译器和运行环境；仓库内其构建会复用 `src/` 中的帧解析。迁移目录不会更新或替换机器人上已安装的程序。

## 本机验证

```bash
make -C controller observer-test ag-test drag-test
make -C controller drag-service
```

`drag-service` 需要 SDK 库，控制器端编译需设置 `SDK_DIR`，且应将所依赖的帧解析源文件一同部署。仅构建成功不表示机器人运行时行为已验证。

2026-12-22 只读检查时，控制器上的旧 `cym-tianji-drag`、`cym-tianji-observer` 服务正在运行；这只是当时快照。旧拖拽服务有控制权交接和异常退出问题，新代码尚未现场验收或部署。松开后状态 0 是下使能，不应当作位置保持；任何替换、停用和实机动作都要结合现场状态进行。不要直接安装或启动这些部署文件。

开机自检与夹爪初始化入口见 `src/main.cpp`；`--ag-com1` 可能使夹爪运动。`experiments/` 包含诊断和历史测试入口，不代表生产级功能。`telemetry_readonly` 已实现手动运行的只读 TCP 诊断并经短时实机验证，但尚未注册为常驻服务，也不接收控制命令；下位机统一服务和自动夹爪恢复仍未完成。构建、使用条件及验证边界见[整机中间件设计](../docs/整机中间件设计.md)。
