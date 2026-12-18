# 天机下位机自检与拖拽示例

本目录包含真实 SDK 的 C++ 自检和双臂拖拽测试示例。控制器为 i686、Ubuntu 14.04、Python 3.4，C++ 示例使用在控制器上编译的 32 位天机 SDK。此前注册的一次性 Upstart 自检任务已注销；已部署 `cym-tianji-observer` 被动按钮监听服务，尚未部署按键控制拖拽服务。

控制器已注册 `cym-tianji-startup` 一次性开机自检与右臂 AG 初始化服务，手动启动测试成功。实际重启已确认触发，但第一次触发早于反馈就绪而失败；之后程序已加入最多 90 秒的反馈等待并部署，修正后的真实重启尚未复测。该次重启后双臂报告错误，服务不会自动清错。被动按钮服务已注册。`--prepare` 已禁用；尚未实现不影响其他客户端的按钮触发拖拽。

开机任务检查双臂状态与 14 轴伺服错误，通过后读取右臂 AG-160-95（B、COM1、ID 1）的初始化状态；状态为 0 时单次发送 `0x01` 普通回零，状态为 1 时不发送初始化，状态为 2 时等待完成。它不做 `0xA5` 完整标定或 Flash 保存。初始化可能运动夹爪，因此开机前应保证指尖运动区域清空；失败和超时不重试，检查日志 `/mnt/cym-tianji-startup/logs/startup.log`。每次启动只尝试一次，程序执行期间占用 SDK 连接，其他客户端应等服务结束再连接。`/run/cym-tianji-startup.started` 阻止同次开机重复执行。部署源文件保留在控制器 `/mnt/cym-tianji-startup/source`，Upstart 配置在 `/etc/init/cym-tianji-startup.conf`。

```text
tianji_autostart/
├── include/diagnostics.hpp  # 自检接口
├── include/drag.hpp         # 拖拽接口
├── src/main.cpp             # 连接、参数、日志与释放
├── src/diagnostics.cpp      # 双臂反馈和 14 轴伺服错误检查
├── src/drag.cpp             # 双臂模式切换与状态监控
├── deploy/                  # Upstart、启动脚本和日志轮转配置
└── Makefile
```

真实 C++ 源码放在 `examples/`，是按当前任务集中展示的实机测试示例；它不是项目正式核心服务。后续形成正式服务时，再迁入 `src/` 并确定上、下位机接口。

## 与实机测试的关系

2026-12-17，在控制器上执行过 `/home/cym/cym_dirver/src/drag_test.cpp`：自检后双臂切至扭矩模式、关节阻抗和关节拖拽；现场用户确认两臂按钮拖拽正常。控制器 SDK A 对应机器人自身左臂，B 对应右臂，已通过实际按键核对。原始日志备份在 `/home/cym/cym_dirver/drag_test_20261217.log`。

此目录的 C++ 示例依据该测试拆分职责；重构后的程序已经在控制器完成**只读自检**。原先 `--prepare` 会主动取得 SDK 连接并持续占用，不能满足按钮触发及与其他客户端交接的需求，现已禁用，不能视为正式服务。日志中的 `mode=3`、`impedance=1`、`drag=1` 表示检测到的配置；日志里的按钮事件不证明安全功能状态。

## 编译与只读自检

下位机上的 SDK 临时目录为 `/tmp/tianji_sdk_build_test`（含在该机编译的 32 位库）；临时文件可能随清理或重启消失。将 `tianji_autostart/` 拷贝到下位机后在该目录编译：

```bash
make SDK_DIR=/tmp/tianji_sdk_build_test CXXFLAGS='-std=c++11 -O0 -Wall -Wextra'
./build/tianji_check --log /tmp/tianji_check.log
```

默认模式检查连接、帧刷新、双臂错误和每轴伺服错误，并打印按钮及当前控制模式；`OnGetIntPara` 通过 SDK 发送参数查询，但程序不会清错、切模式或发送运动指令。结束后释放连接。`--log` 指定文件时，程序自己的事件写入该文件，SDK 库自身的输出仍可能打印到终端。当前只有启动事件包含墙上时间，其余按顺序记录，尚无日志轮转。实测控制器时钟比正确的北京时间快约 8 小时，需核对并修正时钟后才能用于准确的跨设备日志关联。

程序会独占 SDK 连接，不应与 Platform 或其他 SDK 客户端同时运行。查询失败、错误状态或帧不刷新时返回非零；它不是控制器内部完整安全自检。

## 手动拖拽测试与边界

`--prepare` 入口目前已禁用。历史测试流程是先确认双臂帧更新、错误、按钮松开、位置模式及静止，分别查询伺服错误，再通过 SDK 批次设置双臂扭矩/关节阻抗和关节拖拽；它不符合按按钮才进入拖拽的目标。未启用的退出代码要求反馈新鲜、双臂按钮松开，再请求退出拖拽、确认后请求双臂下使能（状态 0）并确认反馈；该策略还需与控制权交接设计一起重新审查。实际部署前仍需对重构版本进行实机复测，以及确认工具参数、现场空间、使能与退出、断连和重启行为。

2026-12-18 上位机时间授权重启后，控制器日志报告左右臂先后进入错误态：首次错误为首轴 `0xff51`，此时 EtherCAT 从站仍在逐步上线，之后状态达到 OP；随后 SDK 反馈两臂 `mode=100`、机械臂错误 2，14 轴查询值 65361 (`0xff51`)。其他厂商的[伺服告警手册](https://www.sharewellautotech.com.cn/Upload/PDF/PowerNex__OS%20%20%20%20%E5%BC%82%E8%AD%A6%E6%89%8B%E5%86%8CV0.0.3-%E7%AE%80%E4%BD%93.pdf#page=17)将该代码列为 EtherCAT 通信异常，与日志时序相符；但这不是本机驱动的型号专属资料，确切含义和原因仍需天机确认。服务没有自动清错。右臂夹爪只读反馈为初始化成功、位置 1000。控制器时钟与上位机日期不一致，定位日志时注意区分。

状态 0 是下使能，不是位置保持；手臂可能在重力下运动，必须事先支撑。若按钮未松开、反馈异常、命令失败、SIGKILL 或断电，软件不能保证退出或下使能成功；两臂可能处于不同状态，需检查反馈并人工处置。上述退出逻辑仅在源码中，尚未部署或实机测试；上一次实机测试结束后两臂仍反馈 `mode=3`、`impedance=1`、`drag=1`。

## 原开机自检已注销

原 `/etc/init/cym-tianji-selfcheck.conf` 已注销，`initctl` 返回 Unknown job；程序和历史日志保留在控制器 `/mnt/cym-tianji/`，旧配置备份为 `/mnt/cym-tianji/etc/cym-tianji-selfcheck.disabled.conf`。项目中的 `deploy/` 是历史示例，不要直接注册；自检与监听今后应避免抢占其他客户端的 SDK 连接。

## 被动按钮观测器

源代码的协议解析和按钮状态机放在项目 `src/robot_integration/body/tianji/passive/`，本目录 `experiments/button_observer.cpp` 是实验入口。它不建立 SDK 连接、不发送网络命令；输出只供观察，不进入拖拽或申请控制权。按键数据丢失、进程启动时按钮已经按住等情况不会自动产生新的按下请求。

```bash
make -C examples/tianji_autostart observer observer-test
# 需在控制器上针对 32 位系统编译，并使用 CAP_NET_RAW 或合适的权限。
./build/button_observer --source 192.168.1.190 --interface any --stale-ms 1000 --duration 120
```

`--interface any` 在本机回环和网口观察；内核接收时间戳用于丢弃排队过久的数据，帧序号用于过滤重复和乱序。该实验依赖已观察到的 `FX/DCSS` 帧，不保证无客户端或重启后有状态流；本版本已在控制器只读运行并登记为 `cym-tianji-observer`，尚未验证重启、完整按键路径及生产可靠性。协议及明天的测试步骤见 [状态帧协议](../../docs/天机控制器状态帧协议.md)。

## 按钮触发与控制权待确认

目标是空闲时仅观察按钮且不影响其他客户端；按下后在确认其他客户端已释放控制、完成安全检查和握手后进入拖拽，松开后退出拖拽并按既定策略处理模式和释放控制。当前 SDK 的按钮值来自 `subscribe`，必须先 `OnLinkTo`；该实现会在本机绑定 UDP 4730，并进行控制器通信。厂商文档要求避免多个 SDK/Platform 客户端同时使用。已验证可通过被动抓包观察 `tip_di`，并在服务运行期间完成 SDK 只读连接和一次 1° 运动短测；这不是厂商提供的独立按钮接口，也不能证明所有客户端场景无干扰，更不能假定其他客户端正在运动时本服务可以抢占。需向天机确认只读按钮通道和控制权交接，再实现这套状态机。

不应在应用未取得控制权时自动下发状态 0；且状态 0 为下使能，不是位置保持。异常断连或强制停止时无法保证软件能够清理。

天机状态帧字段和被动监听实测见 [协议说明](../../docs/天机控制器状态帧协议.md)；`experiments/passive_button_probe.cpp` 是只读调查代码，不是生产服务。

## 被动服务

`initctl status cym-tianji-observer` 查询状态，事件记录在下位机 `/mnt/cym-tianji-observer/logs/observer.log`，配置为 `/mnt/cym-tianji-observer/etc/observer.env`。该服务只观察网络状态帧；`press_request` 不会取得 SDK 控制权或发送拖拽命令。原自检任务保持注销。
