# 天机下位机自检与拖拽示例

本目录包含真实 SDK 的 C++ 自检和双臂拖拽测试示例。控制器为 i686、Ubuntu 14.04、Python 3.4，C++ 示例使用在控制器上编译的 32 位天机 SDK。此前注册的一次性 Upstart 自检任务已注销；已部署 `cym-tianji-observer` 被动按钮监听服务；按键触发拖拽服务 `button_drag_service` 已实现并通过宿主单测与编译链接，尚未在控制器部署和现场验收。

控制器已注册 `cym-tianji-startup` 一次性开机自检与双臂 AG 初始化服务，更新后的服务已手动启动测试成功。此前真实重启触发过旧版本，但因反馈未就绪而失败；当前版本的整机断电上电流程尚未测试。服务不会自动清错。被动按钮服务已注册。`--prepare` 已禁用；按钮触发拖拽服务已实现（按下才连 SDK、松开退出并下使能、按臂独立），部署与验收见下文「按钮触发拖拽服务」。

开机任务检查双臂状态与 14 轴伺服错误，通过后依次读取左、右臂 AG-160-95（A/B、COM1、各自 ID 1）的初始化状态；状态为 0 时单次发送 `0x01` 普通回零，状态为 1 时不发送初始化，状态为 2 时等待完成。左夹爪检查失败时不会继续触发右夹爪。它不做 `0xA5` 完整标定或 Flash 保存。初始化可能运动夹爪，因此开机前应保证指尖运动区域清空；失败和超时不重试，检查日志 `/mnt/cym-tianji-startup/logs/startup.log`。每次启动只尝试一次，程序执行期间占用 SDK 连接，其他客户端应等服务结束再连接。`/run/cym-tianji-startup.started` 阻止同次开机重复执行。部署源文件保留在控制器 `/mnt/cym-tianji-startup/source`，Upstart 配置在 `/etc/init/cym-tianji-startup.conf`。

启动脚本现在等待 FXProducer、控制器 IP 和两条 EtherCAT 总线就绪：两条总线各须连续三次报告 8 个从站都在线并处于 OP，才连接 SDK；这一固定拓扑适用于当前双臂加末端模块。已在当前开机周期内手动启动更新后的服务并执行成功：双臂自检通过，夹爪状态为 1，未重复回零；修改后的真实开机时序仍待重启验证。此检查解决程序过早启动问题，不清除既有伺服错误，也不能证明它是 `0xff51` 的根因。

```text
tianji_autostart/
├── include/diagnostics.hpp  # 自检接口
├── include/drag.hpp         # 拖拽接口
├── include/drag_service.hpp # 按钮触发拖拽服务状态机接口（无 SDK 依赖）
├── src/main.cpp             # 连接、参数、日志与释放
├── src/diagnostics.cpp      # 双臂反馈和 14 轴伺服错误检查
├── src/drag.cpp             # 双臂模式切换与状态监控 + 单臂序列
├── src/drag_service.cpp     # 服务核心：OBSERVE/GATHER/ACTIVE 状态机
├── experiments/button_drag_service.cpp  # 服务入口：被动监听 + 按需 SDK 连接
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

进一步检查 `/mnt/FUSION/log/LOG.txt`，在 2026-11-13 的带日期启动记录之前，已出现多条无日期的 `0xff51` 报错，附近同样有 EtherCAT 状态变化；这些条目自身无日期，不能准确推断各次发生时间。本次服务日志结束于控制器时间 03:21:08，控制器日志中 `FXProducer` 开始于 03:21:14，报错发生于 03:21:20；这提示首次服务进程已经退出，但尚需禁用服务后的对照重启，才能更可靠地判断关联。经现场授权单次清错，双臂及 14 轴错误反馈归零，双臂处于下使能状态；没有添加开机自动清错。

随后经现场授权，以 Upstart `manual` 临时禁用 `cym-tianji-startup`，仅重启控制器做对照。现场确认此操作不会使机械臂和夹爪断电；两臂仍在 EtherCAT 上线时报告 `0xff51`，之后各总线进入 OP，SDK 反馈仍为两臂模式 100、错误 2、各轴 65361。右臂夹爪保持初始化状态 1、位置 1000。已删除临时 override 并恢复根分区只读。该结果说明自检与夹爪初始化服务不是产生该现象的必要条件；被动按钮观察服务在对照期间仍随开机运行，所以不能据此排除它或其他系统因素，亦不能替代整机断电上电测试。

状态 0 是下使能，不是位置保持；手臂可能在重力下运动，必须事先支撑。若按钮未松开、反馈异常、命令失败、SIGKILL 或断电，软件不能保证退出或下使能成功；两臂可能处于不同状态，需检查反馈并人工处置。上述退出逻辑（双臂序列与按钮服务的单臂序列）均仅在源码中，尚未部署或实机测试；上一次实机测试结束后两臂仍反馈 `mode=3`、`impedance=1`、`drag=1`。

## 原开机自检已注销

原 `/etc/init/cym-tianji-selfcheck.conf` 已注销，`initctl` 返回 Unknown job；程序和历史日志保留在控制器 `/mnt/cym-tianji/`，旧配置备份为 `/mnt/cym-tianji/etc/cym-tianji-selfcheck.disabled.conf`。项目中的 `deploy/` 是历史示例，不要直接注册；自检与监听今后应避免抢占其他客户端的 SDK 连接。

## 被动按钮观测器

源代码的协议解析和按钮状态机放在项目 `src/robot_integration/body/tianji/passive/`，本目录 `experiments/button_observer.cpp` 是实验入口。它不建立 SDK 连接、不发送网络命令；输出只供观察，不进入拖拽或申请控制权。按键数据丢失、进程启动时按钮已经按住等情况不会自动产生新的按下请求。

```bash
make -C examples/tianji_autostart observer observer-test
# 需在控制器上针对 32 位系统编译，并使用 CAP_NET_RAW 或合适的权限。
./build/button_observer --source 192.168.1.190 --interface any --stale-ms 1000 --duration 120
```

`--interface any` 在本机回环和网口观察；内核接收时间戳用于丢弃排队过久的数据，帧序号用于过滤重复和乱序。该实验依赖已观察到的 `FX/DCSS` 帧，不保证所有客户端和故障场景都有状态流；本版本已在控制器只读运行并登记为 `cym-tianji-observer`，完整按键路径及生产可靠性尚待验证。协议见 [状态帧协议](../../docs/天机控制器状态帧协议.md)。

控制器对照重启前的观察日志记录了右臂两次 `press_request` 与对应的 `released`，说明当时右臂按键状态到监听器的链路有数据；这些事件不会执行拖拽。观察服务在对照重启后也自动启动并恢复双臂初始状态读取；尚未在该次重启后完成双臂按键动作核验。

## 按钮触发拖拽服务（已实现，待控制器部署与现场验收）

实现：`experiments/button_drag_service.cpp`（入口）+ `src/drag_service.cpp`（状态机核心，不含 SDK 调用，宿主可单测）+ `src/drag.cpp` 单臂序列 + `include/drag_service.hpp`。按已定决策落地：

- **按住式 / 单臂独立 / 退出=下使能（状态 0）**：按哪臂按钮拖哪臂，双臂同按=双臂；松开退出拖拽并把该臂置状态 0，全部松开后断开 SDK
- **按需占连**：空闲只被动观察（与 observer 同通道，不连 SDK）；按下才 `OnLinkTo`（本机绑定 UDP 4730），会话期间本进程独占 SDK 连接——现场约定勿与 Platform 等其他客户端同时运行，交接=按需占连+现场约定
- **入口防误触**：按下后 300ms 聚集窗口收第二只臂的按压；启动即按住、或未被跟踪的按住会中止进入；按下后在连接完成前松开则静默取消
- **异常路径**：链路失败、反馈不新鲜、臂错误、模式被外部改动、反馈停滞 → 尽力退出（前置检查不通过就不下发命令，记 manual handling）→ 断开 → 回空闲；退出前置检查发现重新按下则取消退出、保持拖拽；SIGTERM 同样尽力退出后断开
- **单臂批次安全**：SDK 批次是 'FY' 命令列表，只发送显式追加的命令（A 臂 101/111/106，B 臂 201/211/206），单臂批次不触碰另一臂（见 `third_party/.../Robot.cpp` 源码）

```bash
make -C examples/tianji_autostart drag-test      # 宿主单测（无 SDK、无机器人、无需 root）
make -C examples/tianji_autostart drag-service   # 服务二进制（链接 SDK）
```

部署（控制器上线后）：`deploy/cym-tianji-drag.conf` → `/etc/init/`，`deploy/run-drag`、`deploy/drag.env.example`（改名 `drag.env`）、`deploy/cym-tianji-drag.logrotate` 与二进制放 `/mnt/cym-tianji-drag/{bin,etc}/`，`initctl start cym-tianji-drag`；日志 `/mnt/cym-tianji-drag/logs/drag.log`。控制器上用 32 位 SDK 编译：`make SDK_DIR=/tmp/tianji_sdk_build_test CXXFLAGS='-std=c++11 -O0 -Wall -Wextra' drag-service`。

现场验收清单：① 左/右臂各一次按住进拖拽、松开退出并下使能 ② 双臂同按同拖 ③ 启动即按住不触发 ④ 退出后状态 0 保位观察（保位验证通过后按实测更正本文状态 0 警告）⑤ 会话期间不运行 Platform ⑥ SIGTERM 后检查反馈与状态。

尚未做：控制器编译与部署（当前控制器离线）、真机按键验收、状态 0 保位验证。不应在未取得控制权时下发状态 0；状态 0 为下使能，不是位置保持；异常断连或 SIGKILL 时无法保证软件能够清理。

天机状态帧字段和被动监听实测见 [协议说明](../../docs/天机控制器状态帧协议.md)；`experiments/passive_button_probe.cpp` 是只读调查代码，不是生产服务。

## 被动服务

`initctl status cym-tianji-observer` 查询状态，事件记录在下位机 `/mnt/cym-tianji-observer/logs/observer.log`，配置为 `/mnt/cym-tianji-observer/etc/observer.env`。该服务只观察网络状态帧；`press_request` 不会取得 SDK 控制权或发送拖拽命令。原自检任务保持注销。
