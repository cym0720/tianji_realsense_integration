# Box600 F5｜正式 OpenRAIL 实机诊断与 Reset 预览

`一个正式 RobotProxy（whole_body / enable_motion=false） → Box600 原包 Server（stdio） → 仅写诊断文件`。没有接动作调度、Web 通用 Infer 或 Reset。启动 Server 不会自动触发 Reset。Reset 预览只读文件，不启动 Server、RobotProxy 或设备。

## 诊断启停（MD）

```bash
B="$HOME/cym_ws/tianji_v2_field/pi05-box600"
cd "$(<"$B/live-box600-path")"
OUT="$B/live-F5-$(date +%Y%m%d-%H%M%S)"
bash adapters/openrail/run_box600_diagnostic.sh "$OUT" 2
```

在 MD 终端运行；提示的控制器口令只用于只读占用检查和校时。先退出其他 Observe／采集。脚本共用现场互斥锁，启动前和退出后检查相机与控制器端 `5761`，不启动第二个代理。完成指定条数即退出，也可前台按 `Ctrl+C`，等终端确认释放再启动其他采集。依赖已核验模型、本轮 MD 部署路径以及正式 OpenRAIL 环境，不改现场通用配置。此版本没有通用 Web `Infer` 绑定。

隔离配置 `configs/robots/tianji/box600-diagnostic.json` 明示：三路现场原生 RGB，不裁不缩，F5 视野/安装关系未确认；14 轴透传实机 rad，顺序暂按左七右七、符号全 +1、零偏全 0，均未审核；左右夹爪均为 **固定 0.095 m F5 占位**，未用寄存器换算。原始状态与实际模型输入分开保存。每个请求写 `.input.npz`、`.response.bin`（原协议 3200 字节）、`.output.npz` 和同时间戳的 `records.jsonl`。结果仅诊断不可执行。

本轮 MD：`$B/live-F5-20261231-174039/`。`000-8280664511830` 首请求 9111.286 ms，`001-8289770979248` 后续请求 110.189 ms；各输出 50×16，原始协议字节和保存矩阵逐字节一致。首请求含 JIT，两条不能代表稳态吞吐。退出后已核验相机和 5761 释放。

## Reset 预设（独立静态页面）

现场输出目录 `reset-review/reset-preview.html` 可用浏览器打开；无执行按钮、无脚本、无动作 API。`reset-preview.json` 可审阅。取留存轨迹 `ctrl[0,:14]`（左 J1–J7、右 J1–J7，轨迹执行器坐标 rad），不读取 F5 图/状态，不包含夹爪。对照该次最后一条正式 OpenRAIL 反馈快照及实装控制器配置；名义差定义为候选减反馈。限位仅是在方向和零位未核实情况下的直接数值初筛，不是路径或可执行性验收。

重生成不需要开流（指定明确的既有记录及同次只读导出的控制器配置）：

```bash
PYTHONPATH="$PWD/src:$PWD" "$HOME/cym_ws/envs/openrail/bin/python" \
  -m adapters.openrail.box600_reset_preview \
  --trajectory "$B/reset-20261218_183528_a3ddb858eb" \
  --controller-ini "$PWD/robot.live.ini" \
  --record-dir "$B/live-F5-20261231-174039" \
  --output "$B/reset-review-$(date +%Y%m%d-%H%M%S)"
```

本轮 14 个候选数值均落在实装限位区间，**不可执行**：方向、零位和执行路径均未审核。真机 Reset／发车由现场操作者在另行确认的会话亲自操作，本入口没有接入任何发车链路。
