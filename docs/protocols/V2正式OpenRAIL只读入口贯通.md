# V2 正式 OpenRAIL 只读入口贯通

**结论：真机首开、关闭、重开均通过，仅签正式只读入口贯通。不签持续 30 FPS。**

| 项目 | 实机证据 |
| --- | --- |
| 运行版本 | Controller `a10e0ab`，PID 2429，首开前、重开前、结束后三次运行中程序 SHA256 均为 `9db3c13004ec9e752f307835f4a22c62c7c6b5a65c3fbe2b18321fec85444d4c`；未切换或重启。正式 OpenRAIL `RobotProxy` 源码 `931e5859`，天机适配 `65b62bc`（基于 `c4785c7`）。 |
| 配置/角色 | `observation_mode=whole_body`，`enable_motion=false`；头部 `d435i`、左腕 `d405_a`、右腕 `d405_b`；三路均实得 `640×480 RGB uint8`，配置 30 FPS 且后端启动校验 SDK 选定帧率。 |
| 首开 | 30 条完整观测：16D 状态、14D 速度均有限数；逐条参考时间戳严格推进，`285054697136716` → `285056465236184` ns。 |
| 关闭及重开 | 关闭后 MD 视频设备无占用，Controller `5761` 无活动连接（保持监听）；随即重开再取 30 条，规格和维度一致，参考时间戳 `285079767782728` → `285081502287200` ns。结束后再次核对资源均已释放。 |
| 证据 | MD `/home/md/cym_ws/tianji_v2_field/proxy-stage.i2OG9uvM/proxy-field.7xlNk8w2/`：`inputs.sha256`、`observation-{1,2}.json`、`controller-before-{1,2}.log`、`controller-after.log`。 |

未发动作。原适配 `c4785c7` 首轮 45 秒内未取到样本：SSH 校时首次交换实测 10.753 秒，其后的交换约 1 ms；2 秒首轮限制导致不断重连。`65b62bc` 恢复首轮时间预算并支持及时取消，未放宽同步阈值。两轮功能取样不作为性能证据；相机组跨度上限未配置，仍是正式性能验收缺项。
