# Tianji × OpenRAIL 只读合龙

```text
RobotProxy 子进程 → 单个 5761 读端 + SSH 时钟 + 三个隔离相机后端
                 → V2 整机同步 → OpenRAIL 三路 RGB / 16D 状态 / 14D 速度
```

`openrail-tianji-worker.mbox` 是 OpenRAIL 配套补丁，不是 V2 控制器包。在隔离 OpenRAIL worktree 从 `53324de4` 执行 `git am /绝对路径/openrail-tianji-worker.mbox`；如果该 worktree 已是 `3ca6d421`，只需配套补丁的第二封（或本地提交 `931e5859`）。不要把补丁直接套到更新的 OpenRAIL 主线而跳过重跑测试。

| 参数 | 口径 |
|---|---|
| `observation_mode=whole_body` | 显式启用三路 RGB，不回落到纯状态；要求 `enable_motion=false`。默认模式不变。 |
| `camera_config` | 绝对 YAML 路径、显式相机角色；默认使用 YAML 的业务 profile；不设置相机自由运行，不允许 USB 恢复。 |
| 现场运行目录 | 从 V2 根目录进入，SSH 校时读取仓库相对路径 `configs/robots/tianji/ssh_config`；校时失败不能输出整机观测。 |

仅在 MD 确认三机、`5761` 均无业务占用且准许开流后，使用固化的两仓版本运行（也要记录 YAML 摘要）：

```bash
PYTHONPATH="$OPENRAIL:$PWD/src:$PWD" python -m adapters.openrail.check_observation \
  --camera-config "$CAMERA_YAML" --confirm-exclusive-devices
```

首轮跑通后关闭，再立即重复一次，用于核查资源释放。通过仅代表新组合由正式 RobotProxy 读到观测；不代表实际模型推理、新控制器部署、持续 30 FPS 或动作可执行。
