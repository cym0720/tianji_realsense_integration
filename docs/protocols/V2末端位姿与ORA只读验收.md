# V2 末端位姿接口与 ORA 只读验收

`正式 RobotProxy 单一 5761 + 三路 RGB → ORA ZMQ 请求 → 反归一化 / 按配置选取 chunk 步 → 中间件 solve_ee_pose → JSON`。不调用 `move_ee_pose`，不连接 5762，不发送关节、夹爪或推理动作。原关节 `move()` 不变。

| 中间件接口 | 约定 |
| --- | --- |
| `solve_ee_pose({side: EEPose(...)})` | `left=A`、`right=B`；绝对位置米、单位四元数 `xyzw`。默认内置坐标名只有 `arm_base`，TCP 只有 `flange`；其他名称必须有已核对的刚体变换。以当前或明确绑定观测的反馈为种子，检查新鲜度、厂商及现场限位、奇异和连续性，以 FK 回算位置和姿态误差。任一侧拒绝不返回部分结果。 |
| `move_ee_pose(...)` | 必须显式可写，双臂一起校验，通过才创建控制会话，复用现有关节执行；没有夹爪参数。必须另行现场授权。端点 IK 不证明无碰撞或路径可执行。 |

运行前核对实装 M6 CCS 4.0 模型、左右臂控制器限位、任务使用的参考与 TCP。pose 配置 JSON 字段：`model_file`、`joint_limits_rad`（A/B 各 7 对下/上限，rad）、可选 `frames`/`tools`（按 `left`/`right` 与名称给变换，分别为 `T_arm_base_reference`、`T_flange_TCP`）。不使用示例尺寸替代现场标定。

模型动作配置 JSON 必须来自实际 checkpoint/服务契约：`model_id`、`width`、`horizon`、`step_index`、`position_unit` (`m`/`mm`)、`rotation` (`quaternion_xyzw`/`rotvec_rad`)、`mode` (`absolute`/`delta_observation`/`delta_cumulative`)、`delta_axes` (`null`/`reference`/`tcp`)、`scale` 和 `offset`（逐维 `raw*scale+offset`；服务已反归一化则显式一和零）、`arms`（每侧 `indices`、`frame`、`tcp`），另列 `ignored_indices`（包括夹爪）。这里只对所选一步做 IK；累计增量先合成选中步之前的前缀。禁止猜测非仿射归一化或其他动作格式。

```bash
# 在 MD；激活已验证的 OpenRAIL Python 环境；只连受信任的 ORA ZMQ 服务（协议使用 pickle）。
export PYTHONPATH="$OPENRAIL:$V2/src:$V2:$SDK/SDK_PYTHON"
python -m adapters.openrail.ora_ee \
  --camera-config "$CAMERAS" --pose-config "$POSE_JSON" \
  --model-action-config "$ORA_JSON" --server-host "$ORA_HOST" --server-port "$ORA_PORT" \
  --instruction "$TASK" --output "$EVIDENCE_JSON" --confirm-exclusive-devices
```

仅在确认原网页采集已结束、MD 相机无使用者、`5761` 无活动连接后开流；退出后再查 `ss -tnp` 与 `fuser /dev/video*`。证据以请求 ID 和原始观测时间戳绑定：输入状态/速度和 JPEG 摘要，原始动作 chunk、末端目标、求解及 FK 误差。拒绝或超时记录原因，不能算验收通过。反馈超过接口新鲜度时应拒绝，不用另一帧作替身。

离线核验（包括 vendor `libKine` 双臂 FK/IK/FK）：

```bash
TIANJI_TEST_KINE_MODEL="$SDK/CommonConfig/ccs_m6_40.MvKDCfg" \
PYTHONPATH="$V2/src:$V2:$SDK/SDK_PYTHON" \
python -m pytest -q tests/test_ee_pose.py tests/test_ora_ee.py tests/test_openrail_observation_gate.py
```
