# M1 故障复盘报告

> 协议版本：`M1.1` · 代码提交：`3a08e8f962767e8b731ec55cbd43319caf61b682` · 记录日期：2026-12-21
> 数据范围：S1 静态双通道（5 对，10 回合）+ S4 激光断流（5 对，10 回合），共 20 个有效正式回合。

---

## 1. 核心故障：S4 激光断流 10/10 全部 `ABORTED`（`censored = 5/5`）

### 1.1 复现命令与环境
- **软件环境**（见 [versions.txt](versions.txt)）：Ubuntu 24.04 LTS · ROS 2 Jazzy · Gazebo Harmonic (`gz_sim_vendor 0.0.13`) · `nav2_bringup 1.3.14` · `nav2_amcl 1.3.14` · `nav2_controller 1.3.14` · `ros_gz_bridge 1.0.25`。
- **代表样本**：`S4-100-A`（`attempt=1`，`seed=100`，`variant=A`，`inflation_radius=0.70 m`，起点 `(-1.4, 1.08)`，终点 `(1.51, 1.07)`）。
- **冻结后诊断复现命令**（仅在诊断中调整 AMCL `transform_tolerance`，不混入冻结 A/B 统计）：
  ```bash
  ./run python3 tools/recheck.py
  ```

### 1.2 预期与实际
- **预期**：`S4` 在任务开始（`ACTIVE`）后第 3 秒起中断 `/scan` 1 秒（5 Hz 激光实际帧间间隔约 `1.2 s`）；断流结束后机器人恢复前进，并记录 `resume_s`（沿目标方向净进展 ≥ 0.1 m 的仿真时长）。
- **实际**（见 [summary.csv](summary.csv)、[episodes.csv](episodes.csv)）：S4 全部 10/10 回合（A 组 5/5、B 组 5/5）均在断流后约 1 秒内被 Nav2 `ABORTED`，无碰撞、无超时；恢复指标全部标记为 `censored`（`resumed = 0`，`censored = 5/5`）。

### 1.3 时间线与证据（`S4-100-A`）
来源：`runs/formal/S4-100-A/1/events.jsonl`、`runs/formal/S4-100-A/1/nav.log`、[episodes.csv](episodes.csv)。

| 仿真时间 (s) | 组件 / 日志来源 | 事件 |
|---|---|---|
| `4.068` | `task_manager` | `S4-100-A` 进入 `QUEUED`（`seq=1`） |
| `4.116` | `task_manager` / `bt_navigator` | 进入 `SENDING` → `ACTIVE`（UUID `eefb421d-b02a-8465-2f1b-778404cc1e1b`），开始从 `(-1.40, 1.08)` 导航至 `(1.51, 1.07)` |
| `7.116` | `scan_fault` | 触发计划断流窗口 `[7.116, 8.116)`，丢弃 5 帧激光（`raw_bag=5.0`，`scan_bag=0.0`，实际 `scan_gap_s=1.2 s`） |
| ~`8.12` | `collision_monitor` | 报 `[scan]: Latest source and current collision monitor node timestamps differ on 1.005000 seconds. Ignoring the source.` 并触发停车 |
| ~`8.20` | `controller_server` | 报 `Unable to transform goal pose into costmap frame` → `[follow_path] Aborting handle.` |
| `8.202` | /scan | 恢复首帧，MCAP 接收时间 1797786779.186907，比终态接收早约 13.85 ms |
| `8.229` | `bt_navigator` / `task_manager` | `[navigate_to_pose] Aborting handle.` → `Goal failed`，状态落为 `FINISHED / ABORTED`（`seq=4`），此时距目标仍有 `1.496 m` |
| ~`8.26` | `collision_monitor` | 仅约 33 ms 后输出 `Robot to continue normal operation`（相对 Goal failed 的墙钟差，表示监控解除停车） |

### 1.4 根因分析与已证实假设
- **根因**：5 Hz 激光下 1 秒断流窗口会连续丢弃 5 帧，导致相邻到达帧的实际间隔达到 **1.2 秒**，超过了 Nav2 AMCL 默认的 `transform_tolerance = 1.0 s`。因此 `map → odom` 变换在断流末期被判定过期，`controller_server` 在尝试将目标位姿转换到局部代价地图坐标系时失败，直接中止 `follow_path`，进而导致 `bt_navigator` 中止整次 `navigate_to_pose` 任务。日志显示请求 8.064 s 时变换仅覆盖至 8.002 s。激光已在终态前恢复，恢复首帧不保证变换立即可用。
- **反证与排除**：`S4-100-A` 中 `collision_monitor` 在 `8.26 s` 即恢复正常；`raw_bag=5.0` 说明原始激光 `/scan_raw` 全程未中断，故障并非 Gazebo 或桥接断流。

### 1.5 修复差异与同条件复测（冻结后诊断，不改动 M1 A/B 口径）
- **最小诊断变更**（[tools/recheck.py](../tools/recheck.py) → [tools/world.py](../tools/world.py) `tf_tolerance`）：仅将 `amcl.ros__parameters.transform_tolerance` 由默认 `1.0 s` 调整为 `1.4 s`，其余场景、种子与 `inflation_radius=0.70 m` 完全保持与 `S4-100-A` 一致。
- **同条件复测结果**（[diagnostic.csv](diagnostic.csv)）：

| `run_id` | `tf_tolerance` | `action_result` | `status` | `scan_gap_s` | `resume_s` | `goal_error_m` | `sim_s` | `contact` |
|---|---|---|---|---|---|---|---|---|
| `recheck-1` | `1.4 s` | `SUCCEEDED` | `success` | `1.200` | `0.306` | `0.193` | `7.443` | `False` |
| `recheck-2` | `1.4 s` | `SUCCEEDED` | `success` | `1.200` | `0.338` | `0.239` | `7.440` | `False` |
| `recheck-3` | `1.4 s` | `SUCCEEDED` | `success` | `1.200` | `0.341` | `0.241` | `7.362` | `False` |

连续 **3/3 成功恢复并到达目标**，支持该种子的变换过期解释。其余种子未逐一做单因素诊断。

---

## 2. 次要异常记录

### 2.1 S1 终点真值偏差（`POSE_ERROR`，3/10 回合）
在 [episodes.csv](episodes.csv) 中，S1 有 3 个回合 Nav2 自身返回 `SUCCEEDED`，但独立 Gazebo 真值评测判定为 `POSE_ERROR`（超出任务书 `≤ 0.25 m` 阈值）：

| `run_id` | `variant` | `action_result` | `goal_error_m` | `yaw_error_deg` | `status` |
|---|---|---|---|---|---|
| `S1-100-B` | B (`0.56 m`) | `SUCCEEDED` | `0.276` | `3.42` | `failure` (`POSE_ERROR`) |
| `S1-101-B` | B (`0.56 m`) | `SUCCEEDED` | `0.263` | `3.32` | `failure` (`POSE_ERROR`) |
| `S1-104-A` | A (`0.70 m`) | `SUCCEEDED` | `0.313` | `4.46` | `failure` (`POSE_ERROR`) |

- **待验证解释**：Nav2 `goal_checker` 依据 AMCL 估计位姿判停，而独立判分依据 Gazebo 世界真值；当 AMCL 与真值之间存在定位误差叠加 `goal_checker` 容差时，会出现“Nav2 报成功但真值越界”。
- **处理**：严格按协议保留为正式失败，不删减、不改写口径。

### 2.2 初始化阶段生命周期响应丢失（2 次无效尝试，已自动补跑）
在 [attempts.csv](attempts.csv) 中，`S1-102-A`（`attempt=1`）和 `S4-101-A`（`attempt=1`）在初始化等待 Nav2 lifecycle 激活时抛出 `RuntimeError('lifecycle response lost during initialization')`。批跑器按协议：
1. 将原始尝试标记为 `valid=False`、`status=invalid` 保留在 `attempts.csv`；
2. 隔离并清理该实例子进程；
3. 以 `attempt=2` 同配置重跑，两次均顺利完成并进入 `episodes.csv`。

（另外在诊断复测 `recheck-3` 首次启动时也复现过一次相同初始化异常，已按相同机制归档为 `recheck-3-startup-failed-*` 后重跑成功。）

---

## 3. 回归与 M2 改进方向
1. **保持 M1 冻结基线独立**：本次复盘不修改 `reports/episodes.csv`、`summary.csv`、`paired.csv`；`diagnostic.csv` 与 M1 A/B 严格分表报告。
2. **M2 工程增强**：
   - 在 `nav_core` / `task_manager` 中新增**仅在独立恢复实验开启**的应用层重试机制（`max_retries=1`）：对可恢复的 `ABORTED`（非碰撞、非超时、非操作员取消、非拒绝）允许重发一次，保留首次结果与 `goal_index`，第二次仍 `ABORTED` 则停止重试并暂停队列。
   - 补齐随机丢帧、有界队列延迟与距离噪声三种确定性故障模式，并通过 GoogleTest 与 `launch_testing` 固化回归用例。
   - 引入回调组隔离与双线程执行器对照实验（20 次），量化评估同进程 `scan_fault` + `nav_metrics` 的尾延迟、缺失率与资源代价。
