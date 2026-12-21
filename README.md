# 基于 ROS 2 的移动机器人导航与任务管理系统

为单台仓储移动机器人实现 FIFO 调度、幂等提交、异步取消、传感器监控和独立导航评测。使用 C++17、ROS 2 Jazzy、Nav2、Gazebo Harmonic 和 Python。所有运动数据来自仿真。

[![Jazzy CI](https://github.com/Tiny-Stars-717/ros2-nav-regression/actions/workflows/ci.yml/badge.svg)](https://github.com/Tiny-Stars-717/ros2-nav-regression/actions/workflows/ci.yml)

[59 秒仿真轨迹回放与 FIFO 演示](reports/m3/M3.mp4) · [安装与排障](reports/operations.md) · [故障复盘](reports/postmortem_m1.md)

**关键结果**　160 个有效仿真回合中，Nav2 返回成功 160 次，独立真值判分通过 151 次（94.38%）。9 次终点位置超差。40 次激光断流后均恢复前进，中位耗时 0.376 秒。

## 导航实验 · M3

两张地图，4 个场景，160 个有效回合、80 对。A 的局部膨胀半径为 0.70 米，B 为 0.84 米。两组在同一场景同一种子下的导航参数只有这一项不同。每个场景每组 20 次。耗时为双方共同成功时的仿真秒数。

| 场景 | A 成功 | B 成功 | B 减 A，百分点及 95% 区间 | 共同成功 | 耗时中位数 A / B |
|---|---:|---:|---:|---:|---:|
| S1 双通道 | 20/20 | 19/20 | −5 [−15, 0] | 19 | 8.24 / 8.56 |
| S2 窄门 | 20/20 | 20/20 | 0 [0, 0] | 20 | 8.20 / 8.20 |
| S3 动态横穿 | 19/20 | 20/20 | +5 [0, 15] | 19 | 13.12 / 13.60 |
| S4 激光断流 | 17/20 | 16/20 | −5 [−20, 10] | 15 | 8.40 / 9.12 |

**A 共 76/80 成功，B 共 75/80。** 零碰撞、零导航超时，没有观察到增大半径带来整体改善。区间按场景内种子配对重采样 2,000 次，样本有限，窄门的全成功不代表未来零风险。

## 系统架构

项目实际构建两个 ROS 2 包。nav_interfaces 定义服务，nav_task 编译任务管理器和网关。nav_core 是独立测试的纯 C++ 头文件库。scan_fault 与 nav_metrics 各自为一个 ROS 节点，在 gateway 进程内运行。场景由 tools/world.py 生成，实验编排和离线分析由 Python 脚本承担。

```mermaid
flowchart LR
  C["上位机 / 演示客户端"] -->|"/tasks/submit, query, cancel, resume"| TM["nav_task: task_manager\n(FIFO · 状态机 · 监控 · 重试)"]
  TM -->|"NavigateToPose Action"| NAV["Nav2"]
  NAV --> GZ["Gazebo Harmonic"]
  GZ -->|"/scan_raw"| SF["gateway: scan_fault\n(断流/丢帧/延迟/噪声)"]
  SF -->|"/scan"| NAV
  SF -.->|"/scan (perf探针)"| NM["gateway: nav_metrics\n(真值/接触独立判分)"]
  GZ -->|"/truth, /bumper"| NM
  NM -.->|"/evaluation/stop"| TM
  PY["Python 编排与统计\n(batch / perf_bench / summary)"] --> TM
  PY --> SF
```

- 核心库 `src/nav_task/src/core.hpp`（纯 C++17，无 ROS / Gazebo / 系统时钟依赖）实现 `Queue`、`Stream`、`Trace`、`ScanFaultModel`、`DelayBuffer`。
- `task_manager` 持有两个独立的 `MutuallyExclusive` 回调组（`ctrl_group_` 控制面与 `sensor_group_` 传感面），通过短锁 `std::mutex` 交换传感快照。`gateway` 同进程双节点分别持有独立回调组，性能模式采用 `steady_clock` 内存预分配缓冲 + RAII 析构落盘，避免热路径磁盘 I/O。
- `/truth` 与 `/bumper` 仅进入 `nav_metrics`，`/evaluation/stop` 仅传递会话/任务 ID、时间戳与 `COLLISION` 原因。

---

## 结果解读与限制

![四场景配对误差](reports/m3/comparison.png)

- 9 次失败均为 Nav2 报成功、世界真值位置超出 0.25 米。误差范围 0.254–0.321 米。独立判分还要求航向误差不超过 15 度。内部停车目标收紧至 0.14 米、0.19 弧度，仍有估计偏差风险。没有逐次证明定位漂移是唯一原因。
- 40 次断流均在受理后第 3 秒起持续 1 秒。恢复首帧后，沿目标方向净前进 0.1 米的中位耗时 0.376 秒，最大 0.896 秒。10 秒内未恢复和观测不足均为 0。恢复前进不保证快速完成。S4 共同成功样本的 P95 耗时为 56.39 / 57.08 秒。详见[慢回合和失败记录](reports/m3/diagnostics.csv)及[早期故障复盘](reports/postmortem_m1.md)。
- S2 门宽 1.00 米，圆形足迹直径 0.44 米。S3 的小车使用真实碰撞体，受理后第 2 秒以 0.35 米/秒横穿 3.2 秒。独立[实际轨迹](reports/m3/cart.csv)首次位移出现在 2.010–2.043 秒。路径效率按静态地图上足迹膨胀后的 A* 长度计算，动态障碍不纳入参考路线。S3 成功样本效率 A 为 0.966，B 为 0.943。
- [161 次尝试](reports/m3/attempts.csv)保留 S2-117-A 初次定位启动超时，补跑成功。[有效回合](reports/m3/episodes.csv)、[无效尝试](reports/m3/invalid.csv)、[缺失表](reports/m3/missing.csv)、[汇总](reports/m3/summary.csv)、[配对结果](reports/m3/paired.csv)、[事件](reports/m3/events.csv)、[固定回归](reports/m3/release.csv)均可离线查看。录包对照覆盖 10,344 个任务期间的原始激光时间戳。
- 正式实验冻结于本地提交 `93ef720`。采用 [M1.2 开发集](reports/m1r/dev.csv)选出的 B，未用正式数据重选。M3 单独运行全部 160 回合。图中每条连线代表一对，视频中的四场景取正式种子 100，结尾使用独立的 FIFO 业务演示。

## 复现

按[运行手册](reports/operations.md)配置依赖。每次只启动一个 Gazebo。GUI 演示使用 `./run python3 tools/demo.py fifo --gui`。完整实验在工作区根目录执行以下命令。已封存批次要求版本和工作树匹配，换版本时使用新的 --root 目录。

```bash
./run tools/build
./run tools/verify
./run python3 -m pytest -q tests/test_reports.py tests/test_isolation.py tests/test_perf_metrics.py tests/test_full.py
./run python3 tools/demo.py single --mission experiments/mission.yaml
./run python3 tools/full.py smoke
./run python3 tools/full.py pilot
./run python3 tools/full.py formal
./run python3 tools/full.py release
./run python3 tools/full.py repeat
./run python3 analysis/export.py --batch runs/m3/formal --out reports/m3
./run python3 analysis/release.py
NAV_REPORT=reports/m3 ./run python3 analysis/summary.py
NAV_REPORT=reports/m3 ./run python3 analysis/movie.py
```

最后两条命令可独立执行。重绘图表仅需 episodes.csv，视频还需轨迹、横穿记录和 M1.2 的 FIFO 事件与轨迹。批次中断后重复原命令，程序校验构建指纹和清单并跳过已有有效记录。技术无效最多补跑两次。导航失败保留。若固定回归新增碰撞或原成功任务转为失败，repeat 逐项复跑三次。

## 首版与执行器基准

[首版故障复盘](reports/postmortem_m1.md) 对应 reports 根目录的 M1.1 样本和复盘所需的场景清单。M1.2 的开发集和 FIFO 记录在 reports/m1r。各阶段结果单独统计。

[20 次执行器测量](reports/perf_executor.csv)固定 60 秒输入，外部 Nav2 空闲，自研网关在同一进程运行，全部 60,000 帧匹配，零重复。下表为每组合 5 次测量的中位数。延迟包含入口处理和消息传递。

| 执行器 | 速率 | P50 / P95 / P99 毫秒 | 峰值 RSS MiB | CPU |
|---|---:|---:|---:|---:|
| 单线程 | 1× | 0.0336 / 0.0566 / 0.0819 | 36.72 | 0.83% |
| 双线程 | 1× | 0.0324 / 0.0772 / 0.1028 | 36.82 | 1.26% |
| 单线程 | 2× | 0.0277 / 0.0493 / 0.0635 | 36.82 | 1.48% |
| 双线程 | 2× | 0.0248 / 0.0490 / 0.0724 | 36.87 | 1.97% |

本机这组输入下，双线程增加了 CPU 开销，未体现稳定的尾延迟优势。可通过 `./run python3 analysis/perf_summary.py` 重绘。重测前归档原始 .runtime/perf2 目录，执行 `./run python3 tools/perf_bench.py`，再运行 `./run python3 analysis/check_bench.py`。

![M2 单线程与双线程执行器的尾延迟、CPU 和内存对比](reports/perf_executor.png)









## 状态机与任务接口契约

```mermaid
stateDiagram-v2
  [*] --> QUEUED: submit(OK)
  QUEUED --> WAIT_READY: front of queue
  WAIT_READY --> SENDING: dispatch(ready & !paused & !isolated)
  QUEUED --> FINISHED: cancel(OPERATOR)
  SENDING --> ACTIVE: goal accepted (UUID)
  SENDING --> FINISHED: REJECTED
  SENDING --> CANCELING: NO_RESPONSE (5s wall) / cancel
  ACTIVE --> RETRYING: ABORTED & retry_count < max_retries
  RETRYING --> SENDING: begin_retry(goal_index++)
  ACTIVE --> CANCELING: TIMEOUT / COLLISION / SENSOR_LOST / cancel
  ACTIVE --> FINISHED: SUCCEEDED / ABORTED / CANCELED
  CANCELING --> FINISHED: result / ISOLATE (5s wall -> UNCONFIRMED)
  FINISHED --> [*]
```

| 接口 | 说明与关键错误码 |
|---|---|
| `/tasks/submit` | 幂等 FIFO 入队（先查重再查容量 32）。返回 `OK` / `DUPLICATE` / `ID_CONFLICT` / `QUEUE_FULL` / `INVALID` / `STALE_SESSION` / `BLOCKED` |
| `/tasks/query` | 查询任务状态、前方排队数、剩余距离、终态与原因。未知任务返回 `NOT_FOUND`。空 `task_id` 返回系统状态（`READY`/`WAIT_READY`/`PAUSED`/`ISOLATED`） |
| `/tasks/cancel` | 排队任务直接撤销，活动任务异步取消。重复取消不产生第二次终态 |
| `/tasks/resume` | 仅当健康就绪、无活动目标且未隔离时恢复队列。否则返回 `BLOCKED` |
| `/tasks/events` | 发布状态转换事件并追加写入 `events.jsonl`（含单调 `seq`、`sim`、`steady`、`uuid`、`goal_index`、`first_result`、`reason`） |
| `/diagnostics` | 区分 `OK` / `ISOLATED` / `CLOCK_STOP` / `NAV_OFFLINE` / `NOT_LOCALIZED` / `RAW_LOST` / `ODOM_LOST` / `INJECTION` / `SCAN_LOST` |
| `/evaluation/stop` | 仅用于仿真碰撞终止，过滤旧会话与旧任务通知 |

### 核心时限与故障注入参数

- 启动与就绪上限 `120 s`（墙钟）。目标发送应答 `5 s`（墙钟）。正式导航上限 `90 s`（仿真时间）。取消等待 `5 s`（墙钟）。`/clock` 停滞 `15 s`（墙钟）。
- `scan_fault` 模式（`fault_mode`）：`passthrough`、`blackout`（任务第 3 s 起断 1 s）、`random_drop`（`drop_prob`、`fault_seed`）、`delay`（`delay_ms`、`queue_capacity`，5 ms 定时器释放、回调无 `sleep`）、`noise`（`noise_sigma`、`fault_seed`，有效值裁剪，NaN/Inf/越界原样透传）。
- `task_manager` 重试参数 `max_retries` 默认 `0`（正式 A/B 禁用），独立恢复实验设为 `1`。

---

## 交付范围

仿真模型和基础世界从系统 ROS 包加载。仓储障碍由 tools/world.py 生成。仓库提供源码、数值验证样本、配对结果及演示，省略原始录包、运行日志和依赖层。

- 本仓库以整理后的源码快照发布。报告里的短提交号标记原始实验版本，与公开仓库的提交历史分开。
- M3.0 使用冻结版 93ef720。后续契约修复版 c64e060 完成 [8 次固定回归与 2 次冒烟](reports/contract_checks.csv)，均通过。完整实验数据沿用冻结版。
- GitHub Actions 编译两个 ROS 包，运行 C++ 单测、模拟 Action 与传感器测试、重启测试和离线轨迹复核。完整 Gazebo 仿真在本机执行，CI 不启动仿真器。
- 复核存档结果可在 Linux 上安装 pytest、numpy、pandas、scipy 和 Pillow 后直接执行下面的命令，无需机器人或显卡。

~~~bash
python3 -m pytest -q tests/test_reports.py tests/test_isolation.py tests/test_perf_metrics.py tests/test_full.py
~~~
