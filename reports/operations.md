# 单车导航运行手册

## 环境与安装

使用 Ubuntu 24.04、ROS 2 Jazzy 和 Gazebo Harmonic。实际依赖版本见 [versions.txt](versions.txt)。先按 [Ubuntu 二进制安装说明](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) 配好 Jazzy 桌面版及 rosdep。以下安装命令供新机器使用。已有本地只读依赖层时直接构建。

```bash
source /opt/ros/jazzy/setup.bash
sudo apt install python3-colcon-common-extensions python3-rosdep python3-pytest python3-pandas python3-numpy python3-scipy python3-matplotlib python3-pil python3-yaml fonts-noto-cjk ffmpeg nlohmann-json3-dev ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-nav2-minimal-tb3-sim ros-jazzy-slam-toolbox ros-jazzy-ros-gz ros-jazzy-launch-testing-ros ros-jazzy-rosbag2-storage-mcap
rosdep update
rosdep install -y --ignore-src --from-paths src
./run tools/build
./run tools/verify
./run python3 -m pytest -q tests/test_reports.py tests/test_isolation.py tests/test_perf_metrics.py
```

本机入口 `./run` 优先使用工作区中的 ROS 依赖层，采用系统 Python。环境目录由 Miniforge 管理。脚本将 HOME、缓存、ROS 日志和临时文件指向工作区。构建串行处理包，每包最多两个编译任务。运行前检查 `df -h .`、`free -h` 和 `nvidia-smi`。本机守护器针对有 NVIDIA 驱动且逻辑核 4–9 可用的机器。迁移时先核对核号、显存采样和磁盘保留量。

## 任务与复现

```bash
./run python3 tools/demo.py single --mission experiments/mission.yaml
./run python3 tools/demo.py fifo --gui
./run python3 tools/demo.py gap
./run python3 tools/demo.py recovery
./run python3 tools/recheck.py
./run python3 tools/batch.py smoke
./run python3 tools/batch.py dev
./run python3 tools/batch.py formal
./run python3 analysis/export.py --batch runs/v21/formal --out runs/v21/tables
NAV_REPORT=runs/v21/tables ./run python3 analysis/summary.py
```

单任务 YAML 的 goal 为地图坐标 x、y 和弧度航向，timeout_s 是受理后的仿真秒。默认 90 秒，服务端拒绝非正和非有限值。FIFO 示例可省略 GUI。gap 使用原 AMCL 容差 1.0 秒，recovery 使用 1.4 秒。独立诊断 recheck 读取历史清单，沿用历史停止容差，输出到新的 runs/diagnostic-* 目录。仿真速度和调度存在波动。原始批次不得重新挑选 B 或覆盖。若需同版本续跑，重复原命令。若有版本或参数变化，使用新的 --root 并从开发集重新开始。

## 地图与断流参数

启动器从场景选择地图标识。S2 使用 door.pgm、door.yaml 和 door.sdf，其他场景使用 aisle.*。批次内每次尝试的 settings.json 记录地图标识和窗口。独立启动时，task_manager 的 map_id 默认为 aisle，切换地图需要重新启动对应实例。

网关和任务管理器共享只读 ROS 参数 blackout_start_s、blackout_end_s，单位均为目标受理后的仿真秒。两值必须有限，满足 0 ≤ 起点 < 终点。默认窗口为 [3, 4)，左闭右开。独立启动时两端传相同值，使用启动器时由它统一传入。正式实验保持默认窗口。以下命令用独立目录试验 [1.5, 2.3) 窗口。

```bash
./run python3 tools/batch.py smoke --root runs/window-demo --blackout-start-s 1.5 --blackout-end-s 2.3
```

## 接口和错误处理

完整字段类型见 [Task.srv](../src/nav_interfaces/srv/Task.srv)。先空查询 /tasks/query 获取 session_id。任务标识仅接受 1–80 位英文字母、数字、下划线、点和短横线。S2 的 map_id 为 door，S1、S3、S4 为 aisle。所有场景的 frame_id 均为 map。客户端必须与管理器的启动参数 map_id 一致，错误地图返回 INVALID。通过 /tasks/submit 入队，/tasks/cancel 申请取消，/tasks/resume 恢复派发。所有写操作携带当前会话。查询返回 state、reason、result、sequence、ahead、remaining 和 updated。remaining 尚未收到时为 NaN。事件可按 id 和 session 检索，seq 为事件序号，与队列序号 sequence 独立。

| 返回值或原因 | 处理方式 |
|---|---|
| OK、DUPLICATE | 查询已有记录跟踪终态，同一会话内重复提交不增派任务 |
| INVALID、ID_CONFLICT、NOT_FOUND | 核对地图、坐标、目标编号和原始参数 |
| QUEUE_FULL | 等待队列释放容量，默认上限 32 个等待项 |
| STALE_SESSION、BLOCKED | 重新空查询并核对实例状态，禁止向隔离会话继续派发 |
| REJECTED、ABORTED、EXTERNAL_CANCEL | 检查 nav.log、目标合法性、路径和控制器状态，健康复核后显式恢复 |
| TIMEOUT、COLLISION、SENSOR_LOST、CLOCK_STOP、NAV_OFFLINE | 查看 health.csv、contact.csv、scans.csv 和事件时间，先排除异常再恢复 |
| NO_RESPONSE、UNCONFIRMED、INTERRUPTED | 保留现场，停止派发，重建整套实例。不得自动重放旧队列 |
| POSE_ERROR | 对齐结束时刻真值和目标，检查 AMCL 误差、角度及停车容差 |

```mermaid
stateDiagram-v2
    QUEUED --> WAIT_READY
    QUEUED --> FINISHED: 排队取消
    WAIT_READY --> SENDING: 健康
    WAIT_READY --> FINISHED: 取消或未就绪
    SENDING --> ACTIVE: 接受
    SENDING --> FINISHED: 拒绝
    SENDING --> CANCELING: 应答超时
    ACTIVE --> FINISHED: 结果
    ACTIVE --> RETRYING: 独立恢复实验首次中止
    RETRYING --> SENDING
    ACTIVE --> CANCELING: 操作员或保护触发
    CANCELING --> FINISHED: 终态或隔离
```

## 故障定位与回退

- 每个任务先查 events.jsonl 的 session、id、seq、uuid 和 goal_index。示例命令为 `grep '"id":"B"' runs/fifo*/events.jsonl`。终态只出现一次。取消响应只说明请求处置，下一任务要等 Action 终态和健康检查。
- 启动上限 120 秒。检查 map 到 base_link 变换、AMCL 协方差、生命周期日志及 /scan 的唯一发布者。发送和取消分别受 5 秒墙钟保护，停钟 15 秒触发保护。修改这些常量后需重新构建，复跑契约测试并建立新批次。
- 断流检查 /scan_raw 和 /scan 同戳帧，预期仅在受理后第 3 至 4 秒之间丢弃。确认注入后检查 TF 覆盖时间和恢复首帧，详见 [故障复盘](postmortem_m1.md)。终态后最多等 2 秒确认真值覆盖，缺失时保留原始结果并单列技术无效。
- 资源保护触发时先查看 .runtime/budget.csv。关掉无关负载、确认剩余空间，不删除未复核记录。保留当前版本的 build、install、参数、清单和 runs。回退时停止新任务，确认旧实例及其子进程退出，从本地匹配提交恢复整套源码和配置，在独立目录构建，使用新批次执行两回合 smoke，核对终态、真值和断流再恢复服务。
- 不向仓库提交原始日志、bag、构建目录或私有环境。GitHub Actions 的远程状态须另行核实。
