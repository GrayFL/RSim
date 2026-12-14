# 独立 2D 导航与 RSim 控制工具

本模块只连接已启动的数据和控制服务：地图、局部 odom、扫描、全局位姿/TF、硬件状态和底盘导航命令口。它不启动硬件、EKF、ICP 或 SLAM。规划使用 pyrobo Voronoi / RRT-Connect，局部控制使用 DWA；地图可以来自实时建图，也可以来自已有地图。

依赖的 pyrobo 必须提供 `LeaseExecutor(bound_to_proposal=...)` 和 `last_deadline`，以便执行历史与下游命令使用相同的有效期。部署导航服务时需同步对应的 pyrobo 版本；仅运行遥控客户端不需要该规划依赖。

## 分别启动各模块

1. 在硬件主机启动必要源。
2. 在控制主机启动底盘。默认 `--mode EKF`；`--mode EKF_ICP --feedback ekf` 同时提供两套里程计，控制仍使用 EKF。允许移动时显式加 `--enable-motion`。
3. 启动 [slam2d](../slam2d/README.md)，用 `sources.odom` 指定选中的外部里程计。
4. 启动本导航服务，连接配置指定的地图、位姿和控制通道。
5. 按需手动启动 RViz，或打开 [navigation.ipynb](navigation.ipynb) 连接命令接口。

```bash
python -m rsim.apps.chassis_service --config configs/control/chassis.yaml --mode EKF_ICP --feedback ekf
python -m examples.slam2d --config configs/slam2d/robot.yaml --mode mapping
python -m examples.navigation2d --config configs/navigation2d/robot.yaml --rviz
```

先复制 [hardware.example.yaml](hardware.example.yaml)、[navigation2d.launch.example.yaml](navigation2d.launch.example.yaml) 到本机未跟踪的配置目录。脚本旁的 `start_navigation2d.env` 或 `.env` 用统一的 `RSIM_CONFIG` 指向启动 YAML；模板见 [navigation2d.env.example](navigation2d.env.example)。可以用 `bash examples/navigation2d/start_navigation2d.sh run --rviz` 前台运行，或用 `start/status/attach/stop` 管理服务。`--check` 仅校验，`--no-rviz` 覆盖配置关闭桥接。

## 输入、坐标和输出

| 配置 | 输入与含义 |
| --- | --- |
| `sources.map` | OccupancyGrid 或已有 RSim grid Signal；原生地图默认 transient-local/reliable |
| `sources.odom` | 选中的局部里程计；其 frame_id、child_frame_id 必须与配置一致 |
| `sources.scan` | 已处理遮挡角区的 LaserScan；保留逐束时间和采样时刻 |
| `sources.state` | 原生底盘诊断或同结构 Signal |
| `sources.pose`（可选） | 已有全局 Pose Signal，或 ROS PoseStamped；省略时驱动从 TF 求全局位姿 |
| `tf.topic/static_topic` | map→odom 等 TF 的来源；不猜测缺失变换，不用单位阵替代 |
| `map_frame/odom_frame/body_frame` | 明确的坐标系；车体基准为 base_footprint |
| `scan_mount` | 实测的 base_footprint→雷达安装位姿 |
| `actuator` | 已运行底盘的名称、导航通道和 DDS transport |
| `command_service` | 本导航服务的 DDS 名称与 transport |

这些源支持 `ros_topic` 或既有 RSim `shared_device` 引用。TF 与 ROS 消息转换属于驱动侧；[NavigationDevice](device.py) 只负责连接，提供 `.pose`（graphmap Pose）、`.status`、`.path`、`.trajectory`、`.results` Signal 和 `.command` CommandSink，不导入 ROS 或启动规划器。

`map_timeout: null` 明确接受静态锁存地图；其他数据仍检查采样年龄。动态地图保留有限超时。地图与位姿无需时间戳恰好相等，驱动按 odom 采样时刻解析全局位姿；实时扫描按局部位姿历史去畸变，再转入地图坐标。

## CommandSink

```python
from rsim import Runtime
from examples.navigation2d.device import NavigationDevice

nav = NavigationDevice('navigation2d', transport={'domain_id': 42})
async with Runtime(nav):
    await nav.goal(1.0, 0.5, 0.0, frame_id='map_2d')
    preview = await nav.preview()  # 只规划
    # await nav.command.set({'op': 'start', 'timeout': 600}, ttl=1.)
    # await nav.pause()
    # await nav.resume()
    # await nav.cancel()
```

请求可以是字典；`send()` 也接受 JSON 文本。选点必须携带 `frame_id`，角度为弧度。支持 `goal/preview/start/pause/resume/cancel/end/status/result`，另有 `initial_spin/spin/select_target/return_home/mission` 任务工具。`pause` 保留目标，`resume` 重新规划；`cancel/end` 清除目标。`end` 结束导航任务，服务仍可接收新目标。

耗时操作立即返回 `{accepted: true, job: ...}`；用 `result` 查询，或用 `execute()` 等待完成/失败。命令 TTL 约束接收时限；任务另有有限的执行超时。UI 退出或 `execute()` 等待超时不会撤销已接受任务，需要显式暂停/取消。取消会等待旧任务清理，迟到的规划结果不能重新启动运动。

小命令和上述反馈直接通过 DDS JSON 传输，不引用本地共享内存文件。大地图/扫描使用单独的数据端口；内部规划工作进程仍按 RSim 的普通数据传输机制连接。路径/轨迹展示最多保留 256 个点，不改变规划和碰撞检查所用路径。

## RViz 与手动遥控

可选 [rviz.py](rviz.py) 订阅 PoseStamped 目标和 std_msgs/String JSON 命令，调用同一个 NavigationDevice。目标默认只预览，`rviz.goal_action: start` 才会选点后开始导航。错误坐标系和非法姿态会返回错误。桥输出 nav_msgs/Path 的规划路线、实际轨迹，以及 JSON 状态；话题均可配置。它不启动 RViz。RViz 的 Fixed Frame 应与 `map_frame` 相同，TF 话题与服务配置相同。

要使用 **Publish Point**，在 `rviz` 中设置 `point_topic: /clicked_point`。在 RViz 能拾取的位置单击，例如点云中的地面点。导航使用该点在地图坐标系中的 XY，终点朝向取当前位置指向目标的方向。**2D Goal Pose** 通过拖拽指定终点朝向。两种工具都使用 `goal_action`、坐标系校验和整车净空检查。在 `/rsim/navigation2d/status` 中查看 `rviz_response` 的接收回执和 `jobs` 的执行结果。

底盘默认用 CommandMux 仲裁：`chassis` 手动通道优先，`chassis_navigation` 为导航通道。也可用 `Chassis('chassis', channel='navigation')` 连接导航通道。手动命令有效时优先执行，导航执行器丢弃被抢占阶段的预测状态；手动释放及其有界零速命令过期后，仍有效的导航任务按当前观测继续。无有效输入时调用底层执行器的 fallback，不持续刷新空闲零速租约。

导航速度回执中的 `stage: queued` 表示通道已接收，实际是否选中见底盘状态的 `selected`；手动通道等待执行回执。各级保留原截止时间，导航客户端过期时由最终执行器的看门狗停车；显式停止和退出仍发送释放。导航使用 pyrobo `LeaseExecutor(bound_to_proposal=True)` 的 `last_deadline`，使执行历史与选中提案的截止时间一致。

## 规划约束和验证

完整矩形车体及余量必须处于已知空闲区域；未知、占据、地图外和不可达目标均拒绝。原始扫描中的动态障碍无需等建图更新即可进入检查。地图校正突跳会锁止当前会话；检查定位后重启导航。静态地图与实时 SLAM 的来源选择不改变这些规则。

规划器通过 ProcessPlacement 放在独立进程。主进程 LeaseExecutor 使用最新观测验证提案，保留其原始有效期；丢包、过期、诊断互锁、取消和服务关闭都有零速路径。`footprint`、轮距、制动模型须按实际机器人配置；`motion_enabled` 与 `geometry_confirmed` 默认关闭。`max_distance: null` 仅取消起点半径限制。

DWA 默认使用 3 个线速度、7 个角速度采样和 1 秒预测，均可在 `controller` 中调整。增大搜索量会增加提案年龄，应结合控制往返耗时评估。规定方向的原地旋转只验证指定候选；导航路径仍由 DWA 选择。执行层始终独立检查最新观测、完整车体扫掠和制动过程，不延长过期提案。

导航记录位于项目根 `assets/navigation2d/`，包含输入状态、任务事件、规划/执行耗时和控制往返耗时。地图保存由独立 slam2d 命令负责，关闭导航不结束 SLAM。

```bash
python -m pytest -q examples/navigation2d/test_navigation2d.py
RSIM_TEST_NAVIGATION2D_NATIVE=1 python -m pytest -q examples/navigation2d/test_navigation2d.py -k native
```

[experiment.py](experiment.py) 是显式的仿真装配器，供原生闭环测试使用：模拟硬件、里程计、SLAM、底盘在独立进程运行，导航通过配置的 ROS 话题与 DDS 控制接口连接。生产导航入口不调用它。仿真真值仅用于碰撞和结果验收，不传给规划器。
