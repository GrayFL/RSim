# 纯 2D 里程计、建图与已有地图定位

本目录在 examples 内组合 RSim 的 `Component / Signal / Runtime`，使用 RTAB-Map 的 ICP 前端和 SLAM 后端。轮速、IMU 与 ICP 位姿的融合沿用 `robot_localization` EKF。只需水平 2D 激光、轮里程计和可选 IMU；没有相机、3D 雷达或 Super-LIO 依赖，也不启动硬件或发送速度命令。

| 模式 | 行为 | 主要输出 |
| --- | --- | --- |
| `odometry --estimator icp` | RTAB ICP 匹配局部扫描地图；轮里程计提供初值和扫描去畸变 | 局部 odom |
| `odometry --estimator fused` | 上述 ICP 位姿与轮速、IMU 在 EKF 中融合 | 融合 odom |
| `mapping` | 选定 odom 与同一份 scan 输入 RTAB，全局建图与位姿图优化 | 数据库、2D 栅格、地图位姿 |
| `localization` | 加载已有数据库，在固定地图中定位，不增加地图节点 | 地图位姿、`map → odom` 校正 |
| `mapping --resume` | 从已有数据库的副本继续 SLAM、扩展地图 | 新的数据库与地图 |

`icp` 不运行 EKF，也不读取 IMU，但仍需要轮里程计覆盖整帧扫描时间。它不是完全无运动先验的激光里程计。`estimator` 只影响独立 `odometry` 模式。建图和定位只使用配置中的外部 `sources.odom`，不会启动 ICP 或 EKF。

## 配置与启动

需要匹配 Python 的 ROS 2 环境、`rtabmap_odom`、`rtabmap_slam`、`rtabmap_msgs`、`robot_localization`、RSim 的配置/位姿依赖。输入发布器应已启动；同一命名空间只能有一个提供端。建图/定位仅需 RTAB SLAM；独立 odometry 模式才需要 ICP/EKF。

从项目根目录准备本机配置：

```bash
mkdir -p configs/slam2d configs/launch
cp examples/slam2d/slam2d.example.yaml configs/slam2d/robot.yaml
cp examples/slam2d/slam2d.launch.example.yaml configs/launch/slam2d.yaml
cp examples/slam2d/slam2d.env.example examples/slam2d/start_slam2d.env
```

修改真实 YAML 中的话题、安装外参、机身遮挡角区和算法参数。示例安装位置没有硬件含义；旋转四元数为 xyzw。角区单位为弧度，遮挡处保留为 NaN，不能作为空闲空间清除。输入必须保留采样时间、正确坐标系及 `LaserScan.time_increment`。跨主机时需同步系统时钟。

`start_slam2d.env` 或同目录 `.env` 使用统一的 `RSIM_CONFIG` 选择启动 YAML，可 source `configs/runtime.env` 激活本机解释器。YAML 中相对路径按该配置文件位置解析；CLI 数据库路径按当前工作目录解析。`--check` 不启动 ROS、不创建运行目录；`plan` 只展示启动命令。

```bash
python -m examples.slam2d --config configs/slam2d/robot.yaml --check
bash examples/slam2d/start_slam2d.sh plan --mode mapping

# 前台运行；Ctrl-C 正常关闭并保存。也可用 start / status / attach / stop。
bash examples/slam2d/start_slam2d.sh run --mode odometry --estimator icp
bash examples/slam2d/start_slam2d.sh run --mode odometry --estimator fused
bash examples/slam2d/start_slam2d.sh run --mode mapping
```

每次启动打印新的 `assets/slam2d/<session>/` 目录。`--duration 30` 可限制包括启动阶段在内的总运行秒数。输出包括：

- `recipe.json`、`status.jsonl`、`summary.json`：配置、输入年龄、ICP/SLAM 处理状态与轨迹快照。
- odometry 模式生成 ICP/EKF 日志；建图/定位模式只生成 `rtabmap.log`。
- `rtabmap.db`：RTAB 数据库，正常退出时保存，用于后续定位或续建。
- `map.pgm`、`map.yaml`：可供 Nav2 使用的三值栅格；`grid.npz` 保留原始占据值、分辨率和原点。它们在退出时导出，运行中可订阅地图端口。

数据库必须含有效地图节点。示例从不传 `-d` 删除旧地图；加载时用 SQLite 备份到新会话，定位和续建都不改源文件。实时地图由新会话持有。不要把 PGM/YAML 当作 RTAB 数据库输入。

续建会先以定位模式启动，接受旧图匹配，并等 RTAB 处理到本轮里程计离开零位姿后，才调用 `set_mode_mapping` 服务。静止在启动原点时继续定位，避免 RTAB 把零位姿判为里程计重置而丢失旧图连接。`status.mapping_enabled` 表示模式切换完成，`resume_connected` 表示原生位姿图已经包含新旧节点之间的约束；切换后超时未连接会报错。没有人工位姿偏移或外加约束。

## 使用已有地图

纯激光环境匹配需要合理的位置先验，不能把输入初始位姿或数据库加载成功当作已定位。`--initial-pose X Y YAW_DEG` 指机器人开始运行时在原地图中的位置和朝向；新启动的局部 odom 仍从本次会话原点开始。

```bash
# 将 <saved-session> 换成建图退出后打印的实际目录。
bash examples/slam2d/start_slam2d.sh run --mode localization \
  --database assets/slam2d/<saved-session>/rtabmap.db --initial-pose 0 0 0

# 若需要继续增加地图节点：
bash examples/slam2d/start_slam2d.sh run --mode mapping --resume \
  --database assets/slam2d/<saved-session>/rtabmap.db --initial-pose 0 0 0
```

上面的零位姿仅适用于回到原建图起点。外参、扫描方向和地图尺度应与建图时一致。定位阶段也可通过 `<prefix>/initialpose` 发布 `PoseWithCovarianceStamped` 更新初值。`status.ready` 只表示里程计和扫描输入就绪；`status.backend.matched` 表示最近一次后端更新找到回环或邻近匹配，`match_age_s` 表示距上次匹配多久，它不是经过标定的置信度。`map_pose` 可能只是当前先验加里程计预测，需要结合匹配状态和其 covariance 元数据判断。限时运行结束时，定位未匹配或续建未连接会报告未完成，记录在 `summary.json`。

全局校正不会反馈进局部 EKF。控制可以使用连续的 `.pose` / `.odometry`，地图任务使用 `.map_pose` 与 `.map_to_odom`；不能用有回环跳变的地图位姿替代局部控制反馈。

## 栅格地图如何更新

RTAB 为选中的扫描节点生成局部占据栅格：有效回波的端点提供障碍证据，雷达到端点之间的射线提供空闲证据，未观测区域保持未知。各节点的栅格按优化后的地图位姿合成全局地图；回环修正位姿后，已有栅格的位置也可能改变。障碍物不是永久画上去的：后续空闲观测会降低该处的占据概率。

本例保留 `map_always_update: true`，让最新扫描在没有新增节点时也能更新地图，同时默认关闭两种未知空间填充：

```yaml
Grid/Scan2dUnknownSpaceFilled: "false"
map_empty_ray_tracing: false
```

前者控制节点局部栅格，后者控制最新扫描的临时栅格。仅关闭前者仍不够：`map_empty_ray_tracing: true` 会在临时栅格生成时覆盖它，在缺失方向补射线至 `Grid/RangeMax`，可能出现圆形空闲区并清除旧障碍。机身遮挡的 NaN、无回波和有效命中应保留区别；不能仅凭没有回波就认定该方向直到最大距离都可通行。关闭补射线仍会正常标记有效回波之前的空闲空间。

RTAB-Map 0.23.7 的 `map_empty_ray_tracing` 在 MapsManager 初始化时读取，修改 YAML 后需重启建图；单独调用 `ros2 param set` 或 `update_parameters` 不能让内部该开关生效。退出前正常保存当前会话；旧导出栅格可能已包含误清除区域，修改配置不会直接修复它。复测可新建会话，保留原数据库，或基于原数据库另行验证重建结果。

实现参照 [MapsManager](https://github.com/introlab/rtabmap_ros/blob/ros2/rtabmap_util/src/MapsManager.cpp) 与 [RTAB 占据栅格](https://github.com/introlab/rtabmap/blob/master/corelib/src/global_map/OccupancyGrid.cpp)。

## 在 RSim 中组合

```python
from rsim import Runtime
from examples.slam2d.config import Recipe, prepare_session
from examples.slam2d.pipeline import build

recipe = Recipe.from_config("configs/slam2d/robot.yaml")
directory = prepare_session(recipe)
graph = build(recipe, directory)
# 建图/定位可注入：build(..., sources={"odom": estimator.odometry, "scan": laser.scan})
# 独立 odometry 模式可注入 wheel/scan/imu。

async with Runtime(graph):
    pose = await graph.pose.get(timeout=30)
    status = await graph.status.get()
```

命名端口为 `scan / odometry / pose / grid / map_pose / map_to_odom / status / commands`，另有 `command` 写端口。独立里程计模式增加 `icp_odometry`，不产生地图端口数据；建图/定位不创建 ICP。正式 `inputs` 和依赖边保留 Runtime 生命周期、故障传播与时间戳。

地图输出默认位于 `/rsim/slam2d/map`、`/rsim/slam2d/localization_pose`。未修改的原生 odom 保持原话题，只有适配后的输入才发布到 `/rsim/slam2d/odom`。TF 默认单独位于 `/rsim/slam2d/tf` 和 `/rsim/slam2d/tf_static`，连接配置的 map、odom、车体和雷达帧。RViz 需要相同的 TF remap，并将 Fixed Frame 设为配置的地图帧（例 `map_2d`）：

```bash
rviz2 --ros-args -r /tf:=/rsim/slam2d/tf -r /tf_static:=/rsim/slam2d/tf_static
```

## 验证

```bash
python -m pytest -q examples/slam2d/test_slam2d.py
RSIM_TEST_SLAM2D_NATIVE=1 python -m pytest -q examples/slam2d/test_slam2d.py
```

原生验证在独立 DDS domain 和 localhost 上运行，注入带时间的模拟扫描、轮速和 IMU，不连接执行器。覆盖 ICP、融合建图、从不同位置和朝向加载匹配、固定地图节点数、续建等待初始运动、新旧节点之间的约束及源数据库不变。它验证运行链路和持久化，不代表真实环境的定位精度、回环可靠性或长期性能验收。

RTAB 参数参照[官方 2D scan 示例](https://github.com/introlab/rtabmap_ros/blob/ros2/rtabmap_demos/launch/turtlebot3/turtlebot3_scan.launch.py)。当前只支持 ROS 系统时间；不将 bag 的旧时间戳直接送进实时新鲜度检查，可在源端明确重定时后回放。

## 外部输入与 RSim 控制

`mapping/localization` 只连接 `sources.scan`、`sources.odom` 和配置中的 TF。未修改的原生 ROS 输入直接供 RTAB 订阅，不再经过 Python 重发布；只有来自 RSim Signal 或经过角区过滤的数据才在原生算法边界编码。原生输入同时可以作为本地 Signal 供诊断或其他消费者使用。

`odom_frame` 必须与所选 odom 的 frame_id 相同。例如底盘 `EKF_ICP` 同时输出 `/rsim/chassis_odometry/filtered` 和 `/rsim/chassis_odometry_icp/filtered`，建图可选择后者，底盘控制仍选择前者。每套算法的 prefix、帧名和控制服务名应互不冲突。

`tf.topic/static_topic` 指定 RTAB 使用的 TF 话题。默认边界发布选中 odom→base_footprint 和实测雷达安装变换；已有提供端发布这些变换时，将 `publish_odometry/publish_mount` 置为 false，避免同一边有多个发布者。RTAB 自己发布 map→odom。

建图服务开放 `command` CommandSink，使用 `command_service.name/transport` 配置 DDS 通道。它包装 RTAB 原生 **service**，不是 ROS 话题：

```python
from rsim import Runtime
from rsim.devices import CommandDevice

slam = CommandDevice('slam2d', outputs=('status', 'commands'),
                     transport={'domain_id': 42})
async with Runtime(slam):
    saved = await slam.execute({'op': 'save'})
    print(saved)  # completed/failed，以及服务端数据库、PGM/YAML 路径
    # await slam.execute({'op': 'pause'})        # 暂停 SLAM 处理
    # await slam.execute({'op': 'resume'})       # 继续处理
    # await slam.execute({'op': 'localization'}) # 固定地图、继续定位
    # await slam.execute({'op': 'mapping'})      # 恢复更新地图
```

也可 `await slam.command.set({'op': 'save'}, ttl=1.)` 立即取得 job 标识，再发 `{'op':'result','job':...}` 查询。`send()` 接受 JSON 文本。请求与结果直接走 DDS JSON，无共享内存文件依赖。长操作的超时不会自动重试，以免重复执行已到达原生端的请求。

`save` 先暂停 RTAB，调用其 `backup` 刷新内存、备份并重新加载数据库，再保存到本会话的独立 `snapshots/<job>/`；同目录导出 PGM/YAML 和完整 grid.npz。此前正在处理时会恢复处理。返回路径属于服务端主机。保存会短暂中断 SLAM，操作前应暂停依赖它的导航；不调用底盘运动接口。`pause` 与 `localization` 含义不同，暂停期间不会把无后端更新误判为失联。

正常结束 CLI 仍会关闭数据库并导出最终栅格。已加载的原数据库始终只读，续建和保存均作用于新会话。原生 `publish_map` 只是重新发布地图消息，不是保存命令。
