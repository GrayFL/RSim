# 独立启动硬件、服务和客户端

每个脚本只管理当前机器上的一个职责。硬件持续发布 ROS2 话题，控制和建图独立连接；关闭应用不会关闭硬件。脚本不执行 SSH 调度，也不自动启动其他机器或角色。

| 主机职责 | 脚本 | 内容 |
| --- | --- | --- |
| 底盘硬件 | `examples/control/start_hardware.sh` | stm32、imu、bluesea 三个独立 tmux 窗口，原生 ROS2 驱动 |
| 控制服务 | `examples/control/start_chassis.sh` | 已有 ROS 话题、EKF、可选 ICP、controller 与 DDS 控制接口 |
| 键盘客户端 | `examples/control/start_remote.sh` | pygame 窗口或一次性命令，连接已有 controller |
| 相机 | `examples/camera/start_camera.sh` | D435 共享 provider |
| 3D 雷达 | `examples/lidar/start_lidar.sh` | RobinW 共享 provider |
| 外挂 IMU | `examples/imu/start_imu.sh` | HiPNUC 共享 provider |
| 建图 | `examples/mapping/start_mapping.sh` | 已有话题、Super-LIO、RTAB-Map 与共享地图接口 |
| ROS2Topic 中继 | `examples/ros2/start_relays.sh` | 将已有 ROS 话题提供给同机的 RSim 客户端 |
| 点云预览 | `examples/ros2/start_preview.sh` | 限频、限点数及字节数的远程预览话题 |
| ROS 查看器 | `examples/ros2/start_viewers.sh` | 独立 rqt、rviz 窗口 |

## 配置入口

可提交的 `*.example.yaml`、`*.env.example` 是模板。真实配置放根目录 `configs/` 的分类目录，见 [configs 说明](../configs/README.md)。脚本旁的环境文件只选择本机环境和启动配置：

```bash
# examples/control/start_chassis.env，不提交 Git
source "$RSIM_ROOT/configs/runtime.env"
RSIM_CONFIG=configs/launch/chassis.yaml
```

读取优先级为显式 `RSIM_ENV_FILE` → 与脚本同名的 `start_*.env` → 同目录 `.env`。同一目录有多个启动器时用同名文件；只有一个启动器时可以直接用 `.env`。所有角色都使用必填的 `RSIM_CONFIG`。未找到脚本旁环境文件时，使用当前进程环境；显式指定的 `RSIM_ENV_FILE` 必须存在。显式 `RSIM_ENV_FILE` 的相对路径从调用目录解析，`RSIM_CONFIG` 的相对路径从项目根解析。

环境文件是本机维护的 Bash 文件。可在 `configs/runtime.env` 设置 `RSIM_CONDA_SH` 和 `RSIM_CONDA_ENV`，或使用已激活的 Python 环境。激活后会重新读取选定环境文件，随后启动 YAML 的 `environment` 覆盖该进程环境。

例如先复制 `examples/control/chassis.launch.example.yaml` 到 `configs/launch/chassis.yaml`，再复制 `examples/control/chassis_topics.example.yaml` 到 `configs/control/chassis.yaml`。启动 YAML 使用字符串 argv 数组，可直接记录完整 ROS 命令及参数：

```yaml
schema_version: 1
# 所有环境值及 argv 元素都写成字符串；数字需引号。
environment:
  ROS_DOMAIN_ID: "0"
commands:
  main:
    - python
    - -m
    - rsim.apps.chassis_service
    - --config
    - "${CONFIG_DIR}/../control/chassis.yaml"
    - --domain
    - "42"
```

`${CONFIG_DIR}` 是启动 YAML 所在目录，`${RSIM_ROOT}` 是项目根；其他 `${NAME}` 引用环境变量，`$$` 表示字面量 `$`。同一 `environment` 中的值不能依靠其他键的排列顺序展开；命令可以引用配置后的环境。不会隐式执行 shell、管道或命令替换，需要时明确使用 `bash -c`。底盘模板只对 BlueSea 显式使用 shell，将稳定 by-id 链接解析成短串口路径，避免厂商驱动的固定长度路径缓冲区溢出。

`commands.main` 对应单窗口，硬件使用 `stm32/imu/bluesea`，查看器使用 `rqt/rviz`。远控另有 `commands.command` 供一次性 RPC。命令行附加参数传给对应 argv；`start_remote.sh` 默认添加 `--dry-run`，只有 `--live` 才不添加。环境和 YAML 都是可信的本机启动配置，修改它们可以改变实际执行的程序。

启动命令只从 `RSIM_CONFIG` 指定的 YAML 读取；缺少该设置会直接报错。移动应用配方时同时调整其中相对于配方的文件路径，例如二级配置目录中的资产路径使用 `../../assets/`。

## 启动与停止

所有入口支持 `plan`、`start`、`run`、`status`、`attach`、`stop`。`plan` 解析 YAML 并显示最终命令，不运行设备。`start` 仅代表创建 tmux 窗口，应通过状态和真实数据确认就绪。日志统一放根 `assets/bringup/`。已有窗口不覆盖，`stop` 发送 Ctrl-C 并等待有序退出。

```bash
# 在底盘硬件主机，分别检查和启动所需设备。
bash examples/control/start_hardware.sh plan
bash examples/control/start_hardware.sh start stm32 imu
bash examples/control/start_hardware.sh start bluesea
bash examples/control/start_hardware.sh status
bash examples/control/start_hardware.sh stop bluesea

# 在控制服务主机，硬件必须已发布输入。
bash examples/control/start_chassis.sh plan
bash examples/control/start_chassis.sh start

# 在客户端主机，先核对连接和零速命令。
bash examples/control/start_remote.sh run command status
bash examples/control/start_remote.sh run command move 0
bash examples/control/start_remote.sh start
bash examples/control/start_remote.sh stop
```

IMU 的接收波特率和设备自身输出频率不同，启动模板不会发送 AT 指令重配设备。硬件窗口彼此独立，单个设备停止不影响其他窗口。

控制配方只包含话题、安装 Pose 和算法参数，不包含串口和 `start_driver: true`。新版 TopicChassisFactory 直接订阅已有 ROS 话题，不再隐式创建 ROS2Topic provider，旧 `relay_transport` 字段应移除。需要独立中继时使用 `start_relays.sh`，其提供端与客户端都须匹配当前协议。

## 实际运动与跨机配置

实际运动要求三处都显式允许：

| 层 | 配置或操作 |
| --- | --- |
| STM32 驱动 | `configs/launch/hardware.yaml` 的 `motion_enabled:=true`，重新启动 stm32 窗口 |
| controller | 启动 `start_chassis.sh` 时传 `--enable-motion` |
| 键盘 | 启动 `start_remote.sh` 时传 `--live`，窗口显示 LIVE OUTPUT |

默认模板关闭硬件运动，controller 和键盘也默认零速。服务 state 中的 `motion_enabled` 与 `hardware.motion_enabled` 分别表示两层状态；诊断还包含急停、碰撞与电机错误。不要用放宽时效保护解释或掩盖断流。

控制服务和远控 YAML 中的 LOCAL/PEER 分别填写本机和对端可达地址，远控 peer 指向控制服务主机。控制 DDS domain 默认 42，原生硬件 ROS domain 默认 0，两者独立。网络配置见[远程控制](remote-control.md)。WSLg 或 SSH 的显示环境沿用当前会话，不写死到通用模板。

两端需编译相同版本的 `rsim_stm32` 接口。跨机控制通过 Clock 服务建立单调时钟下界，传输不会延长命令有效期；驱动重启后旧实例命令被拒绝，controller 需重连。原生硬件自己的 deadman 和反馈超时保持有效。采样主机仍需系统时钟同步，命令时钟握手不能替代采样同步。

## 相机、雷达、建图和查看器

复制对应角色的启动 YAML 与环境模板到本机，再独立启动：

```bash
bash examples/camera/start_camera.sh start
bash examples/lidar/start_lidar.sh start
bash examples/imu/start_imu.sh start  # 仅外挂 IMU 所在主机
bash examples/mapping/start_mapping.sh start
bash examples/ros2/start_viewers.sh start rqt rviz
```

建图配方位于 `configs/mapping/topics.yaml`，填写已有话题、实测安装 Pose 和时间对齐；每次启动在根 `assets/mapping/` 创建独立数据库，不覆盖旧地图。建图服务不打开相机、雷达、串口或控制服务。相机 TF 子坐标系须与 body_camera 一致。

RSim 同机客户端读取共享数据；跨机器 ROS 传输不是 mmap 零拷贝。rqt/rviz 使用 ROS RMW profile，pygame 使用控制端 Cyclone DDS 配置。预览 YAML 可引用 `configs/network/` 中的专用 profile，避免把大点云原样传入带宽受限的控制网络。
