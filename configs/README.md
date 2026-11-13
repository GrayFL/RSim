# 本地配置目录

这里仅跟踪本说明。真实 YAML、环境文件、DDS XML 和设备信息不提交 Git；可分享的模板位于 `examples/`。每台机器按职责填写自己的配置。

| 路径 | 用途 |
| --- | --- |
| `runtime.env` | 本机解释器激活设置，供各启动脚本旁的环境文件 source |
| `launch/*.yaml` | 启动命令 argv、该进程的环境变量、原生 ROS 参数 |
| `control/*.yaml` | 底盘话题、安装外参、里程计与键盘模型参数 |
| `mapping/*.yaml` | 建图输入、安装外参、时间对齐与算法参数 |
| `slam2d/*.yaml` | examples 中纯 2D 里程计、RTAB 建图与已有地图定位的真实配置 |
| `navigation2d/*.yaml` | 独立导航的输入源、TF、控制服务、实测车体、运动/制动限制、任务范围与可选 RViz 桥 |
| `sensors/*.yaml` | 设备组装、几何和独立 ROS2Topic 中继配置 |
| `network/*.xml` | 本机使用的 DDS 网络 profile |

例如复制 `examples/control/chassis.launch.example.yaml` 到 `launch/chassis.yaml`，再复制 `examples/control/chassis_topics.example.yaml` 到 `control/chassis.yaml`。在 `examples/control/start_chassis.env` 中写：

```bash
source "$RSIM_ROOT/configs/runtime.env"
RSIM_CONFIG=configs/launch/chassis.yaml
```

所有脚本共用 `RSIM_CONFIG`，无需为每种设备另起配置路径变量。`runtime.env` 可填写 `RSIM_CONDA_SH` 与 `RSIM_CONDA_ENV`；已有正确环境时可以留空。环境文件是本机维护的 Bash 文件。

启动 YAML 的 `${RSIM_ROOT}` 指项目根，`${CONFIG_DIR}` 指该 YAML 所在目录；也可引用环境变量，`$$` 表示字面量 `$`。每条命令是字符串数组，保留带空格的路径，不隐式执行 shell。需要 shell 功能时显式使用 `bash -c`。环境设置不依赖同一 YAML 中其他环境键的顺序；命令可引用已经配置的环境变量。

相对的 `RSIM_CONFIG` 从项目根解析。应用配方中的相对数据库、日志、几何等路径按配方文件自身所在目录解析；移动配置时要同步修改，例如 `control/chassis.yaml` 的资产目录应写 `../../assets/chassis-controller`。

运行 `bash examples/control/start_chassis.sh plan` 检查最终命令，再用 `start` 启动。完整步骤与运动许可见[启动说明](../docs/bringup.md)。
