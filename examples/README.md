# 示例索引

示例按演示主题组织；公共设备组装、控制和模拟实现位于 `rsim/`。从仓库根目录运行 `python -m ...`，Notebook 可从各自目录打开。生成物统一写入根目录 `assets/`。

设备与应用使用各自独立的[本机 tmux 脚本](../docs/bringup.md)：底盘硬件 `control/start_hardware.sh`，控制服务 `control/start_chassis.sh`，键盘 `control/start_remote.sh`；相机、雷达、外挂 IMU、建图、ROS 查看器分别位于对应目录。脚本旁未跟踪的 `start_*.env`（或目录 `.env`）统一用 `RSIM_CONFIG` 指向本机启动 YAML；真实配置按[configs 目录约定](../configs/README.md)分类。这里的 `*.example.*` 只提供模板，应用不会自动启动硬件。

| 目录 | 内容与入口 |
| --- | --- |
| [control](control/README.md) | 解耦服务、键盘、指令客户端与本机标定 |
| components | [Notebook](components/components.ipynb)，`python -m examples.components.components` |
| mapping | [Notebook](mapping/mapping.ipynb)，`python -m examples.mapping.mapping --help` |
| [slam2d](slam2d/README.md) | RTAB ICP / 融合里程计、纯 2D 建图、已有地图定位及续建，`python -m examples.slam2d --help` |
| [navigation2d](navigation2d/README.md) | 独立地图导航，pyrobo Voronoi / RRT + DWA；Notebook / DDS CommandSink / 可选 RViz 选点、预览、暂停和继续 |
| imu | [Notebook](imu/imu_rig.ipynb)，`python -m examples.imu.imu_rig --help` |
| camera | [D435](camera/d435.ipynb)、[无 ROS 客户端](camera/dds_client.ipynb)、UVC 脚本 |
| lidar | 直接读取、进程计算、相机/雷达组合演示 |
| ros1 | `python -m examples.ros1.chassis --help` |
| prototype | [早期实验 Notebook](prototype/prototype.ipynb) |
