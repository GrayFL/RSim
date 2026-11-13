# 底盘控制示例

完整接口与参数说明见 [控制文档](../../docs/control.md)。

先在硬件主机运行 [start_hardware.sh](start_hardware.sh)，再在控制服务主机运行 [start_chassis.sh](start_chassis.sh)，最后在键盘主机运行 [start_remote.sh](start_remote.sh)。三者独立；将同目录的环境模板复制为脚本旁的 `start_*.env`，统一用 `RSIM_CONFIG` 指向 `configs/launch/` 下的启动 YAML。控制服务连接已有 ROS 话题，可选 EKF 或 EKF_ICP，默认禁止非零运动。详见[启动说明](../../docs/bringup.md)。

原生 ROS 话题接入使用 [chassis_topics.example.yaml](chassis_topics.example.yaml) 组装轮速＋完整姿态 IMU，可选择加入 2D ICP；[native_chassis.ipynb](native_chassis.ipynb) 提供连接已有硬件的零速示例，详见 [里程计说明](../../docs/odometry.md)。内部直接使用 ROS 信号，最终服务与以下客户端接口一致。

跨机器客户端使用 [DDS 配置模板](cyclonedds.remote.xml)；双端环境变量、WSL 输入与端口配置见 [远程控制说明](../../docs/remote-control.md)。

1. 在驱动环境执行 `python -m rsim.apps.chassis_service --simulate --enable-motion`。
2. 将 [keyboard.example.yaml](keyboard.example.yaml) 复制到根目录 `configs/control/keyboard.yaml`。
3. 在客户端环境执行 `python -m rsim.apps.keyboard_control`，或打开 [键盘面板](keyboard.ipynb)。
4. [指令客户端](commands.ipynb) 演示跨环境的 `move` / `rotate` 与 Pose 历史访问。

独立小窗口可直接运行 `python -m rsim.apps.keyboard_control --input pygame --config examples/control/keyboard.example.yaml --dry-run`。支持 WSLg 或 SSH X 转发、真实组合键、失焦制动，并显示模型速度、转向和 Pose。断线时保留窗口并自动重连；恢复后须松开按键再重新按下，不会恢复旧运动。字体默认 `Inconsolata,Sarasa Mono SC`；见 [pygame 面板说明](../../docs/control.md#pygame-窗口)。

SSH 中 CLI 自动使用终端输入，也可显式指定 `--input terminal`。不需回车，空格制动，Esc/Q/Ctrl-C 退出。终端没有松键事件，默认按字符重复和 0.18 秒期限推断松开；完整多键按下/松开使用桌面上的 `--input pynput`。Notebook 面板仍使用 kernel 桌面的 pynput。

接实机时，用 `--config configs/control/chassis.yaml` 替换 `--simulate`；省略 `--enable-motion` 并使用客户端 `--dry-run` 可只发零速。

[local_chassis.ipynb](local_chassis.ipynb) 用于驱动侧标定、组装与直接零速检查，配置模板是 [local_chassis.example.yaml](local_chassis.example.yaml)。对应脚本：`python -m examples.control.local_chassis configs/control/local_chassis.yaml`。

[chassis_motion.ipynb](chassis_motion.ipynb) 使用 `pyrobo.rsim.drivers.MemoryChassisFactory` 的有限力模型演示相对运动与真值 Pose；可选实机单元格连接已有话题，只发零速。旧理想噪声模拟器已退役。
