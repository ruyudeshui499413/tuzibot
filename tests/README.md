# Tuzibot 模型验证

在仓库根目录加载 ROS 2 Humble 后运行。测试代码和现场数据、截图、日志及参数放在此目录。每个结果写清使用的模型、姿态和输入范围。

```bash
source /opt/ros/humble/setup.bash
python3 tests/check_prototype_layout.py
python3 tests/check_modular_fit.py --aisle-width 0.8
python3 tests/check_feeder_access.py --aisle-width 0.8 --json
```

| 脚本 | 覆盖范围 |
| --- | --- |
| [`check_prototype_layout.py`](check_prototype_layout.py) | 低底盘、轮组、电池和提升。核对黄蓝导引线、前后巡线相机、康发笼组和固定弯头。检查下层圆筒隔板到筒壁和料盘的几何连续性，以及 800 mm 过道居中、车身横倾 0° 与 ±1.25° 时圆筒 A、B 和上层方盒的伸出和刚性净空。 |
| [`check_modular_fit.py`](check_modular_fit.py) | 早期称重料匣方案，检查伸出和落料。 |
| [`check_feeder_access.py`](check_feeder_access.py) | 早期旋转伸缩导槽方案，含碰撞检查的反例。 |

构建并加载 `.colcon/install/setup.bash` 后，后两项也可按 `ros2 run tuzibot_description <脚本名>` 运行。结果用于样机设计评审，现场验收状态见 [样机设计](../docs/prototype-design.md#验证状态)。

[兔棚视觉巡线仿真](barn-line-follow.md)记录运行方式、前后相机工况和 Gazebo 位姿。

[逐笼与回仓完整演示](barn-feeding-mission.md)记录双排兔棚的逐笼顺序和补料结果。

## 底盘硬件接口

在仓库根目录加载 Humble 和当前工作区后运行。这里使用简化底盘 Xacro、实车版插件和虚拟 CAN 上模拟的 ZLAC8015D。虚拟 CAN 检查覆盖启动停用、差速给速、方向映射、限速、反馈里程计、指令超时、正常停用和驱动器报警。模拟应答中断后，核对首次恢复写入先停用，持续发送的旧非零速度被拦截，发出零速后才接受新动作。Linux 需支持 vCAN 和用户网络命名空间。

```bash
ROS_DOMAIN_ID=161 ROS_LOCALHOST_ONLY=1 unshare -Urn bash -c '
  ip link set lo up &&
  ip link add vcan_tuzi type vcan &&
  ip link set vcan_tuzi up &&
  python3 tests/check_base_control_vcan.py'
```

## 小程序远程调试

在 Humble 和当前工作区已加载的终端运行 `python3 tests/check_remote.py`。测试使用隔离 ROS 域、`GenericSystem` 模拟差速底盘、本机 HTTP 中转和合成 RGB 相机帧。核对遥控权限、双轮反馈、速度上限、松手、续约过期、服务断联后停止、恢复后补传和拒绝旧动作，以及标准规划节点和 JPEG 抓图。属于软件联调，实车制动与手机公网时延按现场条件另测。

在独立 ROS 域运行 `python3 tests/check_imu_reconnect.py`，用两路伪串口先后提供 WIT 数据。测试覆盖持续无有效帧后重新打开原设备，以及拔插导致设备变更后的新帧发布。


## 蓝牙与高速档

`python3 tests/check_ble.py` 在本机 BlueZ 注册广播，使用 ROS 2 模拟差速底盘验证接收端、最高挡、松手、换向联锁、无线失联、命令过期和公网速度请求互斥。测试从接收端注入认证帧，验证蓝牙详细状态与旧帧兼容，并注入 BlueZ 所有者变更检查广播恢复。加 `--without-bluez` 可单独验证车端控制帧和模拟底盘。运行 `node tests/check_ble_client.js` 验证手机端状态帧解析和缓存地址失效后回扫。手机射频链路另做实测。

[架空 S 曲线启停初测](results/base-s-curve-stand-2026-12-05.md)记录实车 0.2 m/s 档的双轮反馈、松手停稳与换向时序。
[停车参数对照](results/base-stop-tuning-2026-12-05.md)记录六组参数的收尾轮速、停稳时间和供电反馈。

在上面的虚拟 CAN 命令末尾给 `check_base_control_vcan.py` 加 `--fast-profile`，用真实底盘插件验证标准控制器的限速和启动加速度限制、直行 116 rpm 目标、转弯时按 120 rpm 轮速上限同比例缩放、指令超时和故障停用。

加 `--pdo` 可用默认节点 1 和模拟的 200 ms 掉线保护验证 100 Hz RPDO 给定和双路 TPDO 反馈。检查默认启动沿用驱动器调速参数、两轮符号、位置反馈、清零读回、单路反馈中断后停用、映射恢复及重连后拒绝旧指令。两个选项可同时使用。 [停用状态的实车 PDO 通信测试](results/base-pdo-100hz-2026-12-05.md)
