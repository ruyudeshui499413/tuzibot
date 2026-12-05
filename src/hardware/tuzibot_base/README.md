# 底盘反馈与驱动适配

当前实现面向单右轮通信检查。ROS 2 节点使用统一的轮反馈接口，ZLAC8015D 的对象字典在厂家适配模块中，Linux SocketCAN 单独处理帧传输。换驱动器时可保留 ROS 2 诊断入口，由新的适配模块实现反馈接口。速度采用 rad/s，编码器计数和驱动器符号保持原始值。

默认使用离线样例。

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select tuzibot_base
source .colcon/install/setup.bash
python3 tests/check_zlac_feedback.py
ros2 run tuzibot_base wheel_diagnostics
```

反馈发布在 `/diagnostics`。离线样例的硬件标识为 `mock`。首次实物联调由操作者确认上电时机。厂家手册给出的默认配置是经典 CAN 500 kbit/s、CANopen 节点 1，现场以驱动器实际设置为准。适配器先在驱动断电时确认其 USB 枚举和 Linux CAN 接口。操作者确认上电后，读取右轮状态、故障、原始计数与速度。

| CANopen 对象 | 用途 |
| --- | --- |
| `6041:00` | 组合状态字，高 16 位对应右轮 |
| `603F:00` | 最近故障，高 16 位对应右轮 |
| `6064:02` | 右轮实际位置，有符号计数 |
| `606C:02` | 右轮实际速度，有符号，原始单位为 0.1 rpm |

该入口仅发送上述四项 SDO 读取请求。实车双轮控制、方向标定、速度限制和断通信停机验证属于后续台架工作。

资料见 [CANopen 快速上手](<../../../communication/shouce/ZLAC8015D CANopen通信快速上手说明Version 1.01-20241212.pdf>) 和 [驱动器用户手册](<../../../communication/shouce/ZLAC8015D伺服轮毂驱动器用户手册Version 1.03-20241212(1).pdf>)。
