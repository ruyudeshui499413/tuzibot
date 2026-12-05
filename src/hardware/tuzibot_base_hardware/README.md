# Tuzibot 双轮底盘控制

本包通过 ROS 2 Humble 的 `hardware_interface::SystemInterface` 管理 ZLAC8015D 的两个轴。Xacro 复用现有简化底盘，并为左右驱动轮分别导出速度命令、位置反馈和速度反馈。CANopen 对象、使能时序与 SocketCAN 收发集中在驱动层，换驱动器时可沿用轮关节接口和差速控制器。

## 构建与离线启动

在仓库根目录运行。默认使用 `mock_components/GenericSystem`。

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-up-to tuzibot_base_hardware
source .colcon/install/setup.bash
ros2 launch tuzibot_base_hardware base_control.launch.py
```

| 接口 | 用途 |
| --- | --- |
| `/cmd_vel` | 车体速度命令，`geometry_msgs/msg/Twist`。与现有巡线节点兼容。 |
| `/joint_states` | 左右驱动轮关节反馈，位置用 rad，速度用 rad/s。 |
| `/diff_drive_controller/odom` | 由轮关节位置计算的里程计。 |
| `/tf` | 差速控制器发布 `odom → base_link`，模型发布底盘和轮组变换。 |

## 实车接入

启动时填入左右轮实测方向。下方命令用两个环境变量提供参数，各取 `1` 或 `-1`，使 ROS 关节正转对应小车向前。默认 CAN 接口是 `can0`，节点号为 1，本车的系统 CAN 接口设为 500 kbit/s。两轮分辨率分别用 `left_counts_per_revolution` 和 `right_counts_per_revolution` 传入，暂用 16384，右轮已做一圈位置模式台架验证。速度上限 `max_wheel_rpm` 初始设为 10 rpm。控制器几何参数采用当前模型的 490 mm 轮距和 82.55 mm 名义轮半径。

```bash
ros2 launch tuzibot_base_hardware base_control.launch.py use_mock_hardware:=false \
  left_direction:="${TUZIBOT_LEFT_DIRECTION:?填写左轮方向}" \
  right_direction:="${TUZIBOT_RIGHT_DIRECTION:?填写右轮方向}"
```

轮距和轮半径默认从展开的 Xacro 提取。实测标定后可传入米制 `wheel_separation` 和 `wheel_radius`。整车调试入口也支持这两个参数。

启动时使用 ZLAC8015D 已保存的电机和调速参数。本车在停用状态下复位后读回的参数为两轮霍尔偏移 0°（试用值）、加速和减速时间均为 10 ms、速度环 Kp 为 220、Ki 为 2500、速度平滑值为 50，CAN 通讯掉线保护 `2000:00` 为 200 ms。

`driver_acceleration_ms` 和 `driver_deceleration_ms` 默认传入 `0`，`driver_speed_kp`、`driver_speed_ki` 和 `driver_speed_smoothing` 默认传入 `keep`。台架诊断可显式覆盖对应对象 `6083`、`6084`、`201D`、`201E` 和 `2018`。插件使能前逐轴写入并读回，停用确认后恢复进入本次会话前的值。

启停与转向在[差速控制器配置](config/controllers.yaml)中调试。线加减速度和加加速度上限分别为 0.60 m/s² 和 6 m/s³，角加减速度和加加速度上限分别为 1.50 rad/s² 和 15 rad/s³。

实车启动进入 `inactive`。两轮架空并固定轮轴后，依次激活硬件组件和差速控制器。停止时先停用差速控制器，再停用硬件。

```bash
ros2 control set_hardware_component_state TuzibotBase active
ros2 control switch_controllers --activate diff_drive_controller

ros2 control switch_controllers --deactivate diff_drive_controller
ros2 control set_hardware_component_state TuzibotBase inactive
```

- 激活时检查两侧霍尔、故障、零速和驱动器通讯掉线时间，再按链路准备速度模式、将两轴目标清零，逐步使能并核对状态字。
- 工作线程独占驱动器通讯，正常控制用 100 Hz PDO，参数和诊断用 SDO。独立台架诊断与实车控制分时使用。
- 车体速度指令超时 250 ms 后，差速控制器以零为目标，按减速度限值收速。CAN 传输中断后发布 `/tuzibot/base/can_ready` 为假，每隔约 0.5 秒按接口名重新打开 SocketCAN。恢复后先清控制字和目标速度，确认停用、两轮零速、急停与报警状态，再恢复已激活组件的使能。重建编码器基准以避免断线期间的读数跳变。控制器先给出零指令，随后才接受新运动指令。
- 驱动器报警、实体急停和控制循环超时进入故障停用。驱动器掉线保护在激活前校验，实体停机行为需按装车工况实测。本包运行期间不写 EEPROM。
- 整车调试在底盘停用期间调用 `check_drive`，通过同一套 ZLAC8015D 驱动确认两轮零速和报警状态。检查只发读请求，使能仍由硬件生命周期执行。

## 验证

底盘默认用 100 Hz PDO，差速控制器与硬件循环使用 10 ms 周期。一帧 RPDO 写双轮目标 `60FF:01/02`，驱动器对应的轴控制模式为异步 `200F:00=0`。双轮位置和速度分别由两帧 TPDO 反馈。参数配置、状态检查、电流电压和停用确认通过 SDO。任一路 TPDO 超时后，硬件撤销就绪并按现有流程清零、停用和重新连接。

PDO 映射在双轴停用时临时配置并读回，停用后恢复原映射。蓝牙整车入口默认也使用 100 Hz 控制定时器。对照验证可显式选择 `can_mode:=sdo`。 [100 Hz 实车通信记录](../../../tests/results/base-pdo-100hz-2026-12-05.md)

```bash
colcon test --packages-select tuzibot_base_hardware
colcon test-result --verbose
```

通过虚拟 CAN 运行实际底盘插件和控制器的方式见 [测试入口](../../../tests/README.md#底盘硬件接口)。


## 蓝牙遥控速度档

[蓝牙调试入口](../../apps/tuzibot_remote/README.md#蓝牙遥控)按车端最高挡向底盘传入 25、60 或 120 rpm 的轮速上限。标准差速控制器把前进、后退、转向分别限制在 1.0 m/s、0.5 m/s、0.85 rad/s。任一轮超过轮速上限时，硬件接口在转为整数 rpm 前同比例缩小两轮给定，以保持转弯曲率。加减速由 ZLAC8015D 执行，实车制动距离以带载测量为准。
