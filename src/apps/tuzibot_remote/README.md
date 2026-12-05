# 兔车调试小程序

小程序项目位于 [tuzibot_miniprogram](../tuzibot_miniprogram/project.config.json)。调试网关可运行在开发笔记本或 RK3588S 上。车端主动通过 HTTPS 连接中转，小程序经微信云托管读取状态、下发试验请求。每个中转实例服务一台车。

## 用模拟底盘联调

在仓库根目录加载 ROS 2 Humble，构建后运行网关和中转。测试凭据保存到当前用户的运行时目录。

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-up-to tuzibot_bringup --symlink-install
source .colcon/install/setup.bash

umask 077
secret_file="${XDG_RUNTIME_DIR:-/tmp}/tuzibot-remote-demo.env"
if [ ! -f "$secret_file" ]; then
  python3 -c 'from secrets import token_urlsafe as key; print("export TUZIBOT_DEVICE_KEY=" + key(32)); print("export TUZIBOT_OPERATOR_KEY=" + key(32))' > "$secret_file"
fi
source "$secret_file"
ros2 run tuzibot_remote relay
```

另开终端运行模拟底盘、规划器和网关。ROS 域号用独立值，避免发现正在运行的实车节点。

```bash
source /opt/ros/humble/setup.bash
source .colcon/install/setup.bash
source "${XDG_RUNTIME_DIR:-/tmp}/tuzibot-remote-demo.env"
export ROS_DOMAIN_ID=91 ROS_LOCALHOST_ONLY=1
ros2 launch tuzibot_bringup remote.launch.py
```

在微信开发者工具导入 `src/apps/tuzibot_miniprogram`。连接设置里填本机联调地址 `http://127.0.0.1:8080` 和运行时文件中的操作密钥。开发者工具中本机 HTTP 受域名检查限制时，临时关闭调试期间的请求域名校验。真机公网测试使用云环境和服务名。

## 公网

1. 用 `src/apps/tuzibot_remote` 为构建上下文，在与小程序关联的微信云托管环境创建 `tuzibot-relay` 服务，使用仓库提供的 Dockerfile，容器端口 8080。健康探测路径为 `/health`。将最大实例数设为 1，保持同一实例处理遥控租约。临时联调可将最小实例数设为 0。
2. 在容器环境变量中设置两枚至少 24 字符且不同的随机密钥 `TUZIBOT_DEVICE_KEY` 和 `TUZIBOT_OPERATOR_KEY`。开启车端所需的 HTTPS 公网入口。中转分别校验车端与手机请求的密钥。
3. 在车端给网关进程设置 `TUZIBOT_RELAY_URL` 为中转 HTTPS 地址，同时提供 `TUZIBOT_DEVICE_KEY`。小程序预设当前公网环境和服务名。首次打开时在小程序中扫描电脑生成的绑定码，之后自动连接。其他环境仍可从设置手动连接。
4. 手机可以使用自己的移动网络。先接模拟底盘，在手机确认路线、抓图和松手停车，再测试实车。

首次绑定时，运行 `ros2 run tuzibot_remote pair` 生成一次性二维码。该命令读取本机的 `~/.config/tuzibot/cloud-relay-prod.private.json`，其中需配置 `relay_url` 和 `TUZIBOT_OPERATOR_KEY`。配对码有效期 15 分钟，扫描一次即失效。实例休眠或重启后可重新生成，手机之前保存的连接凭据继续可用。

调试程序在中转实例内保存当前状态、短期任务结果和遥控租约。实例重启清空现有租约。断网期间车端在进程内保留最近 24 条采样，恢复后回传。手动保存的试验记录和截图留在当前手机或模拟器。

## 实车和 Gazebo

- 实车入口为 `ros2 launch tuzibot_bringup remote.launch.py mode:=hardware`，按 [底盘接口说明](../../hardware/tuzibot_base_hardware/README.md#实车接入) 填入两轮方向、CAN 接口和节点号。初始为停用。现场台架确认轮向、供电、物理急停和机械制动后，在本机启动时指定 `enable_drive:=true` 并按底盘入口启用硬件和差速控制器。
- 遥控与巡线使用独立速度入口。遥控入口的差速控制器仅订阅 `/tuzibot/remote/cmd_vel`，与常规 `/cmd_vel` 的发令程序分开。手机按住时续约，速度上限为 0.07 m/s、转速上限为 0.25 rad/s。车端计时、过期或断联归零，既有底盘控制器还有 250 ms 指令超时。页面的停止按钮对应软件停止，实体急停独立。
- 用 `mode:=gazebo` 汇总已有 Gazebo 巡线图和里程计。实际相机使用 `front_topic`、`rear_topic` 和 `guide_topic` 指向 ROS 2 的 RGB8 或 BGR8 图像话题。Gazebo 执行已有巡线演示，遥控链路用模拟差速底盘验证。
- [离线验证入口](../../../tests/check_remote.py) 覆盖授权、过期请求、模拟双轮反馈、停止、规划和 JPEG 抓图。

## 蓝牙遥控

笔记本或车端电脑用 BlueZ 广播 `Tuzibot` BLE GATT 服务。小程序绑定后会领取并缓存蓝牙凭据。现场在「遥控」页选「蓝牙」，点击「连接兔车蓝牙」，连接成功后默认 0.2 m/s。手机保持前台，按住方向键发送控制帧，松手发零速。认证短帧带会话标识和递增序号，0.30 秒收不到有效控制帧时车端清零，重连后重新按住才会走。

手机的蓝牙遥控页直接显示车端回传的左右轮速、车速、里程计和报警状态。再次连接时先试上次的蓝牙地址，失败后重新扫描。BlueZ 进程重启或广播被移除时，网关清掉当前遥控会话，并重新注册服务。旧版小程序仍可读取原有的短状态帧。

模拟底盘入口，按需关闭公网中转线程：

```bash
ros2 launch tuzibot_bringup remote.launch.py transport:=ble ble_max_speed:=1.0 relay_enabled:=false
```

沿用前文的车端密钥设置。需要和手机公网绑定的蓝牙凭据配合时，车端应使用同一个云服务配置的 `TUZIBOT_DEVICE_KEY`。实车入口使用 `mode:=hardware transport:=ble`，按底盘说明填写实测轮向，默认最高挡为 0.2 m/s。完成停车测试后可在车端启动时指定 `ble_max_speed:=0.5` 或 `ble_max_speed:=1.0`。实车硬件和控制器仍由现场操作启用。

三挡对应 ZLAC8015D 的轮速上限 **25、60、120 rpm**。按模型轮径，1.0 m/s 直行约需 116 rpm。倒车三挡的限速为 0.2、0.5、0.5 m/s，原地转向三挡为 0.45、0.65、0.85 rad/s。网关发送该档位的车体速度目标，标准差速控制器限速并换算双轮给定，驱动器执行加减速。方向或挡位变更时先下发零速，双轮速度反馈的绝对值连续 0.20 s 不超过 0.02 rad/s 后再施加新速度。

正常松手、停止键、触摸取消、蓝牙断连和续约超时均清零速度目标。蓝牙模式下公网仍可用于查看和规划，车端拒绝公网速度请求。

用 `driver_acceleration_ms` 和 `driver_deceleration_ms` 配置驱动器曲线，设为 `0` 时使用驱动器原值。实车蓝牙最高挡为 0.2 m/s 时，减速参数自动选择 35 ms。驱动器参数在使能前设置，停用确认后恢复进入本次测试前的值。旧版带软件曲线的停车数据可作为对照，新链路的点按转向、启停和制动距离待配重验证。[旧版停车参数对照](../../../tests/results/base-stop-tuning-2026-12-05.md)

实车蓝牙页提供「驻车」和「解除驻车」。操作前需等两轮停稳。底盘通过原 CAN 线程切换并读取 ZLAC8015D 的驻车模式 `2026:04`，切换确认后回传界面。驻车期间底盘屏蔽非零轮速指令，解除后需要重新按住方向键。参数变更在本次驱动器上电期间保留，程序不执行 EEPROM 保存。驻车保持能力以实车实测为准。

### 样机开机调试

开发笔记本使用 [tuzibot-phone-debug.service](../../tuzibot_bringup/systemd/tuzibot-phone-debug.service)。用户服务启用 linger 后随系统启动，读取 `~/.config/tuzibot/phone-hardware.json` 和既有中转配置。配置按 USB 的稳定设备路径识别 CANable 和 IMU，沿用系统的 `can0-auto.service` 及 BlueZ。ROS 域为 167，DDS 限于本机。样机遥控使用 50 Hz SDO，100 Hz PDO 作为选用的验证入口。最高挡由本机配置的 `ble_max_speed` 指定。

开机后网关广播蓝牙、接收 IMU，底盘保持停用。已有绑定的手机在遥控页连接「兔车蓝牙」后，车端确认驱动器应答和双轮零速，再启用底盘及差速控制器。手机在驱动器通电前连接时，页面会等待就绪。只有就绪后的新方向键操作才发速度。蓝牙断连和续约超时沿用原停车路径。

```bash
systemctl --user status tuzibot-phone-debug.service
journalctl --user -u tuzibot-phone-debug.service -b
systemctl --user stop tuzibot-phone-debug.service
```

## 串口 IMU

使用 WIT 标准 TTL 输出时，为调试启动命令加 `imu_port:=/dev/serial/by-id/<适配器>`、`imu_baud:=115200` 和 `imu_x_direction:=front`。安装 +Z 朝上，+X 朝向按实车填写 `front`、`left`、`rear` 或 `right`。驱动器在 `/imu/data` 发布 `sensor_msgs/msg/Imu`，对齐后 `imu_link` 的原点仍在传感器，轴向为 X 前、Y 左、Z 上。未指定朝向时用 `imu_sensor` 发布原始轴数据。姿态保留车辆倾斜，航向采用模组自身的参考。

小程序遥控页显示姿态、三轴角速度和三轴加速度。蓝牙下约每秒刷新 4 次，数据过期显示等待。IMU 读数用于调试展示，底盘里程计仍使用轮编码器。

使用 USB 串口的稳定设备路径。拔插、读取错误或连续 0.75 秒没有完整有效帧时，IMU 节点关闭旧句柄并每秒尝试重新打开。运行中的 CAN 断线会清除遥控动作；底盘确认恢复后，在手机重新按住方向键开始新动作。

## 供电显示

遥控页支持蓝牙及公网供电状态。驱动器接入后上报母线电压及两轮转矩电流，分别读取 ZLAC8015D 的 `2035:00` 和 `6077:03`。转矩电流有方向符号，反映电机驱动。电池总电流由接入 `/battery_state` 的 BMS 或电流计提供，缺失时显示待接入。

当前 7 串电池在停轮、驱动器低电流连续 2 秒后，按 23.8–29.4 V 提供电压参考百分比，运行时保留本次估算。BMS 上报的有效电量优先。该估算用于观察显示，实际续航及电池限流需用实测。

## 手机地图

在「地图 → 配置棚舍」选择主料仓所在的棚头过道口，填写规格后生成地图。配置保存在本机，无需车端在线即可生成和点选。计划请求仍发送到 ROS 2 规划器。手机默认将主料仓泊位前方的棚头横道位置作为待机点，车头指向棚尾。

「当前位置」接收 `/tuzibot/localization/pose` 的 `geometry_msgs/msg/PoseStamped`。定位节点应以当前棚舍的 `map` 坐标系发布带有效时间戳的车体位姿。网关仅转发 0.75 s 内的定位。软件联调使用 `node tests/check_barn_map_client.js` 和 `python3 tests/check_remote.py`。
