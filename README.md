41# T0000000000000u zibot 兔棚喂料机器人

| 目录 | 入口 |
| --- | --- |
| `docs/` | [项目需求](docs/requirements.md) · [当前样机设计](docs/prototype-design.md) · [软件架构与目录规划](docs/software-architecture.md) |
| `src/` | [ROS 2 模型和代码](src/tuzibot_description/README.md) |
| `communication/` | [兔棚照片及手绘图](communication/images/) · [料斗门动作演示](communication/lift-door-cycle.html) |
| `tests/` | [模型检查及运行方式](tests/README.md) |

[仓库协作约定](AGENTS.md) · [早期机械方案](docs/archive/mechanical/model-notes.md) · [早期需求与调研记录](docs/archive/early-openspec/changes/design-rabbit-feeding-robot-hardware/proposal.md)

## 构建与演示

在仓库根目录运行。项目级 [colcon 配置](colcon_defaults.yaml) 将构建、安装和日志放在 `.colcon/`。 [colcon 工作区默认配置](https://colcon.readthedocs.io/en/released/user/configuration.html#defaults-yaml)

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-up-to tuzibot_simulation
source .colcon/install/setup.bash

# 固定弯头竖直出料整车和康发 24 位笼组对位
ros2 launch tuzibot_description view_modular.launch.py view:=robot pose:=feeding
ros2 launch tuzibot_description view_modular.launch.py view:=cage joint_gui:=false
ros2 launch tuzibot_description view_modular.launch.py view:=feed_test pose:=lower
ros2 launch tuzibot_description view_modular.launch.py view:=feed_test pose:=upper upper_feeder:=white
# 上层 1600 mm 适配检查
ros2 launch tuzibot_description view_modular.launch.py view:=feed_test pose:=upper upper_rim_z:=1.6

# 独立查看简化底盘与轮组
ros2 launch tuzibot_description view_modular.launch.py view:=chassis

# Gazebo 中查看 1000 mm 过道的黄蓝导引线和康发笼组端面
ros2 launch tuzibot_simulation barn.launch.py aisle_width:=1.0
ros2 launch tuzibot_simulation barn.launch.py view:=cross_section

# 1000 mm 过道的图像闭环巡线，点击 Gazebo 左下角播放
ros2 launch tuzibot_simulation barn_line_follow.launch.py paused:=true
# 从另一端倒向巡线
ros2 launch tuzibot_simulation barn_line_follow.launch.py direction:=reverse color:=blue

# 完整走遍两排 48 个笼位，每排结束回同一座棚内料仓
ros2 launch tuzibot_simulation barn_mission.launch.py paused:=true
```

完整视图参数见 [ROS 2 模型入口](src/tuzibot_description/README.md)。

## 参数化兔棚规划

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select tuzibot_barn_planner
source .colcon/install/setup.bash
ros2 launch tuzibot_barn_planner barn_planner.launch.py
```

界面支持设置笼排、层数、笼位节距、过道尺寸和料站，点选起点及目的地，预览正走、倒走和转向。 [使用与 ROS 2 接口](src/autonomy/tuzibot_barn_planner/README.md)

## 双轮底盘控制

ROS 2 Humble 差速控制与 ZLAC8015D 硬件插件提供模拟、实车两个启动入口。[构建、启动和台架验证](src/hardware/tuzibot_base_hardware/README.md)

## 微信小程序调试

整车调试入口是 `ros2 launch tuzibot_bringup remote.launch.py`，默认使用模拟底盘。微信开发者工具打开 `src/apps/tuzibot_miniprogram`。[调试小程序与车端网关](src/apps/tuzibot_remote/README.md)提供构建、公网接入和实车参数说明。
