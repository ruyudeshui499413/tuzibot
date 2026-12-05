# 兔棚视觉巡线仿真

以下 800 mm、0.16 m/s 结果为旧版单色偏置相机记录。

环境为 ROS 2 Humble、Gazebo Fortress 6.18、康发双排兔棚和 800 mm 过道。底盘采用 950 × 560 mm 简化模型、6.5 英寸驱动轮和 490 mm 轮距。脚轮用低摩擦球形接触近似随动。前后虚拟相机离地 65 mm，光轴偏离竖直 38°，水平视场 100°。黄线宽 30 mm。起步横向偏差为 28 mm，车体相对过道的起步航向角幅值约 2.01°，目标速度为 0.16 m/s。

## 运行

在仓库根目录运行。

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-up-to tuzibot_simulation
source .colcon/install/setup.bash
ros2 launch tuzibot_simulation barn_line_follow.launch.py paused:=true
```

点击 Gazebo 左下角的播放按钮。右侧图像窗左半是相机画面，右半是带绿色阈值掩膜的地面采样图。上方显示控制状态、横向偏差和航向偏差。独立运行倒车工况时使用 `direction:=reverse`，无界面验证可加 `gui:=false`。

## 仿真结果

| 工况 | 行驶距离 | 停车横向偏差幅值 | 停车航向偏差幅值 |
| --- | ---: | ---: | ---: |
| 正向，前相机 | 2.04 m | 3.5 mm | 0.10° |
| 倒向，后相机 | 2.04 m | 3.4 mm | 0.12° |

距离为起终点沿过道的位移。终点值使用 Gazebo `/world/rabbit_barn/dynamic_pose/info` 中的车体位姿，目标车体 Y 坐标为 0.025 m。控制节点仅订阅相机图像，终点测量使用独立的世界位姿。前进终点 X 为 0.6830 m，倒车终点 X 为 −1.4885 m。两个工况在有效线段覆盖不足时减速并停车。[正向跟线画面](results/barn-line-follow-track.png) · [倒车线末端画面](results/barn-line-follow-stop.png)

正向复跑终点 X 为 0.6841 m。该轮中途出现一次短暂停顿，连续有效帧恢复后重新跟线。演示机器上 Gazebo 图形模式的实时倍率约为 0.23。

本轮覆盖平整地面直道。湿地反光、积尘、棚头标记换线、载重变化和实体电机接口属于后续验证工况。

## 中置相机黄蓝线复测

使用默认 1.0 m 过道和 250 mm 双线中心距，速度参数 0.50 m/s。每次由任务指定一种颜色，另一条线仍在场景中。起步横向偏差 28 mm，航向偏差幅值约 2°。

```bash
ros2 launch tuzibot_simulation barn_line_follow.launch.py color:=yellow
ros2 launch tuzibot_simulation barn_line_follow.launch.py color:=blue direction:=reverse
```

黄线正走约 2.06 m，蓝线倒走约 2.07 m。两组均进入跟线，在线尾减速停车。Gazebo 世界位姿显示终点相对目标线的横向偏差幅值分别约为 0.14 mm 和 0.09 mm。黄线运行有一次短暂停顿，恢复有效帧后继续。结果对应平地、虚拟相机和当前渲染光照。
