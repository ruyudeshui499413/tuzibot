# Tuzibot ROS 2 模型包

[构建与整车演示](../../README.md#构建与演示) · [样机设计](../../docs/prototype-design.md) · [几何检查](../../tests/README.md)

- [整机 Xacro](urdf/modular_feeder.urdf.xacro) 是低底盘和软管整机入口。各层固定高度滑台、45° 软管斜接与竖直出口的固定弯头、RGB 相机均定义在 [`urdf/modular/`](urdf/modular/)。X 向前、Y 向左、Z 向上，长度单位为米。
- [整机 launch](launch/view_modular.launch.py) 支持 `view:=robot`、`feed_test`、`chassis`、`frame`、`feeder`、`elevator`、`main_hopper`、`buffer`、`metering`、`dock`、`station`、`cage` 和 `sensors`。`view:=cage` 查看完整笼组。`view:=feed_test` 用 `pose:=lower` 或 `pose:=upper` 分别查看目标与机构止点，`pose:=feeding` 默认为下层。`aisle_width` 默认 0.8 m，`feed_side:=right` 镜像。普通整车视图可同时展开两层管嘴。
- 下层圆筒默认装好贯通隔板。使用 `view:=feed_test pose:=lower lower_compartment:=a` 查看 A 侧对位，改为 `lower_compartment:=b` 查看 B 侧。A 为笼组 X 轴负方向的半筒，B 为正方向。选中的半筒标记为橙色，默认选 B。
- [兔棚 launch](../tuzibot_simulation/launch/barn.launch.py) 默认加载 [康发 24 位参考笼棚](../tuzibot_simulation/worlds/rabbit_barn.sdf.xacro)。`view:=feeder` 查看下层共用圆筒，`view:=upper` 查看上层方盒，`view:=cross_section` 查看笼组端面。两个 launch 均可用 `lower_rim_z` 调整默认 0.8 m 的圆筒标高，用 `upper_feeder:=white` 切换白盒，或用 `upper_rim_z:=1.6` 检查高位安装。旧模型可用 `feeder_layout:=legacy` 查看。

历史机构的启动命令见 [早期演示记录](../../docs/archive/mechanical/model-notes.md)。
