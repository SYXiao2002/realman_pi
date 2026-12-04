# 物料补充轨迹

启动 `pose6d_bridge` 后，`6d_pose.html` 提供“执行补料”和“停止补料”，也可以从 ROS 2 调用 `/material_replenish` Action：

```bash
ros2 action send_goal /material_replenish realman_msgs/action/MaterialReplenish '{start: true}' --feedback
```

轨迹及参数在 `config/ros/material_replenish.yaml`：关节角单位为度；`velocity_percent`、`blend_radius_percent` 和 `wait_sec` 分别控制全程速度、中间过渡和等待时间。修改配置后重启 `pose6d_bridge` 生效。`tool_name` 必须与示教时使用的右臂工具一致；默认值 `tcpsuck` 应在现场核实。

从当前关节位置经 home、过渡位进入料仓外侧；到位后，进入、上升、下降、退出使用 MOVEL，外侧 FK 的工具姿态作为直线运动的固定姿态。控制器 FK 给出的进入点高度和上升点水平位置若只存在容许范围内的小偏差，会分别投影到水平和竖直直线上；超出 `axis_tolerance_m` 或 `orientation_tolerance_deg` 时拒绝执行。上升到位后停稳并等待，再退出并返回 home。中间连接点使用配置的 blend；需要停稳的点使用 0。

补料期间占用右臂，等待期间也保持占用。取消或执行失败后停止本次轨迹；需要依据现场实际位置决定如何恢复。示教点和移动路径需在实际工装、物料及工具配置下验证，关节轨迹与直线轨迹均不包含障碍物检测。
