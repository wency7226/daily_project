## waypoint_cycle_sender

ROS1 节点：循环发送二维航点给 `move_base`，到达则发送下一个，失败/超时则记录并继续，跑完一圈继续循环。

### 依赖

- `move_base`（提供 action server：`move_base_msgs/MoveBaseAction`）

### 配置航点

编辑 `config/waypoints.yaml`：

- `waypoints`: 扁平数组 `[x1,y1,yaw1, x2,y2,yaw2, ...]`，yaw 单位为弧度。

### 运行

```bash
cd ~/build/ros1_slam_ws
catkin_make
source devel/setup.bash
roslaunch waypoint_cycle_sender waypoint_cycle_sender.launch
```

### 参数

- `~move_base_action`（string，默认 `move_base`）
- `~frame_id`（string，默认 `map`）
- `~server_wait_s`（double，默认 10）
- `~goal_timeout_s`（double，默认 180）
- `~retry_delay_s`（double，默认 1）
- `~loop_forever`（bool，默认 true）
- `~failure_log`（string，默认空；写入失败记录，例如 `/tmp/waypoint_failures.log`）

