# 方案二：门控节点直接使用 Livox 3D 薄片（取代 /scan）

> 适用对象：`sentry_nav/terrain_obstacle_gate_node`
> 目的：彻底摆脱 `pointcloud_to_laserscan` 的 **z 信息丢失** 问题，让门控在真实 3D 高度上对 scan 点做「贴地 / 真障碍」判据。
> 当前默认仍是方案一（按 `(ix,iy)` 命中连通地面格判 reject）。本文档描述**如何切换到方案二**。

---

## 1. 为什么要有方案二

- `/scan` 来自 `pointcloud_to_laserscan`，是 **2D LaserScan**；
- 门控里用 `laser_geometry::projectLaser` 把 scan 投回 3D 时，所有点 z 固定为 0（在 scan 的 `frame_id` 下）；
- 因此门控原本设计的「按 dz 与地面比高差」判据**无法工作**，结构性地始终 accepted；
- 方案一用「(ix,iy) 命中连通地面格」绕开这个问题，但**墙根/椅脚紧邻地面格**时会出现边界误判（豁免半径只能减轻）；
- 方案二**直接订阅 Livox 3D 点云** `/livox/lidar_filter1`，在 `robot_base_frame` 下取一层薄片当作 scan 候选，带真实 z。门控就可以按 dz 精准分辨。

---

## 2. 方案二的输入输出

**新增输入**：
- `/livox/lidar_filter1`（沿用地形节点同一话题，保证一致）

**可选禁用**：
- `/scan`（如果只用 3D 薄片，可关闭 scan 订阅）

**输出**（不变）：
- `/terrain/obstacle_fused`
- `/terrain/scan_accepted`
- `/terrain/scan_rejected`

---

## 3. 薄片取法（关键）

在 **`robot_base_frame`** 下，每个点 `p`：
1. 取其所在栅格 `(ix, iy)` 对应的地面 `min_z_g`；
2. 计算 `dz = p.z - min_z_g`；
3. 按下表分类：

| `dz` 区间 | 归属 | 备注 |
| --- | --- | --- |
| `dz < scan_slice_z_low` | 忽略 | 太贴地，scan 不关心；纯地面 |
| `scan_slice_z_low ≤ dz ≤ max_scan_height_over_ground` | **rejected** | 地面/斜坡附近 |
| `max_scan_height_over_ground < dz < min_scan_height_obstacle` | 保守 **accepted** | 过渡带 |
| `dz ≥ min_scan_height_obstacle` 且 `dz ≤ scan_slice_z_high` | **accepted** | 真 2D 障碍带回波 |
| `dz > scan_slice_z_high` | 忽略 | 太高，交给地形节点 obstacle_cloud 处理 |

推荐默认：
```
scan_slice_z_low  : -0.05
scan_slice_z_high :  1.80
max_scan_height_over_ground : 0.08
min_scan_height_obstacle    : 0.15
```
其它参数沿用方案一同名项。

> 如果无地面参考（`(ix,iy)` 邻域查不到地面格）：仍按「未知区保安全」原则 accept。

---

## 4. 伪代码（给你改时对照）

```cpp
void livoxCb(PointCloud2ConstPtr msg) {
  pcl::PointCloud<PointXYZI> cloud, cloud_base;
  pcl::fromROSMsg(*msg, cloud);
  if (!toBaseFrame(cloud, msg->header.frame_id, cloud_base)) return;

  // 可选：按角度/半径/降采样减负
  voxelFilter(cloud_base, slice_voxel_size_);  // e.g. 0.05

  // 缓存最近一帧 3D 薄片候选
  std::lock_guard<std::mutex> lk(data_mutex_);
  latest_slice_cloud_.reset(new PointCloud<PointXYZI>(cloud_base));
  last_slice_stamp_ = msg->header.stamp;
}

// 主节拍可选：按时间或按 scan 频率
void tickCb(const ros::TimerEvent&) {
  if (!latest_slice_cloud_) return;
  PointCloud<PointXYZI> scan_candidates;
  {
    std::lock_guard<std::mutex> lk(data_mutex_);
    scan_candidates = *latest_slice_cloud_;
    grid_copy = ground_grid_;
    obs_cells_copy = obstacle_cells_;
    if (latest_terrain_obstacles_) terrain_obs = *latest_terrain_obstacles_;
  }

  PointCloud<PointXYZI> accepted, rejected;
  gateSlicePoints(scan_candidates, grid_copy, obs_cells_copy, accepted, rejected);
  // 合并并发布（同现有 scanCb 逻辑）
  PointCloud<PointXYZI> fused = terrain_obs; fused += accepted;
  publish(fused_pub_, fused);
  publish(accepted_pub_, accepted);
  publish(rejected_pub_, rejected);
}

void gateSlicePoints(...) {
  for (auto& p : slice) {
    // 找地面 min_z_g 及邻域最小
    // 按 dz 分 slice_z_low ~ slice_z_high 区间
    // 余下同现有逻辑（z-based）
  }
}
```

---

## 5. 要修改的文件清单（我帮改时你只要喊「按方案二改」）

- `src/lidarslam/sentry_navigation/sentry_nav/src/terrain_obstacle_gate_node.cpp`
  - 新增 `livoxCb`
  - 主循环从 scanCb 迁到定时器 tickCb（保留 scanCb 可选，受开关控制）
  - 新增 `gateSlicePoints`；沿用 `dz` 判据
  - 新参数：`use_livox_slice`（默认 false），`input_slice_cloud_topic`，`slice_voxel_size`，`scan_slice_z_low/high`
- `src/lidarslam/sentry_navigation/sentry_nav/w1_param/terrain_gate_params.yaml`
  - 打开 `use_livox_slice: true`
  - 写入 `input_slice_cloud_topic: /livox/lidar_filter1`
  - 写入 `scan_slice_z_low`, `scan_slice_z_high`, `slice_voxel_size`
- **不动**：
  - 地形节点 `terrain_traversability_node.cpp`
  - costmap / move_base 配置（仍订阅 `/terrain/obstacle_fused`）
  - 上游 `pointcloud_to_laserscan`（可停用）

---

## 6. 预期效果

- `rejected` 将不再为 0，低头扫到近处地面的点会被正确分到 `/terrain/scan_rejected`；
- fused 中的 scan 贡献更聚焦在墙/椅/人腿等 **`ground + [0.15, 1.80]`** 高度带；
- 头部俯仰/斜坡下，门控稳定性提升（dz 是局部量，随地形起伏自适应）；
- 代价地图上「厚厚一圈」地面噪声被清掉，膨胀圈更自然。

---

## 7. 可能需要注意的副作用

- **性能**：Livox 每帧几千点，比 LaserScan 大一个量级；建议 `slice_voxel_size: 0.05`；
- **时间同步**：scanCb 与 livox 之间没有严格时间同步，极端情况 scan 时刻的地面与当前 slice 不同；可通过**定时器节拍 + 最近地面缓存**规避；
- **TF 链**：与方案一一致，要求 livox 到 `robot_base_frame` TF 正常；
- **与代价地图**：fused 话题不变，上层无感知。

---

## 8. 触发方案二的方式

只需要在对话里对 AI 说：**「按方案二改」** 或 **「切到方案二」**，AI 会按上面 5 节「文件清单」进行修改。

如需同时保留方案一（A/B 可切），加一句：**「保留方案一开关」**。
