# 竞赛实车地面端代码（路线规划与建图）

来源：2025 年大学生汽车竞赛「智能配送」赛道 · 天津中德应用技术大学参赛队（空地协同：地面配送车 + 无人机起降协同），团队获国家二等奖。

## 本人负责范围

| 文件 | 作用 |
|---|---|
| `multi_goals_navigation.py` | 多目标导航管理节点（419 行）：从 `config/navigation_goals.yaml` 加载目标序列并转为 `PoseStamped`，经 `/move_base_simple/goal` 依次调度 `move_base`，订阅 `/move_base/result` 判定到达/中止，每目标前调用 `move_base/clear_costmaps`，并在指定目标点发布 `/allowTakeoff`（Int32）触发无人机起降、通过 `cv_bridge` 保存目标点图像 |
| `run_realbot.launch` | 实车底层：ydlidar 激光雷达（`/dev/ttyUSB0`）、hipnuc IMU（`/dev/ttyUSB1`），以及 `base_link→laser_link`、`base_link→imu_link` 静态 TF |
| `run_upper.launch` | 上层定位与导航：`r8c_gmapping` 建图、`robot_localization`（EKF 融合 `/imu/data` 与 `/odom_real` 轮速里程计）、`map_server` 存图、`run_navigation` 导航、RViz |

无人机侧 `offboard.cpp`（订阅 `/allowTakeoff` 的五状态机起降控制）由队友完成，未收录于本目录；地面端与无人机侧通过 `/allowTakeoff` 话题解耦协同。

## 技术要点

- 传感器：2D 激光雷达 + IMU + 轮速里程计，EKF 融合后发布 `map→odom→base_link` TF 链
- 建图与定位：gmapping + `robot_localization`（EKF），`map_server` 保存栅格地图
- 路线规划：`move_base` 多目标顺序调度，每次导航前清空代价地图避免旧障碍影响

## 公开版本说明

在保留算法与工程逻辑的前提下做了两处整理：
1. 将竞赛机上的 `/home/tta/...` 绝对路径改为相对路径（如 `captured_images`、`config/config.yaml`、`map/map`），实际运行需配合对应 ROS 工作空间与 `config/navigation_goals.yaml`；
2. 补齐 `self.drone_landing_sent = False` 初始化（竞赛原始版本中该属性未在 `__init__` 定义，启用 `drone_land` 配置时会触发 `AttributeError`）。

竞赛原始运行版本已另行归档，未随本仓库公开。
