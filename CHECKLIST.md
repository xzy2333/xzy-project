# 技术栈与完成度清单

> 用途：按模块核对技术栈、实验产出与后续工程待办。
> 创建：2026-08-09 ｜ 更新：2026-12-23

## 一、环境与工具（Ubuntu 20.04）

- [x] Ubuntu 20.04.6 LTS
- [x] Python 3.8.10 + numpy + matplotlib（可直接跑 m1–m4 数值模块）
- [x] git
- [x] ROS1 Noetic（desktop）+ Gazebo 11.15
- [x] turtlebot3 + gmapping + navigation（见 `ENV_SETUP.md`）
- [ ] Docker（本机未安装；ROS2 Humble 镜像方案已固化在 `docker/`，安装后即可跑）
- [ ] GPU（本机无 GPU，深度学习训练需云端资源）

## 二、能力矩阵

自主无人系统四层技术：**感知（建图定位）→ 规划 → 控制 → 协同**。算法与载体无关，变的只是模型、动力学与传感器。

| 层 | 竞赛实车（ROS1） | 仿真闭环（ROS1/Gazebo） | 数值模块（Python） |
|---|---|---|---|
| 感知 | ydlidar + IMU + 轮速，r8c_gmapping + EKF 融合定位 | gmapping / AMCL | 手写 2D 栅格 SLAM（log-odds + 扫描匹配） |
| 规划 | move_base 多目标顺序调度 | move_base 全局/局部规划、动态避障 | A*（最短距离 / 最短时间） |
| 控制 | `/cmd_vel` 底盘指令 | 差速底盘运动学 | LOS 制导 + PID |
| 协同 | `/allowTakeoff` 触发无人机起降（地面端） | — | 领航-跟随编队 + 势场避碰 |

## 三、模块清单

### C0 竞赛实车地面端（`competition_delivery/`，已完成）

- [x] `run_realbot.launch`：ydlidar 雷达（`/dev/ttyUSB0`）、hipnuc IMU（`/dev/ttyUSB1`）、`base_link→laser_link/imu_link` 静态 TF
- [x] `run_upper.launch`：r8c_gmapping 建图、robot_localization（EKF 融合 `/imu/data` 与 `/odom_real`）、map_server 存图、run_navigation
- [x] `multi_goals_navigation.py`（419 行）：YAML 目标序列 → `PoseStamped` → `/move_base_simple/goal` 调度 `move_base`，监控 `/move_base/result` 判定到达，每目标前 `clear_costmaps`，发布 `/allowTakeoff` 协同无人机起降
- [x] 公开版脱敏：去除 `/home/tta/...` 绝对路径、补 `drone_landing_sent` 初始化；队友 `offboard.cpp` 未收录

### M1 栅格 SLAM 原理（`m1_slam_sim/`）

- [x] `run.py`：log-odds 栅格更新 + 两级相关扫描匹配 + 验收门槛（无墙 seed=7，RMSE 0.496→0.315 m、IoU 0.126→0.346）
- [x] `experiment.py`：漂移/搜索窗口参数扫描（窗口过大耗时 54 s→74 s 而无精度收益）
- [x] 与 gmapping 同输入对比：E1–E5 控制变量定位发散根因；带墙 5 种子容差 IoU ≈0.39 vs ≈0.75
- [x] 证据文档 `m1_slam_sim/EXPERIMENTS.md`、博客 `blog/02_m1_slam_principle.md`
- [ ] 核心模块 C++ 化 + CMake 编译，与 Python 版做等价性与耗时对照

自测题：
1. 为什么只用里程计建图会重影？扫描匹配修正的到底是什么？
2. 栅格地图为什么用 log-odds 更新而不是直接用概率？
3. 相关扫描匹配的搜索窗口大小由什么决定？

### ROS1 主线与自建环境（`launch/` `worlds/` `maps/`）

- [x] TurtleBot3 官方世界跑通 gmapping → map_server → AMCL → move_base 闭环
- [x] 自建 `worlds/xzy_lab.world`（8×6 m，手写 SDF，15 个物体，激光 360 束中 285 束有效回波），spawn (-2.0, -0.5)
- [x] A–E 五组 gmapping 参数对照，推荐 E 组：容差 IoU 0.432→0.452，更新帧数 169→108（108 vs 171，少约 1/3）；默认参数已指向 E 组
- [x] 地图保存 `maps/xzy_lab.{yaml,pgm}`（384×384 @0.05，占据范围 8.0×6.0 m，与真值 8.2×6.1 m 吻合），`image:` 用相对路径
- [x] 3 个目标点全部到达：13.0 s / 18.0 s / 33.6 s；中途插入 0.8 m 障碍（233 个致命格）仍避障到达（27.1 s，无障碍基线 27.0 s）
- [x] 博客 `blog/01_gazebo_slam_navigation.md`（含踩坑记录与自建环境章节）
- [ ] 截图/录屏素材归档到 `blog/assets/`

踩坑：仿真松键车不停（`cmd_vel` 无零速度）、`map.yaml` 的 `image:` 路径须随 pgm 搬、初始位姿须设在建图出发点（-2.0, -0.5 而非默认 0,0,0）。

### M2 ROS2 / Nav2 环境（容器方案已打通）

- [x] `docker/Dockerfile` + `docker/run.sh`：镜像固化 ROS2 Humble 仿真/建图/导航全家桶，修复跨容器通信
- [x] `launch/ros2/`：`sim_xzy_lab.launch.py`（自建世界仿真）、`mapping.launch.py`（Cartographer）、`navigation.launch.py`（Nav2）
- [x] `maps/xzy_lab.yaml` 改相对路径 + `scripts/ros2_nav_old_map.sh`：ROS1 老图跨端复用于 Nav2
- [x] `scripts/ros2_save_map.sh` 保存 Cartographer 地图；`scripts/ros2_kill.sh` 清理卡住的 ROS2 进程
- [x] `worlds/models/turtlebot3_waffle_pi/`：精简机器人模型（去 30 Hz 相机、关激光可视化）
- [ ] 本机安装 Docker 后按 `launch/ros2/README.md` / `ros2_car/README.md` 实跑验证
- [ ] 熟悉 topic / service / action、launch、tf2、rviz2；写一个简单 URDF 小车并在 rviz2 显示

### M3 航点控制（`m2_waypoint_control/`）

- [x] `run.py` 可运行：LOS 制导 + PID 航点跟踪，输出轨迹图与控制量图
- [ ] 扫描 lookahead 与 PID 增益，记录超调/振荡变化
- [ ] 把洋流场改为逆流，观察轨迹偏移

### M4 洋流路径规划（`m3_path_planning/`）

- [x] `run.py` 可运行：A* 最短距离（`length`）与最短时间（`time`）对比，启发函数用 `L / (V + 最大流速)` 保证可采纳
- [ ] 改洋流场/障碍物重新出图，记录路径长度与航行时间对比表

### M5 集群编队（`m4_swarm/`）

- [x] `run.py` 可运行：领航-跟随 + 势场避碰；根因修复已合入（Leader yaw 限幅 `w_max=1.2` + 终点停车 `stop_r=0.15`），稳态误差与标准差归零，最大误差 1.167 m
- [ ] 把领航路径换成 M3 规划结果，做"规划→编队跟踪"闭环
- [ ] 接入 ROS / Gazebo 多机命名空间

### M6 定位 / SLAM 进阶（待办）

- [ ] 手写 EKF（GPS + IMU 松耦合，Python），对比真值算 RMSE
- [ ] 在 Docker 容器中跑通 Cartographer / FAST-LIO2，做参数消融与口径分离的报告
- [ ] 阅读一致性/集群 SLAM 综述，梳理地图、位姿、通信三类问题

参考：高翔《视觉SLAM十四讲》、《概率机器人》

### M7 目标识别（可选，云端）

- [ ] YOLOv8n 微调公开数据集，记录 mAP 与 FPS
- [ ] 封装成 ROS2 节点发布检测结果

## 四、实验产出与证据索引

- [x] `m1_slam_sim/output/m1_slam_compare.png`、`m1_param_sweep.*`、`comparison_metrics.csv`
- [x] `m2_waypoint_control/output/m2_trajectory.png`、`m2_control.png`
- [x] `m3_path_planning/output/m3_compare.png`
- [x] `m4_swarm/output/m4_formation.png`（修复收敛版）
- [x] `maps/lab_{A..E}*.{pgm,yaml}` + `docs/gmapping_param_sweep.md`
- [x] `competition_delivery/`（实车地面端代码与说明）

## 五、参考链接

- 洋流下 AUV 路径规划论文（Drones 2024）：https://www.mdpi.com/2504-446X/8/8/348
- 集群仿真平台综述（Robotics 2023）：https://www.mdpi.com/2218-6581/12/2/57
- Stonefish 水下仿真器：https://github.com/patrykcieslak/stonefish
- 鱼香ROS：https://fishros.com
- 古月居：https://www.guyuehome.com
- ROS2 Humble 文档：https://docs.ros.org/en/humble
- 高翔《视觉SLAM十四讲》：https://github.com/gaoxiang12/slambook
