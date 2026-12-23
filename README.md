# xzy-project

我用来练 ROS / SLAM 的仓库。里面有竞赛智能配送车的实车地面端代码、Gazebo 里搭起来的建图—导航闭环，和后来在 Docker 里配好的 ROS2 / Nav2 环境。手写 SLAM 的部分放在最后，是为了搞懂原理，用 AI 辅助写的一个最小版本。

> **AI 辅助说明**：仓库里的代码和文字有 AI 参与（生成/补全代码、解释报错、整理文档）。实验怎么设、跑哪组参数、每个数字怎么核对，是我自己定、自己跑的。手写 SLAM 那块尤其如此——AI 帮着写，我对着原理和实验一点点把它弄明白。

## 做过什么

### 1. 大学生汽车竞赛·智能配送（2025，国家二等奖）

我在队里管地面端的路线规划和建图。车上有 ydlidar 激光雷达、hipnuc IMU 和轮速里程计，系统跑在 ROS1 上。

建图用的是 r8c_gmapping，定位用 robot_localization 的 EKF，把 IMU 和 `/odom_real` 轮速融在一起；`map→odom→base_link` 这条 TF 链是我调的，雷达和 IMU 的外参用 `static_transform_publisher` 写死。路线规划自己写了个 `multi_goals_navigation.py`（419 行）：目标点从 YAML 读进来转成 `PoseStamped`，按顺序发到 `/move_base_simple/goal` 交给 `move_base`，每换一个点前先 `clear_costmaps` 清一次旧障碍，再听 `/move_base/result` 判断到没到。到了指定点会往 `/allowTakeoff` 发个信号，让队友那边控制无人机起飞或降落；无人机侧的 `offboard.cpp` 是队友写的，没放进仓库。

代码在 [`competition_delivery/`](competition_delivery/README.md)，去掉了实验机上的绝对路径，顺手补了一个漏初始化的变量。

### 2. ROS1 自建场景的建图—导航闭环

把官方的 turtlebot3_world 跑通之后，我用 SDF 手写了一个 8×6 m 的小场景 `worlds/xzy_lab.world`：一面带门洞的隔断墙，加柜子、货箱和立柱，故意摆得不对称。360 束激光里有 285 束是有效回波。gmapping 建图、map_server 存图、AMCL 定位、move_base 导航，整套流程封成了几条 launch。

调 gmapping 时做了 A–E 五组参数对照，默认用 E 组：容差 2 格 IoU 从 0.432 到 0.452，更新帧数从 169 降到 108。中间有个反直觉的地方——B 组只把距离/角度阈值调细了，结果完全没变好；后来发现是 `temporalUpdate` 0.5 s 在主导，把它放到 2 s（D/E 组）之后细阈值才起作用。数据记在 `docs/gmapping_param_sweep.md`。

导航跑了 3 个目标点，13.0 s / 18.0 s / 33.6 s 全部到达。中途 spawn 了一个 0.8 m 的箱子挡在路上，代价地图上能看到 233 个致命格，最后 27.1 s 绕过去到达（没箱子是 27.0 s）。踩的坑写在 `blog/01_gazebo_slam_navigation.md`。

### 3. ROS2 / Nav2（Docker）

环境后来搬到了 Docker 里的 ROS2 Humble，镜像里把仿真、建图和导航都装好了，中间修了跨容器收不到数据的问题。`launch/ros2/` 下有自建世界仿真、Cartographer 建图、Nav2 导航三个 launch；ROS1 存的老地图把 yaml 改成相对路径后也能直接在 Nav2 里用（`scripts/ros2_nav_old_map.sh`）。`turtlebot3_waffle_pi` 的模型精简过（去掉 30 Hz 相机、关掉激光可视化），另外写了 `ros2_kill.sh` 清卡住的进程。用法见 `launch/ros2/README.md` 和 `ros2_car/README.md`。

## 原理验证：手写 2D 栅格 SLAM

想看明白 gmapping 里到底在干什么，就让 AI 辅助用 Python 写了个最小版本，原理我对着代码一块块过：log-odds 更新栅格，两级相关扫描匹配修位姿，再加一道验收门槛。同一份 rosbag 同时喂给它和 gmapping 做对比，另外做了 E1–E5 组控制变量实验，结论是 gmapping 在没有墙、障碍又稀疏的场景会飘，因为大部分激光回波超出 8 m 量程被截断，不同位置的观测几乎完全一样。数字和口径都在 `m1_slam_sim/EXPERIMENTS.md`——里面的 RMSE、IoU 都标了是哪个世界、哪个种子、原始还是容差版，不同组的数不能直接比。

## 目录

```
xzy-project/
├── competition_delivery/     # 竞赛实车地面端代码（ROS1）
├── launch/                   # ROS1 launch 和 gmapping 参数组；launch/ros2/ 是 ROS2 版
├── worlds/ maps/             # 自建 Gazebo 世界、机器人模型、地图
├── scripts/                  # 世界布局、地图质量、固定路线、验收、ROS2 辅助脚本
├── docker/ ros2_car/         # ROS2 Humble 容器和 TurtleBot3 环境记录
├── m1_slam_sim/              # 手写 2D 栅格 SLAM 与同输入对照
├── m2_waypoint_control/      # LOS + PID 航点跟踪（数值仿真）
├── m3_path_planning/         # A* 路径规划（数值仿真）
├── m4_swarm/                 # 领航-跟随编队（数值仿真，收敛问题已修）
├── blog/ docs/               # 技术博客与实验文档
├── CHECKLIST.md              # 技术栈清单和完成情况
├── AGENTS.md                 # 踩过的坑、否掉的结论
└── README.md
```

## 跑起来

不用 ROS 的几个数值模块只需要 Python 3.8 + numpy + matplotlib：

```bash
cd ~/xzy-project/m1_slam_sim && python3 run.py
cd ~/xzy-project/m2_waypoint_control && python3 run.py
cd ~/xzy-project/m3_path_planning && python3 run.py
cd ~/xzy-project/m4_swarm && python3 run.py
```

其余命令见 [COMMANDS.md](COMMANDS.md)。

## 说明

本机是 Ubuntu 20.04 + ROS1 Noetic + Gazebo 11；ROS2 Humble 在 Docker 里跑（`docker/run.sh`）。环境细节看 [ENV_SETUP.md](ENV_SETUP.md) 和 [AGENTS.md](AGENTS.md)。

实验里的数字都按「我设定 / 我选 / 我算 / 我跑出来」记了出处，不同世界、种子、容差设置下的指标不能直接比，报数前先说口径。
