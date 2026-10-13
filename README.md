# xzy-project —— 面向哈工程青岛基地（闫金金老师方向）的仿真项目

目标：按"先车后船"主线，用纯电脑仿真把无人系统的四层关键技术（**感知→规划→控制→协同**）先在小车上跑通，再逐个迁移到水面/水下。

逻辑：算法与载体无关——小车、无人机、船用的是同一套 ROS2/SLAM/规划/控制栈，变的只是模型、动力学、传感器。所以先用小车把闭环跑通（Gazebo + RViz 可视化），再把同一套技术迁移到船/UUV（换 URDF、换 Stonefish、加洋流/声呐约束）。

## 目录结构

```
xzy-project/
├── CHECKLIST.md              # 技术栈清单（勾选用，最重要）
├── m1_slam_sim/              # 感知：手写 2D 栅格 SLAM（先懂原理）
├── m2_waypoint_control/      # 控制：LOS 制导 + PID 航点跟踪
├── m3_path_planning/         # 规划：A*（洋流版本留给船）
├── m4_swarm/                 # 协同：领航-跟随编队 + 避碰
├── thesis/                   # 毕业设计选题存档（无人机集群分布式任务分配，考后启动）
├── ros2_car/                 # 车上跑 ROS2+Gazebo+RViz 的教程（turtlebot3）
├── docker/                   # ROS2 Humble 容器（20.04 上用 Docker 跑）
├── maps/                     # ROS1 主线建图保存的地图（map.yaml + map.pgm）
├── blog/                     # 技术博客初稿 + 演示视频录制清单（复试素材）
├── docs/                     # 环境恢复指南 + 自测题答案等文档
├── scripts/                  # 环境备份 / 恢复 / Codex 备份脚本
└── README.md
```

> 要清理硬盘重装系统？先看 [docs/ENV_RESTORE.md](docs/ENV_RESTORE.md)，运行 `scripts/backup_env.sh` 抓取环境快照，重装后按指南一键恢复。

## 快速开始（不需要 ROS，今天就能跑）

```bash
cd ~/xzy-project/m1_slam_sim
python3 run.py        # 生成 output/m1_slam_compare.png（SLAM 原理演示）
python3 experiment.py # 参数实验：漂移/搜索窗口对建图质量的影响（约 5 分钟）

cd ~/xzy-project/m2_waypoint_control
python3 run.py        # 生成 output/m2_trajectory.png 和 m2_control.png

cd ~/xzy-project/m3_path_planning
python3 run.py        # 生成 output/m3_compare.png

cd ~/xzy-project/m4_swarm
python3 run.py        # 生成 output/m4_formation.png
```

依赖：Python 3.8 + numpy + matplotlib（本机已具备）。

**每个包和命令是干什么的，见 [COMMANDS.md](COMMANDS.md)（功能包与命令清单）。**

## 时间线

| 时间 | 任务 |
|---|---|
| 8 月 | **已完成**：ROS1 单车闭环（gmapping 建图 → AMCL/move_base 导航）、m1 手写 SLAM 与 gmapping 同输入对比（见 `m1_slam_sim/EXPERIMENTS.md`） |
| 9 月 | **已完成**：博客与实验证据整改、备课讲解稿；**里程碑 A 自建 Gazebo 环境**（`worlds/xzy_lab.world` + `maps/xzy_lab.*`，建图与导航已跑通）；ROS2 迁移规划 |
| 10 月中~12 月 | 项目冻结，全力初试 |
| 12 月考完~2 月 | m2–m4 接入 ROS（当前为纯数值仿真）、ROS2/Nav2、视频 + 简历 |
| 出分后 | 邮件联系闫老师，附 GitHub + 视频 |

## ROS2 怎么用（Ubuntu 20.04）

> 本机已装 ROS1 Noetic（`/opt/ros/noetic` + Gazebo 11）。**先用 ROS1 跑通主流程**（见 [ENV_SETUP.md](ENV_SETUP.md) 第 4 节）；ROS2 用 Docker 跑 Humble，作为集群/多机阶段的备用环境：

```bash
sudo apt update && sudo apt install -y docker.io
sudo usermod -aG docker $USER   # 然后注销重登
cd ~/xzy-project/docker
./run.sh bash                   # 进入 ROS2 Humble 容器
```

容器里已经预装 ROS2 Humble 桌面版 + Python 工具。Stonefish 水下仿真器等用到时再装。

## 下一步

1. 状态口径：**ROS1 单车闭环已完成**；m2–m4（航点控制/A* 路径/编队）目前是纯
   数值仿真，接入 ROS 属于下一阶段，README 与博客都按此口径表述
2. 博客与讲解稿已定稿（`blog/`），按 `blog/VIDEO_CHECKLIST.md` 录演示视频
3. 复现实验：`cd m1_slam_sim && python3 compare_gmapping.py --with-gmapping`
4. 重装系统恢复材料在 `~/env_backup/`（仓库外），见 `docs/ENV_RESTORE.md`
