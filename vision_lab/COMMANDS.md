# vision_lab 完整指令清单（视觉 + ROS1 建图/导航主线）

适用：本机 Ubuntu 20.04 + ROS1 Noetic + Gazebo 11。**每个新终端先执行：**

```bash
source /opt/ros/noetic/setup.bash
export TURTLEBOT3_MODEL=waffle_pi
```

约定：
- 同一时刻只能有 **一个 Gazebo / 一个 roscore**；从建图切到视觉（或反过来）前，先把上一套终端 `Ctrl+C` 关干净。
- 检查残留只用精确匹配：`pgrep -a -x gzserver`、`pgrep -a -x rosmaster`。
  不要用 `pkill -f`（会匹配到命令自身）；要停用 `Ctrl+C` 或按 PID `kill <PID>`。
- 红色靶标用 `vision_target.py`（HSV 阈值）；通用物体检测用 `yolo_detect.py` / `yolo_ros.py`（YOLO11n ONNX，COCO 80 类，不认识红靶标）；ArUco 位姿用 `aruco_target.py`。

---

## 一、笔记本摄像头标定（第 1 步，已完成，可跳过）

```bash
# 需要重标时：手机全屏显示棋盘格（或 100% 打印）
cd ~/xzy-project/vision_lab
python3 make_chessboard.py          # 生成 assets/chessboard_9x6_25mm.png
python3 calibrate_camera.py         # 空格采集 12~20 帧，q 结束
# 已保存角点可直接重算，不用重新采集：
python3 calibrate_camera.py --captures output/captures/corners.npz
```

结果文件：`output/camera_params.yaml`、`output/calibration_report.txt`。
当前已测：16 帧保留 12 帧，RMS 0.1218 px（仅适用笔记本摄像头 640×480）。

---

## 二、红色靶标识别 + 地面投影（第 2 步，单独一套仿真）

```bash
# 终端 V1：自建世界 + robot_state_publisher（相机 TF）+ 红色靶标
roslaunch ~/xzy-project/vision_lab/launch/vision_sim.launch
# 无界面：roslaunch ~/xzy-project/vision_lab/launch/vision_sim.launch gui:=false

# 终端 V2：视觉节点（靶标上表面高 0.01 m，所以 ground_z:=0.01）
python3 ~/xzy-project/vision_lab/vision_target.py _ground_z:=0.01

# 终端 V3：自动算误差（odom 原点=世界原点，靶标坐标 (-0.8,-0.3) 即真值）
python3 ~/xzy-project/vision_lab/eval_target_error.py --gt-x -0.8 --gt-y -0.3 --samples 30
```

看实时检测画面（任选其一）：

```bash
rosrun image_view image_view image:=/vision/debug_image
# 或 rosrun rqt_image_view rqt_image_view   然后在界面里选 /vision/debug_image
```

当前实测：30 帧平均误差 4.66 cm、std 0.35 cm、max 5.95 cm（报告 `output/target_error_report.txt`）。

### 视觉伺服跟随（第 3 步，可选）

```bash
# 终端 V1/V2 保持上面不变；终端 V3 改为：
python3 ~/xzy-project/vision_lab/vision_follow.py _stop_on_converge:=true _standoff:=0.8
# 交互用（持续跟随）：去掉 _stop_on_converge:=true
```

实测（`output/visual_servo_report.txt`）：两处靶标 (-0.8,-0.3) / (-0.7,-0.1)，
实际停车距离 0.807 / 0.811 m（误差 +0.70 / +1.13 cm），方位残差 -1.52° / -1.37°，
收敛仿真时间 8.05 / 9.60 s。注意私有参数会残留，换模式显式传参或 `rosparam delete /vision_follow`。

---

## 三、YOLO11n ONNX CPU 检测（第 4 步）

```bash
cd ~/xzy-project/vision_lab
python3 yolo_detect.py                     # 笔记本摄像头抓一帧
python3 yolo_detect.py --source some.jpg   # 指定图片
python3 yolo_detect.py --conf 0.35 --iou 0.45
```

输出 `output/yolo_input.jpg`（摄像头原帧）、`output/yolo_result.jpg`（画框）。模型 `models/yolo11n_op19.onnx`（IR 9/opset 19，适配 onnxruntime 1.16.3），模型目录已 gitignore。
口径：纯推理 20.5 ms（48.8 FPS）；笔记本摄像头单帧端到端 28.5 ms（约 35 FPS，pre 3.5 / infer 23.6 / post 1.4 ms）。COCO 预训练模型不认识红色靶标，未测 mAP。报告 `output/yolo_cpu_report.txt`。

### ROS 节点（`yolo_ros.py`）

```bash
# 先起带相机的仿真（vision_sim.launch 或 aruco_sim.launch）
source /opt/ros/noetic/setup.bash
python3 ~/xzy-project/vision_lab/yolo_ros.py

# 看结果（JSON String）和画框调试图
rostopic echo /vision/yolo_detections
rosrun image_view image_view image:=/vision/yolo_debug_image
# 可选：python3 .../yolo_ros.py _conf:=0.35 _publish_debug:=false
```

发布 `/vision/yolo_detections`（`std_msgs/String` JSON：`stamp/frame_id/width/height/detections[{class,conf,box}]`）和 `/vision/yolo_debug_image`。Gazebo 实测相机 28.6 Hz → 检测输出 28.8 Hz、单帧 32.4 ms；`xzy_lab` 无 COCO 物体，`detections=[]` 正常。详见 `output/yolo_ros_report.txt`。

无 Gazebo 验证真检出（重放已保存的含人帧）：

```bash
# 终端 1：roscore（或已有仿真）
roscore
# 终端 2：把图片循环发到 /img_pub/image_raw（默认 10 Hz）
rosrun image_publisher image_publisher ~/xzy-project/vision_lab/output/yolo_input.jpg __name:=img_pub
# 终端 3：YOLO 节点改订阅重放话题
python3 ~/xzy-project/vision_lab/yolo_ros.py _image_topic:=/img_pub/image_raw
# 终端 4：看结果（应出现 person 0.91、toilet 0.62）
rostopic echo -n1 /vision/yolo_detections
```

---

## 四、ArUco 标记 + PnP 位姿（第 5 步）

### 4.1 笔记本摄像头离线验证

```bash
cd ~/xzy-project/vision_lab
python3 aruco_pnp.py --source 0 --marker-size 0.105
# 已存图片复算：python3 aruco_pnp.py --source some.jpg --marker-size 0.105 --id 0
```

用第 1 步 `output/camera_params.yaml` 内参，字典 `DICT_4X4_50`、id 0；`--marker-size` 是**黑块边长**（不是含白边整图宽）。输出 `output/aruco_result.jpg`、`output/aruco_input.jpg`。
保存帧结果：深度 z=0.6095 m，若实际 0.60 m 则深度误差 +0.95 cm（单帧）。

### 4.2 Gazebo 标记板 + 位姿 + 闭环（单独一套仿真）

```bash
# 终端 A1：Gazebo + 标记板（整板 0.28 m，黑块 0.20 m，spawn 在 (-0.8,-0.3,0.15)）
export TURTLEBOT3_MODEL=waffle_pi
export GAZEBO_MODEL_PATH=$HOME/xzy-project/vision_lab/gazebo_models:$GAZEBO_MODEL_PATH
roslaunch ~/xzy-project/vision_lab/launch/aruco_sim.launch gui:=false
# 要窗口把 gui:=false 改成 gui:=true 或删掉

# 终端 A2：ArUco 检测 + PnP 节点（发 /vision/target_ground，调试图 /vision/aruco_debug_image）
python3 ~/xzy-project/vision_lab/aruco_target.py _marker_size:=0.20

# 终端 A3：静态误差验收（30 帧）
python3 ~/xzy-project/vision_lab/eval_target_error.py \
  --gt-x -0.8 --gt-y -0.3 --samples 30 --timeout 20 \
  --report ~/xzy-project/vision_lab/output/aruco_error_report.txt

# 终端 A4：接视觉伺服闭环
python3 ~/xzy-project/vision_lab/vision_follow.py _stop_on_converge:=true _standoff:=0.8
```

实测：静态 mean 0.39 cm / std 0.00 / max 0.40 cm（`output/aruco_error_report.txt`）；闭环收敛仿真时间 7.95 s，实际停车距离 0.8292 m（+2.92 cm），方位残差 -1.88°（`output/aruco_gazebo_report.txt`）。
注意：Gazebo 黑块边长 0.20 m，笔记本用 0.105 m，两套别混用；仿真相机内参来自 `/camera/rgb/camera_info`，别套笔记本内参。

---

## 五、建图（ROS1 gmapping + 自建世界 `xzy_lab`）

```bash
# 终端 M1：启动自建世界仿真（车 spawn 在 (-2.0, -0.5)）
roslaunch ~/xzy-project/launch/simulation_world.launch \
  world_file:=$HOME/xzy-project/worlds/xzy_lab.world

# 终端 M2：gmapping 建图（默认 E 组参数）+ RViz；无界面加 open_rviz:=false
roslaunch ~/xzy-project/launch/mapping.launch

# 终端 M3：自动走固定路线（约 85 s，走完回到起点附近）
python3 ~/xzy-project/scripts/drive_lab.py
# 想手动遥控就把 M3 换成：
# roslaunch ~/xzy-project/launch/teleop_keyboard.launch

# 等 M3 打印 drive finished 后，终端 M4：保存地图（不覆盖原 maps/xzy_lab）
roslaunch ~/xzy-project/launch/save_map.launch file:=$HOME/xzy-project/maps/xzy_lab_new

# 终端 M5：地图质量评估（真值栅格 + IoU）
cd ~/xzy-project
python3 scripts/map_quality.py \
  maps/xzy_lab_new.pgm maps/xzy_lab_new.yaml worlds/xzy_lab.world
```

保存后应出现 `maps/xzy_lab_new.pgm` 和 `maps/xzy_lab_new.yaml`。
建图结束后：**M3 的驱动/遥控先停，M2 的 mapping 也要停**（后面导航要独占 `robot_state_publisher`）。

---

## 六、导航（AMCL + move_base，用刚保存的地图）

保持 M1 仿真运行；如果车不在建图起点 (-2.0, -0.5)，就把 M1 也重启一遍（车会回到 spawn 点）。

```bash
# 终端 N1：导航（显式给建图起点初始位姿，避免 AMCL 默认 (0,0,0) 错位约 2.1 m）
roslaunch ~/xzy-project/launch/navigation.launch \
  map_file:=$HOME/xzy-project/maps/xzy_lab_new.yaml \
  initial_pose_x:=-2.0 initial_pose_y:=-0.5 initial_pose_a:=0.0

# 终端 N2：批量目标点验收（默认 3 个点；单点超时 120 s）
python3 ~/xzy-project/scripts/nav_goal_test.py

# 或自己指定目标点（成对 x y）：
python3 ~/xzy-project/scripts/nav_goal_test.py -1.0 1.5 2.0 0.5 -3.2 -2.2
```

预期：打印 `结果：3/3 个目标到达` 和各点耗时（历史实测 13.0 / 18.0 / 33.6 s）。

---

## 七、常用诊断命令

```bash
# 看相机
rostopic hz /camera/rgb/image_raw
rostopic echo -n1 /camera/rgb/camera_info

# 看视觉输出
rostopic echo -n1 /vision/target_ground
rostopic hz /vision/debug_image

# 看系统状态
rosnode list
rostopic list
rqt_graph

# 看原始相机画面
rosrun image_view image_view image:=/camera/rgb/image_raw
```

---

## 八、当前边界（别把这些说成已经做到）

- 红色靶标用 HSV 阈值 + 地面平面投影（`vision_target.py`）；YOLO11n ONNX 只是 COCO 80 类通用检测（离线脚本 + `yolo_ros.py` ROS 节点，CPU 部署测速），不是红靶标识别器，也尚未测 mAP。
- ArUco 已是 3D 位姿（PnP），不依赖地面假设；但只在 Gazebo 单标记、单距离/角度做了静态 30 帧和单次闭环，未做多角度/多距离系统评估。
- 单目靠"靶标在地面上"的先验；平面高度必须设对（红色靶标 `ground_z:=0.01`，否则误差从 4.70 cm 变 16.69 cm）。
- 笔记本摄像头内参只适用其自身 640×480；仿真相机用自己的 `/camera/rgb/camera_info`（fx=fy=530.47, cx=320.5, cy=240.5, D=0），两套不能混用。
- 建图默认 E 组参数（`mapping.launch` 默认指向 `launch/gmapping_params_E_fine.yaml`）；要用官方默认需显式指定 A 组。
