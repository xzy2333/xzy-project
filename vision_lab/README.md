# vision_lab —— 机器人视觉练习

目标：在原 ROS/Gazebo 建图导航项目上补视觉，形成"机器人 + 视觉"的求职展示。
无实物工业相机时用：笔记本摄像头（标定/实拍）+ Gazebo 仿真相机（定位/联调）+ 公开数据集（检测/部署）。

## 进度

完整指令清单（视觉 + 建图 + 导航）见 [COMMANDS.md](COMMANDS.md)。

- [x] 环境确认：笔记本摄像头 `/dev/video0` 可出图 640x480；系统 Python 3.8 有 OpenCV 4.2、numpy 1.17、Pillow；无 torch/onnxruntime（后续再装）。
- [x] 第 1 步：笔记本摄像头内参标定。采集 16 帧、保留 12 帧（剔除帧 11–14），RMS 0.1218 px（均值 0.0971 px）。K: fx=635.38, fy=636.10, cx=312.68, cy=236.87（仅适用 640x480）。参数见 `output/camera_params.yaml`。
- [x] 第 2 步：自建世界 `xzy_lab` 相机联调 + 红色地面靶标像素投影到 `base_footprint`，与真值比误差。30 次采样：平均误差 4.66 cm、标准差 0.35 cm、最大 5.95 cm（靶标 0.3 m，距离约 1.2 m；前向偏置 4.52 cm、侧向 1.11 cm）。报告见 `output/target_error_report.txt`。
- [x] 第 3 步：视觉伺服闭环 `vision_follow.py`：看靶标 → 转向对准 → 靠近并停在 0.8 m。两个靶标位置实测：实际停车距离 0.807 / 0.811 m（误差 +0.70 / +1.13 cm），方位残差 -1.52° / -1.37°，收敛仿真时间 8.05 / 9.60 s。见 `output/visual_servo_report.txt`。
- [x] 第 4 步：YOLO11n ONNX CPU 部署。模型 `models/yolo11n_op19.onnx`（IR 9/opset 19，原始 IR 10/opset 22 改元数据后用 onnxruntime 1.16.3 加载）。纯推理 20.5 ms（48.8 FPS）；笔记本摄像头单帧端到端 28.5 ms（约 35 FPS，pre 3.5 / infer 23.6 / post 1.4 ms）。COCO 80 类预训练模型，不认识红色靶标，未测 mAP。报告 `output/yolo_cpu_report.txt`。ROS 节点 `yolo_ros.py`：Gazebo 相机 28.6 Hz 下输出 28.8 Hz、单帧约 32.4 ms，JSON 结果 + 调试图，见 `output/yolo_ros_report.txt`。
- [x] 第 5 步：ArUco + PnP 位姿。笔记本摄像头（`aruco_pnp.py`，`DICT_4X4_50` id=0，黑块 0.105 m）保存帧深度 0.6095 m，实际 0.60 m 时深度误差 +0.95 cm（单帧）。Gazebo（`aruco_target.py` + 标记板模型，黑块 0.20 m）：静态 30 帧平均误差 **0.39 cm**、std 0.00、max 0.40 cm；接 `vision_follow.py` 闭环收敛 7.95 s，实际停车距离 0.8292 m（+2.92 cm），方位残差 -1.88°。报告 `output/aruco_gazebo_report.txt`、`output/aruco_error_report.txt`。

## 第 1 步：笔记本摄像头内参标定

```bash
cd ~/xzy-project/vision_lab
python3 make_chessboard.py        # 生成 assets/chessboard_9x6_25mm.png（9x6 内角点，25 mm/格）
python3 calibrate_camera.py       # 手机全屏显示棋盘格或 100% 打印，对着摄像头
```

采集时在终端里操作注意焦点，预览窗口里按空格采集，采 12~20 帧（不同位置/角度/距离），按 `q` 结束。
输出在 `output/camera_params.yaml`、`output/calibration_report.txt`、`output/undistort_before_after.jpg`。
（`output/captures/` 原始采集帧和 `undistort_before_after.jpg` 含人像，已写入 `vision_lab/.gitignore`，不提交公开仓库；本地保留可复核。）
标定质量看 RMS 重投影误差，一般 < 0.5 px 算可用。

脚本会自动把逐帧平均重投影误差 > 1.0 px（`--outlier-threshold`）的异常帧剔除后重新标定，
报告里写明剔了哪些帧；原始角点和采集帧存在 `output/captures/`，可用
`python3 calibrate_camera.py --captures output/captures/corners.npz` 直接重算，不用重新采集。

口径提醒：这套内参只对应笔记本摄像头 640×480，**不能**套到 Gazebo 仿真相机（另一台相机，见下）。

## 第 2 步：Gazebo 相机 + 目标地面投影

仿真相机是官方 `turtlebot3_waffle_pi` URDF 自带的（`turtlebot3_waffle_pi.gazebo.xacro` 里的 Pi Camera）：
- 话题：`/camera/rgb/image_raw`（约 29~30 Hz）、`/camera/rgb/camera_info`
- 640×480，`horizontal_fov=1.085595 rad`，`camera_info` 给 K = fx=fy=530.47, cx=320.5, cy=240.5，畸变 D=0
- 需要 `robot_state_publisher` 才有 `base_link → camera_rgb_optical_frame` 的 TF：
  `simulation_world.launch` 单独跑时只有 `odom→base_footprint`，没有相机 TF；`vision_sim.launch` 会带上 `turtlebot3_remote.launch`。

### 运行

```bash
# 终端 1：自建世界 + robot_state_publisher + 红色地面靶标（默认 x=-0.8, y=-0.3）
roslaunch ~/xzy-project/vision_lab/launch/vision_sim.launch
# 无界面：... gui:=false

# 终端 2：视觉节点（红色靶标检测 + 像素射线投影到地面）
python3 ~/xzy-project/vision_lab/vision_target.py _ground_z:=0.01

# 终端 3：可选，自动比误差（odom 原点=世界原点，靶标坐标即真值）
python3 ~/xzy-project/vision_lab/eval_target_error.py --gt-x -0.8 --gt-y -0.3 --samples 30
```

`vision_target.py` 订阅 `/camera/rgb/image_raw` 和 `/camera/rgb/camera_info`，发布：
- `/vision/target_ground`（`PointStamped`，`base_footprint` 下靶标中心坐标）
- `/vision/debug_image`（检测框 + 坐标文字，示例见 `output/vision_debug_target.png`）

原理：HSV 取红色最大轮廓，取 4 角点；各角点按相机内参反投影成射线，
用 TF 转到 `base_footprint` 与地面平面 `z=ground_z` 求交，4 个交点取平均。
单目没有深度，靠"靶标在地面上"这个先验；所以靶标上表面高度必须设对——
红色靶标厚 0.01 m，`ground_z` 要传 `0.01`。实测不传（按 z=0 算）误差 16.69 cm，
传 `0.01` 后 4.70 cm；这十几厘米主要就是"平面高度差 1 cm"造成的投影距离偏差。

误差口径：用 `vision_sim.launch gui:=false` 重新起一套仿真，`ground_z=0.01`、靶标 0.3×0.3 m、
距离约 1.2 m、静态 30 帧：平均 4.66 cm / std 0.35 cm / max 5.95 cm（前向偏置 +4.52 cm，
侧向 +1.11 cm）。误差主要来自像素边缘量化（掠射视角下 1 px 垂直误差约相当于 2.6 cm 距离误差）。

## 第 3 步：视觉伺服闭环（看靶标 + 跟随停车）

```bash
# 终端 1/2 同上：vision_sim.launch + vision_target.py _ground_z:=0.01
# 终端 3：视觉伺服跟随（输入 /vision/target_ground，输出 /cmd_vel）
python3 ~/xzy-project/vision_lab/vision_follow.py
# 自动测试：收敛后打印 CONVERGED/STOP 并退出
python3 ~/xzy-project/vision_lab/vision_follow.py _stop_on_converge:=true _standoff:=0.8
```

控制律：`bearing = atan2(y, x)`；偏角大先原地转，否则线速度按 `dist - standoff` 比例靠近，
`|dist-0.8|<0.03 m` 且 `|bearing|<0.08 rad` 保持 1 s 判收敛。目标丢失超 1 s 自动停车。

实测（`output/visual_servo_report.txt`，standoff=0.8 m，两处靶标）：

| 靶标世界坐标 | 实际停车距离 | 距离误差 | 方位残差 | 收敛仿真时间 |
|---|---|---|---|---|
| (-0.8, -0.3) | 0.8070 m | +0.70 cm | -1.52° | 8.05 s |
| (-0.7, -0.1) | 0.8113 m | +1.13 cm | -1.37° | 9.60 s |

口径：单次实测；实际距离/方位由 `odom→base_footprint` TF 与靶标世界坐标算。
坑：ROS 私有参数会留在参数服务器（上次跑过 `_stop_on_converge:=true` 下次不带参数还会读到 true），
切换模式要么显式传参，要么 `rosparam delete /vision_follow`。

## 第 4 步：YOLO11n ONNX CPU 检测（离线脚本）

依赖：`onnxruntime==1.16.3`、`onnx==1.17.0`（`pip install --user`；numpy 被装成 1.24.4）。
模型 `models/yolo11n_op19.onnx` 来自官方 `yolo11n.onnx`（IR 10 / opset 22），因 ORT 1.16.3 最高支持 IR 9 / opset 19，手改元数据存成 op19 版（ONNX checker 通过，ORT 可加载）；原始模型与改写模型都在 `models/`（`.gitignore` 已排除，不入库）。

```bash
cd ~/xzy-project/vision_lab
python3 yolo_detect.py                    # 笔记本摄像头抓一帧
python3 yolo_detect.py --source path.jpg  # 指定图片
python3 yolo_detect.py --conf 0.35 --iou 0.45
```

输出 `output/yolo_input.jpg`（摄像头原帧）、`output/yolo_result.jpg`（画框），会打印检出类别/置信度/框和耗时。
脚本流程：letterbox 到 640×640 → `/255` → CHW → ORT 推理 → 解析 `(1,84,N)`（4 框 + 80 类分数）→ 按类别 NMS。

口径与结果（`output/yolo_cpu_report.txt`）：
- 口径 A 纯推理（随机输入、3 次预热后 20 次）：mean 20.5 ms，约 48.8 FPS。
- 口径 B 笔记本摄像头单帧端到端（真实帧、10 次）：mean 28.5 ms，约 35 FPS；pre 3.5 / infer 23.6 / post 1.4 ms。
- COCO 80 类预训练模型**不认识红色靶标**（实测把红块误判为 `airplane 0.44`），不能替换 HSV 红靶标检测；也还没在检测数据集上测 mAP，所以目前只证明“ONNX 模型能在 CPU 上部署并实时出结果”，不是精度验收。

### ROS 节点 `yolo_ros.py`

```bash
# 先起一个带相机的仿真（vision_sim.launch 或 aruco_sim.launch）
source /opt/ros/noetic/setup.bash
python3 ~/xzy-project/vision_lab/yolo_ros.py
# 看检测结果 JSON / 调试图：
rostopic echo /vision/yolo_detections
rosrun image_view image_view image:=/vision/yolo_debug_image

# 可选私有参数
python3 ~/xzy-project/vision_lab/yolo_ros.py _conf:=0.35 _publish_debug:=false
python3 ~/xzy-project/vision_lab/yolo_ros.py _image_topic:=/camera/rgb/image_raw
```

- 订阅 `~image_topic`（默认 `/camera/rgb/image_raw`）；发布 `/vision/yolo_detections`（`std_msgs/String`，JSON：`stamp/frame_id/width/height/detections[{class,conf,box}]`）和 `/vision/yolo_debug_image`（画框）。
- Gazebo 实测（`output/yolo_ros_report.txt`）：相机 28.6 Hz → 检测输出 28.8 Hz、调试图 27.7 Hz、单帧平均 32.4 ms（pre 5.9 / infer 24.5 / post 2.0 ms）；`xzy_lab` 场景没有 COCO 物体，`detections=[]` 正常。
- 录播笔记本帧经 `/test/image` 测试：检出 `person 0.909`、`toilet 0.625`（边缘误检，与离线一致），JSON 正常。
- 无 Gazebo 验证：`rosrun image_publisher image_publisher output/yolo_input.jpg __name:=img_pub` + `yolo_ros.py _image_topic:=/img_pub/image_raw`，默认 10 Hz 重放，35 ms/帧，检出 `person 0.9093 / toilet 0.6251`。

## 第 5 步：ArUco 标记检测 + PnP 位姿

### 5.1 笔记本摄像头（离线验证）

```bash
cd ~/xzy-project/vision_lab
python3 aruco_pnp.py --source 0 --marker-size 0.105   # 黑块实际边长（米）
python3 aruco_pnp.py --source some.jpg --marker-size 0.105 --id 0
```

- 标记字典 `DICT_4X4_50`、id 0；生成图 `assets/aruco_4x4_50_id0.png`。
- `--marker-size` 是**黑色方块边长**，不是含白边的整图宽（整图 280 px、黑块 200 px，若量整图要乘 200/280）。
- 内参用第 1 步 `output/camera_params.yaml`（`cv2.FileStorage` 读 `%YAML:1.0`），调用 `estimatePoseSingleMarkers`。
- 输出 `t_cam` 在相机光学系（右 x / 下 y / 前 z），`marker 法向 = R 的第 3 列`，正对镜头约 `(0,0,-1)`。
- 保存帧结果：`t_cam=(+0.0117,+0.0963,+0.6095)` m，深度 0.6095 m；按实际 0.60 m 算深度误差 +0.95 cm（单帧，不是统计口径）。第一次 55 cm 记录与当时深度 45.26 cm 不一致（一正一负），已作废，以复测保存帧为准。

### 5.2 Gazebo 标记板 + 位姿 + 闭环

模型在 `gazebo_models/aruco_board`，整板 0.28 m（含白边），黑色方块边长 **0.20 m**；spawn 在世界 (-0.8, -0.3, 0.15)、yaw=0.165 rad。注意 Gazebo 这版黑块边长 0.20 m，别和笔记本的 0.105 m 混用。

```bash
# 终端 1：自建世界 + robot_state_publisher + 标记板；去掉 gui:=false 可看 Gazebo 窗口
export TURTLEBOT3_MODEL=waffle_pi
export GAZEBO_MODEL_PATH=$HOME/xzy-project/vision_lab/gazebo_models:$GAZEBO_MODEL_PATH
roslaunch ~/xzy-project/vision_lab/launch/aruco_sim.launch gui:=false

# 终端 2：ArUco PnP 节点（订阅相机，发 /vision/target_ground）
python3 ~/xzy-project/vision_lab/aruco_target.py _marker_size:=0.20

# 终端 3：静态定位误差（30 帧，比 odom 平面 xy）
python3 ~/xzy-project/vision_lab/eval_target_error.py \
  --gt-x -0.8 --gt-y -0.3 --samples 30 --timeout 20 \
  --report ~/xzy-project/vision_lab/output/aruco_error_report.txt

# 终端 4：接现有视觉伺服闭环
python3 ~/xzy-project/vision_lab/vision_follow.py _stop_on_converge:=true _standoff:=0.8
```

原理：`aruco_target.py` 用 `/camera/rgb/camera_info` 的内参（fx=fy=530.47, cx=320.5, cy=240.5, D=0），检测 id=0 后 PnP 得 marker 中心在相机系下的 3D 点，再用 TF 转到 `base_footprint` 发布 `/vision/target_ground`；因为直接给 3D 坐标，**不再依赖 `ground_z` 地面假设**，`vision_follow.py` 不用改。调试图话题 `/vision/aruco_debug_image`。

实测数字：
- 静态 30 帧（`output/aruco_error_report.txt`）：真值 (-0.800,-0.300)，估计均值 (-0.8031,-0.2977)，mean 0.39 cm、std 0.00、max 0.40 cm、bias dx=-0.31 / dy=+0.23 cm（口径：odom 平面 xy，单标记静态 30 帧，z 未比）。
- 闭环（`output/aruco_gazebo_report.txt`）：收敛仿真时间 7.95 s，视觉估计 dist=0.824 m / bearing=-0.028 rad；实际停车距离 0.8292 m（相对 0.80 误差 +2.92 cm），方位残差 -1.88°（单次实测，odom→base_footprint TF 与标记世界 xy 比较）。
