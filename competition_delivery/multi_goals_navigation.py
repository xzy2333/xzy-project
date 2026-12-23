#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
multi_goals_navigation.py

功能：
  - 从 YAML 文件加载一系列导航目标
  - 依次发送到 move_base 进行路径规划与运动控制
  - 在到达或失败后切换下一个目标
"""

import os
import time
import yaml
import rospy
import rospkg
import cv2
import shutil
import subprocess
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
from actionlib_msgs.msg import GoalStatus
from move_base_msgs.msg import MoveBaseActionResult
from std_srvs.srv import Empty as EmptySrv
from sensor_msgs.msg import Image
from std_msgs.msg import Int32

class NavigationManager:
    """
    NavigationManager 类负责：
      - 初始化 ROS 节点与通信接口
      - 加载目标列表
      - 发布目标并监控达成状态
    """
    def __init__(self):
        # 初始化内部状态
        self.current_goal_reached = False  # 标记当前目标是否已到达
        self.image_counter = 0  # 图像计数器，用于命名
        self.latest_image = None  # 存储最新的图像
        self.bridge = CvBridge()  # OpenCV桥接器
        self.image_config = {}  # 图像配置
        self.drone_takeoff_sent = False  # 标记是否已发送无人机起飞命令
        self.drone_landing_sent = False   # 标记是否已发送无人机降落命令

        # 初始化 ROS 节点，名称为 multi_goals_navigation
        rospy.init_node('multi_goals_navigation')

        # 等待 move_base 清空代价地图的服务就绪
        rospy.wait_for_service('/move_base/clear_costmaps')
        # 创建服务代理，用于在每个新目标前清空全局/局部代价地图
        self.clear_costmap = rospy.ServiceProxy('move_base/clear_costmaps', EmptySrv)

        # 创建发布者，将 PoseStamped 消息发布到 /move_base_simple/goal 话题
        # 该话题被 move_base 的 SimpleActionServer 订阅，可直接触发单点导航
        self.goal_pub = rospy.Publisher('/move_base_simple/goal', PoseStamped, queue_size=1)
        self.allowTakeoff = rospy.Publisher('/allowTakeoff', Int32, queue_size=10)

        # 订阅 /move_base/result 话题，获取每次导航的执行结果
        # 回调函数 ResultCallBack 中会根据状态更新 current_goal_reached
        self.result_sub = rospy.Subscriber('/move_base/result',
                                           MoveBaseActionResult,
                                           self.ResultCallBack)

        # 图像订阅器将在LoadGoals中根据配置初始化

    def ClearImageDirectory(self, directory_path):
        """
        清空指定目录中的所有文件，确保从空文件夹开始
        """
        try:
            if os.path.exists(directory_path):
                # 删除目录中的所有文件和子目录
                for filename in os.listdir(directory_path):
                    file_path = os.path.join(directory_path, filename)
                    if os.path.isfile(file_path) or os.path.islink(file_path):
                        os.unlink(file_path)
                    elif os.path.isdir(file_path):
                        shutil.rmtree(file_path)
                rospy.loginfo("Cleared directory: %s", directory_path)
            else:
                # 如果目录不存在，创建它
                os.makedirs(directory_path)
                rospy.loginfo("Created directory: %s", directory_path)

            # 重置图像计数器
            self.image_counter = 0

        except Exception as e:
            rospy.logerr("Failed to clear directory %s: %s", directory_path, str(e))

    def ResultCallBack(self, msg):
        """
        回调函数：收到 move_base 的执行结果后触发
        msg.status.status：
          - GoalStatus.SUCCEEDED (3)：导航成功
          - GoalStatus.ABORTED   (4)：导航失败（放弃）
        """
        status = msg.status.status
        if status == GoalStatus.SUCCEEDED:
            rospy.loginfo("Goal reached!")
            self.current_goal_reached = True
        elif status == GoalStatus.ABORTED:
            # 导航被中止，打印原因
            rospy.logwarn("Goal aborted due to: %s", msg.status.text)
            self.current_goal_reached = True  # 仍然视为一个“完成”以进入下一个目标

    def ImageCallback(self, msg):
        """
        图像回调函数：接收相机图像并存储最新的图像
        """
        try:
            # 将ROS图像消息转换为OpenCV格式
            self.latest_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception as e:
            rospy.logerr("Failed to convert image: %s", str(e))

    def SaveImage(self):
        """
        保存当前图像到指定目录，按顺序命名为1.jpg, 2.jpg等
        """
        if self.latest_image is None:
            rospy.logwarn("No image available to save")
            return False

        try:
            # 确保保存目录存在
            save_dir = self.image_config.get('save_directory', 'captured_images')
            if not os.path.exists(save_dir):
                os.makedirs(save_dir)
                rospy.loginfo("Created directory: %s", save_dir)

            # 增加计数器并生成文件名
            self.image_counter += 1
            image_format = self.image_config.get('image_format', 'jpg')
            filename = "{}.{}".format(self.image_counter, image_format)
            filepath = os.path.join(save_dir, filename)

            # 保存图像
            success = cv2.imwrite(filepath, self.latest_image)
            if success:
                rospy.loginfo("Image saved: %s", filepath)
                return True
            else:
                rospy.logerr("Failed to save image: %s", filepath)
                return False

        except Exception as e:
            rospy.logerr("Error saving image: %s", str(e))
            return False

    def LoadGoals(self):
        """
        从 ROS 包中的 YAML 文件读取目标列表和图像配置：
          - 使用 rospkg 获取包路径
          - 拼接 config/navigation_goals.yaml 完整路径
          - 解析 YAML 中的 goals 数组和 image_capture 配置
          - 为每个子项调用 CreatePoseStamped 转换为 PoseStamped
        返回：
          - (goals_list, goals_data) 元组；若加载失败，返回 ([], [])
        """
        try:
            rospack = rospkg.RosPack()
            # multi_goals_navigation 为包名，需要根据实际包名修改
            pkg_path = rospack.get_path('multi_goals_navigation')
            yaml_path = os.path.join(pkg_path, 'config', 'navigation_goals.yaml')

            # 打开并安全解析 YAML
            with open(yaml_path, 'r') as f:
                config = yaml.safe_load(f)

            # 加载图像捕获配置
            self.image_config = config.get('image_capture', {})

            # 如果启用了图像捕获，初始化图像订阅器
            if self.image_config.get('enabled', False):
                image_topic = self.image_config.get('topic', '/camera/color/image_raw')
                rospy.loginfo("Subscribing to image topic: %s", image_topic)
                self.image_sub = rospy.Subscriber(image_topic, Image, self.ImageCallback)

                # 获取保存目录路径并清空目录
                save_dir = self.image_config.get('save_directory', 'captured_images')
                rospy.loginfo("Images will be saved to: %s", save_dir)

                # 清空图像保存目录，确保从1.jpg开始命名
                self.ClearImageDirectory(save_dir)

            # 获取目标数据
            goals_data = config.get('goals', [])

            # 遍历 goals 字段，构建 PoseStamped 对象列表
            goals_list = [self.CreatePoseStamped(g) for g in goals_data]

            return goals_list, goals_data

        except Exception as e:
            rospy.logerr("Failed to load navigation goals: %s", str(e))
            return [], []

    def CreatePoseStamped(self, goal_data):
        """
        将单个目标描述字典转换为 PoseStamped：
          goal_data 示例：
            {
              'frame_id': 'map',
              'position': {'x': 1.0, 'y': 2.0, 'z': 0.0},
              'orientation': {'x': 0.0, 'y': 0.0, 'z': 0.707, 'w': 0.707}
            }
        """
        pose = PoseStamped()
        # 设置坐标系与时间戳
        pose.header.frame_id = goal_data.get('frame_id', 'map')
        pose.header.stamp = rospy.Time.now()

        # 填充位置
        pos = goal_data.get('position', {})
        pose.pose.position.x = pos.get('x', 0.0)
        pose.pose.position.y = pos.get('y', 0.0)
        pose.pose.position.z = pos.get('z', 0.0)

        # 填充姿态（四元数）
        ori = goal_data.get('orientation', {})
        pose.pose.orientation.x = ori.get('x', 0.0)
        pose.pose.orientation.y = ori.get('y', 0.0)
        pose.pose.orientation.z = ori.get('z', 0.0)
        pose.pose.orientation.w = ori.get('w', 1.0)

        return pose

    def ExecutePlan(self, goals, goals_data):
        """
        遍历目标列表，依次导航：
          - 清空代价地图
          - 发布目标到 /move_base_simple/goal
          - 循环等待 current_goal_reached 变为 True
          - 根据配置保存图像
        """
        if not goals:
            rospy.logwarn("No valid goals!")
            return

        rospy.loginfo("Starting navigation plan with %d goals", len(goals))

        for idx, (goal, goal_data) in enumerate(zip(goals, goals_data)):
            step = idx + 1
            self.current_goal_reached = False

            # 清除 costmap 以防旧障碍影响新目标
            rospy.loginfo("Clearing costmaps before navigating to goal %d", step)
            self.clear_costmap()

            # 发布目标
            rospy.loginfo("Navigating to goal %d/%d", step, len(goals))
            self.goal_pub.publish(goal)
            takeoff_flag = Int32()
            takeoff_flag.data = 0
            self.allowTakeoff.publish(takeoff_flag)

            # 等待目标到达或失败
            rate = rospy.Rate(10)  # 10Hz 检查一次
            while not rospy.is_shutdown() and not self.current_goal_reached:
                rate.sleep()

            # 检查是否需要发送无人机起飞命令
            if goal_data.get('drone_takeoff', False) and not self.drone_takeoff_sent:
                rospy.loginfo("到达目标点 %d，发送信号控制无人机起飞...", step)
                # os.system('rosservice call /takeoffOrLanding "1"')
                takeoff_flag = Int32()
                takeoff_flag.data = 1
                self.allowTakeoff.publish(takeoff_flag)
                rospy.loginfo("无人机起飞命令已发送")
                self.drone_takeoff_sent = True  # 标记已发送，避免重复发送

            if goal_data.get('drone_land', False) and not self.drone_landing_sent:
                rospy.loginfo("准备降落")
                time.sleep(3)
                # os.system('rosservice call /takeoffOrLanding "2"')
                takeoff_flag = Int32()
                takeoff_flag.data = 2
                self.allowTakeoff.publish(takeoff_flag)
                rospy.loginfo("无人机降落命令已发送")
                self.drone_landing_sent = True  # 标记已发送，避免重复发送

            # 获取当前目标点的等待时间，默认为0秒
            wait_time = goal_data.get('wait_time', 0)
            if wait_time > 0:
                rospy.loginfo("在目标点 %d 等待 %d 秒...", step, wait_time)

                # 在等待期间保存图像
                if goal_data.get('capture_image', False) and self.image_config.get('enabled', False):
                    # 等待一小段时间确保机器人稳定后再拍照
                    time.sleep(1)
                    rospy.loginfo("在目标点 %d 等待期间保存图像", step)
                    self.SaveImage()
                    # 继续等待剩余时间
                    remaining_time = wait_time - 1
                    if remaining_time > 0:
                        time.sleep(remaining_time)
                else:
                    # 如果不需要拍照，直接等待全部时间
                    time.sleep(wait_time)
            else:
                # 如果等待时间为0，但需要拍照，则快速拍照
                if goal_data.get('capture_image', False) and self.image_config.get('enabled', False):
                    rospy.loginfo("在目标点 %d 保存图像", step)
                    # 等待一小段时间确保机器人稳定
                    time.sleep(1)
                    self.SaveImage()

        rospy.loginfo("All goals processed. Navigation plan complete.")

        # 在导航完成后运行水果货架生成器和Excel处理脚本
        self.RunFruitShelfGenerator()
        self.RunExcelProcessing()

    def RunFruitShelfGenerator(self):
        """
        运行水果货架生成器脚本，生成CSV文件
        """
        try:
            # 构建命令
            generator_script_path = "./fruit_shelf_generator.py"
            config_path = "config/config.yaml"

            command = ["python", generator_script_path, config_path]

            rospy.loginfo("Running fruit shelf generator script...")
            rospy.loginfo("Command: %s", " ".join(command))

            # 运行命令
            result = subprocess.run(command,
                                  cwd=".",
                                  capture_output=True,
                                  text=True,
                                  timeout=60)  # 1分钟超时

            if result.returncode == 0:
                rospy.loginfo("Fruit shelf generator completed successfully!")
                if result.stdout:
                    rospy.loginfo("Output: %s", result.stdout)
            else:
                rospy.logerr("Fruit shelf generator failed with return code: %d", result.returncode)
                if result.stderr:
                    rospy.logerr("Error: %s", result.stderr)

        except subprocess.TimeoutExpired:
            rospy.logerr("Fruit shelf generator script timed out after 1 minute")
        except Exception as e:
            rospy.logerr("Failed to run fruit shelf generator script: %s", str(e))

    def RunExcelProcessing(self):
        """
        在导航完成后运行Excel处理脚本
        """
        try:
            # 获取图像保存目录
            save_dir = self.image_config.get('save_directory', 'captured_images')

            # 构建命令
            excel_script_path = "./simple_shelf_excel.py"
            excel_output_path = "完整货架表格.xlsx"

            command = ["python3", excel_script_path, save_dir, excel_output_path]

            rospy.loginfo("Running Excel processing script...")
            rospy.loginfo("Command: %s", " ".join(command))

            # 运行命令
            result = subprocess.run(command,
                                  cwd=".",
                                  capture_output=True,
                                  text=True,
                                  timeout=400)  # 5分钟超时

            if result.returncode == 0:
                rospy.loginfo("Excel processing completed successfully!")
                if result.stdout:
                    rospy.loginfo("Output: %s", result.stdout)
            else:
                rospy.logerr("Excel processing failed with return code: %d", result.returncode)
                if result.stderr:
                    rospy.logerr("Error: %s", result.stderr)

        except subprocess.TimeoutExpired:
            rospy.logerr("Excel processing script timed out after 5 minutes")
        except Exception as e:
            rospy.logerr("Failed to run Excel processing script: %s", str(e))

    def Release(self):
        """
        释放资源或做善后工作（如有必要）。目前仅示意，可根据需求扩展。
        """
        rospy.loginfo("Shutting down NavigationManager.")
        # 如果有其他清理操作，可在此添加
        # eg: self.result_sub.unregister(), self.goal_pub.unregister()

if __name__ == '__main__':
    """
    主程序入口：
      - 实例化 NavigationManager
      - 加载目标
      - 执行导航计划
      - 捕获 Ctrl+C 并优雅退出
    """
    try:
        nav_manager = NavigationManager()
        # 等待一秒，确保所有订阅与服务就绪
        time.sleep(1)

        # 加载 YAML 中定义的导航目标和配置
        goals, goals_data = nav_manager.LoadGoals()
        if goals:
            nav_manager.ExecutePlan(goals, goals_data)
        else:
            rospy.logerr("No goals loaded. Exiting.")
    except rospy.ROSInterruptException:
        rospy.loginfo("Navigation interrupted by user.")
    finally:
        # 释放资源
        nav_manager.Release()
