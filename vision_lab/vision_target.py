#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""ROS1 视觉节点：红色地面靶标检测 + 像素射线投影到地面，输出目标在 base_footprint 下的坐标。

订阅：
    /camera/rgb/image_raw      sensor_msgs/Image
    /camera/rgb/camera_info    sensor_msgs/CameraInfo
发布：
    /vision/target_ground      geometry_msgs/PointStamped（frame: base_footprint，z=地面高度 0）
    /vision/debug_image        sensor_msgs/Image（检测框 + 坐标文字）

原理：
    1. HSV 阈值找红色区域，取最大轮廓，优先 approxPolyDP 取 4 个角点；
    2. 每个角点按相机内参反投影成光学坐标系射线；
    3. 用 TF 把射线变换到 base_footprint，与地面平面 z=ground_z 求交；
    4. 4 个地面交点取平均 = 靶标中心（单目无深度，靠"靶标在地面上"这个先验）。

用法（先起仿真 + robot_state_publisher；见 vision_lab/launch/）：
    rosrun xzy_vision vision_target.py     # 或直接 python3 vision_target.py
或用 launch：
    roslaunch ~/xzy-project/vision_lab/launch/vision_target.launch
"""
import numpy as np
import rospy
import cv2
import tf2_ros
from cv_bridge import CvBridge
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PointStamped
from tf import transformations as tfs


def lookup_rot_trans(tf_buffer, target_frame, source_frame, stamp, timeout):
    """返回 (R 3x3, t 3)：把 source 坐标变换到 target 坐标。"""
    try:
        tf = tf_buffer.lookup_transform(target_frame, source_frame, stamp, rospy.Duration(timeout))
    except Exception:
        tf = tf_buffer.lookup_transform(target_frame, source_frame, rospy.Time(0), rospy.Duration(timeout))
    tr = tf.transform.translation
    q = tf.transform.rotation
    R = np.array(tfs.quaternion_matrix([q.x, q.y, q.z, q.w])[:3, :3])
    t = np.array([tr.x, tr.y, tr.z])
    return R, t


class VisionTargetNode(object):
    def __init__(self):
        self.bridge = CvBridge()
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)

        self.image_topic = rospy.get_param("~image_topic", "/camera/rgb/image_raw")
        self.info_topic = rospy.get_param("~camera_info_topic", "/camera/rgb/camera_info")
        self.target_frame = rospy.get_param("~target_frame", "base_footprint")
        self.ground_z = float(rospy.get_param("~ground_z", 0.0))
        self.min_area = float(rospy.get_param("~min_area", 300.0))
        self.tf_timeout = float(rospy.get_param("~tf_timeout", 0.1))

        # 红色 HSV 范围（OpenCV H: 0~179）；默认阈值已在 Gazebo 红色靶标上试过
        h1_lo = int(rospy.get_param("~h1_lo", 0))
        h1_hi = int(rospy.get_param("~h1_hi", 10))
        h2_lo = int(rospy.get_param("~h2_lo", 170))
        h2_hi = int(rospy.get_param("~h2_hi", 179))
        s_min = int(rospy.get_param("~s_min", 100))
        v_min = int(rospy.get_param("~v_min", 50))
        self.lower1 = np.array([h1_lo, s_min, v_min], dtype=np.uint8)
        self.upper1 = np.array([h1_hi, 255, 255], dtype=np.uint8)
        self.lower2 = np.array([h2_lo, s_min, v_min], dtype=np.uint8)
        self.upper2 = np.array([h2_hi, 255, 255], dtype=np.uint8)
        self.erode_iter = int(rospy.get_param("~erode_iter", 1))
        self.kernel = np.ones((3, 3), np.uint8)

        self.K = None
        self.last_log = rospy.Time(0)

        self.pub_point = rospy.Publisher("/vision/target_ground", PointStamped, queue_size=10)
        self.pub_debug = rospy.Publisher("/vision/debug_image", Image, queue_size=1)
        self.sub_info = rospy.Subscriber(self.info_topic, CameraInfo, self.info_cb, queue_size=1)
        self.sub_img = rospy.Subscriber(self.image_topic, Image, self.image_cb, queue_size=1, buff_size=2**24)
        rospy.loginfo("vision_target 已启动: image=%s info=%s target_frame=%s",
                      self.image_topic, self.info_topic, self.target_frame)

    def info_cb(self, msg):
        if self.K is None:
            rospy.loginfo("收到 camera_info: %dx%d fx=%.2f fy=%.2f cx=%.2f cy=%.2f",
                          msg.width, msg.height, msg.K[0], msg.K[4], msg.K[2], msg.K[5])
        self.K = msg.K

    def detect(self, img):
        """返回 (quad 4x2 float32, contour, mask) 或 None。"""
        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, self.lower1, self.upper1) | cv2.inRange(hsv, self.lower2, self.upper2)
        # 红色边缘的抗锯齿像素会把轮廓向外扩 1~2 px，在地面掠射视角下相当于几厘米误差；
        # 先轻度腐蚀 1 次再找轮廓（erode_iter=0 可关闭）。
        if self.erode_iter > 0:
            mask = cv2.erode(mask, self.kernel, iterations=self.erode_iter)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self.kernel)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return None, mask
        contour = max(contours, key=cv2.contourArea)
        if cv2.contourArea(contour) < self.min_area:
            return None, mask
        peri = cv2.arcLength(contour, True)
        approx = cv2.approxPolyDP(contour, 0.02 * peri, True).reshape(-1, 2)
        if len(approx) == 4:
            quad = approx.astype(np.float32)
        else:
            quad = cv2.boxPoints(cv2.minAreaRect(contour)).astype(np.float32)
        return (quad, contour), mask

    def pixel_to_ground(self, u, v, K, R, t):
        fx, fy, cx, cy = K[0], K[4], K[2], K[5]
        d_cam = np.array([(u - cx) / fx, (v - cy) / fy, 1.0])
        d = R.dot(d_cam)
        if abs(d[2]) < 1e-9:
            return None
        s = (self.ground_z - t[2]) / d[2]
        if s <= 0:
            return None
        return t + s * d

    def image_cb(self, msg):
        if self.K is None:
            return
        try:
            img = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception as e:
            rospy.logwarn_throttle(2.0, "图像转换失败: %s", e)
            return

        found, mask = self.detect(img)
        vis = img.copy()
        if found is None:
            if (rospy.Time.now() - self.last_log).to_sec() > 2.0:
                rospy.loginfo_throttle(2.0, "未检测到红色靶标")
                self.last_log = rospy.Time.now()
            self.pub_debug.publish(self.bridge.cv2_to_imgmsg(vis, "bgr8", msg.header))
            return

        quad, contour = found
        try:
            R, t = lookup_rot_trans(self.tf_buffer, self.target_frame,
                                    msg.header.frame_id, msg.header.stamp, self.tf_timeout)
        except Exception as e:
            rospy.logwarn_throttle(2.0, "TF %s <- %s 查询失败: %s",
                                   self.target_frame, msg.header.frame_id, e)
            return

        pts = []
        for (u, v) in quad:
            p = self.pixel_to_ground(u, v, self.K, R, t)
            if p is not None:
                pts.append(p)
        if len(pts) < 3:
            rospy.logwarn_throttle(2.0, "地面交点不足（靶标可能在地平线以上或太远）")
            return
        ground = np.mean(np.array(pts), axis=0)

        out = PointStamped()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.target_frame
        out.point.x, out.point.y, out.point.z = float(ground[0]), float(ground[1]), float(ground[2])
        self.pub_point.publish(out)

        # 可视化：轮廓、角点、地面坐标文字
        cv2.drawContours(vis, [contour], -1, (0, 255, 0), 2)
        for (u, v) in quad:
            cv2.circle(vis, (int(round(u)), int(round(v))), 4, (255, 0, 0), -1)
        cxy = np.mean(quad, axis=0)
        cv2.circle(vis, (int(round(cxy[0])), int(round(cxy[1]))), 4, (0, 255, 255), -1)
        text = "target(%.2f, %.2f) m" % (ground[0], ground[1])
        cv2.putText(vis, text, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
        self.pub_debug.publish(self.bridge.cv2_to_imgmsg(vis, "bgr8", msg.header))

        if (rospy.Time.now() - self.last_log).to_sec() > 1.0:
            dist = float(np.hypot(ground[0], ground[1]))
            rospy.loginfo("target %s=(%.3f, %.3f) m，距离 %.3f m，角点数=%d",
                          self.target_frame, ground[0], ground[1], dist, len(pts))
            self.last_log = rospy.Time.now()


def main():
    rospy.init_node("vision_target")
    VisionTargetNode()
    rospy.spin()


if __name__ == "__main__":
    main()
