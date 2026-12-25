#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""ROS1 节点：ArUco 标记检测 + solvePnP 位姿 → 发布 marker 中心在 base_footprint 下的坐标。

订阅：/camera/rgb/image_raw, /camera/rgb/camera_info
发布：/vision/target_ground (PointStamped, base_footprint) — 与 vision_follow.py 对接
      /vision/aruco_debug_image (Image)
私有参数：_marker_size:=0.20  _marker_id:=0
"""
import rospy
import cv2
import numpy as np
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PointStamped
from cv_bridge import CvBridge
import tf2_ros
from tf import transformations as tfs


class ArucoTarget(object):
    def __init__(self):
        self.marker_size = float(rospy.get_param("~marker_size", 0.20))
        self.marker_id = int(rospy.get_param("~marker_id", 0))
        self.image_topic = rospy.get_param("~image_topic", "/camera/rgb/image_raw")
        self.info_topic = rospy.get_param("~info_topic", "/camera/rgb/camera_info")
        self.target_topic = rospy.get_param("~target_topic", "/vision/target_ground")
        self.debug_topic = rospy.get_param("~debug_topic", "/vision/aruco_debug_image")
        self.target_frame = rospy.get_param("~target_frame", "base_footprint")

        self.bridge = CvBridge()
        self.K = None
        self.D = None
        self.dictionary = cv2.aruco.Dictionary_get(cv2.aruco.DICT_4X4_50)
        self.params = cv2.aruco.DetectorParameters_create()
        self.params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)

        self.pub_point = rospy.Publisher(self.target_topic, PointStamped, queue_size=1)
        self.pub_debug = rospy.Publisher(self.debug_topic, Image, queue_size=1)
        rospy.Subscriber(self.info_topic, CameraInfo, self.info_cb, queue_size=1)
        rospy.Subscriber(self.image_topic, Image, self.image_cb, queue_size=1,
                         buff_size=2 ** 24)
        rospy.loginfo("aruco_target 启动: marker_id=%d marker_size=%.3f m",
                      self.marker_id, self.marker_size)

    def info_cb(self, msg):
        if self.K is None:
            self.K = np.array(msg.K, dtype=np.float64).reshape(3, 3)
            self.D = np.array(msg.D, dtype=np.float64)
            rospy.loginfo("收到 camera_info: %dx%d fx=%.2f fy=%.2f cx=%.2f cy=%.2f",
                          msg.width, msg.height, self.K[0, 0], self.K[1, 1],
                          self.K[0, 2], self.K[1, 2])

    def image_cb(self, msg):
        if self.K is None:
            return
        img = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = cv2.aruco.detectMarkers(gray, self.dictionary, parameters=self.params)
        if ids is None or len(ids) == 0:
            return
        rvecs, tvecs, _ = cv2.aruco.estimatePoseSingleMarkers(
            corners, self.marker_size, self.K, self.D)

        vis = img.copy()
        cv2.aruco.drawDetectedMarkers(vis, corners, ids)
        for i, cid in enumerate(ids.flatten()):
            if int(cid) != self.marker_id:
                continue
            rvec = rvecs[i].reshape(3, 1)
            tvec_cam = tvecs[i].reshape(3)
            try:
                tf = self.tf_buffer.lookup_transform(
                    self.target_frame, msg.header.frame_id, msg.header.stamp,
                    rospy.Duration(0.1))
            except Exception:
                try:
                    tf = self.tf_buffer.lookup_transform(
                        self.target_frame, msg.header.frame_id, rospy.Time(0),
                        rospy.Duration(0.1))
                except Exception as e:
                    rospy.logwarn_throttle(2.0, "TF %s <- %s 不可用: %s",
                                           self.target_frame, msg.header.frame_id, e)
                    continue
            tr = tf.transform.translation
            q = tf.transform.rotation
            R = np.array(tfs.quaternion_matrix([q.x, q.y, q.z, q.w])[:3, :3])
            p_base = R.dot(tvec_cam) + np.array([tr.x, tr.y, tr.z])

            out = PointStamped()
            out.header.stamp = msg.header.stamp
            out.header.frame_id = self.target_frame
            out.point.x, out.point.y, out.point.z = [float(v) for v in p_base]
            self.pub_point.publish(out)

            cv2.drawFrameAxes(vis, self.K, self.D, rvec, tvec_cam.reshape(3, 1),
                              self.marker_size * 0.5)
            cv2.putText(vis, "id=%d x=%.3f y=%.3f z=%.3f" %
                        (int(cid), p_base[0], p_base[1], p_base[2]),
                        (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
            rospy.loginfo_throttle(1.0, "marker %d -> %s (%.3f, %.3f, %.3f) m, dist=%.3f m",
                                   int(cid), self.target_frame, p_base[0], p_base[1],
                                   p_base[2], float(np.linalg.norm(p_base)))
        self.pub_debug.publish(self.bridge.cv2_to_imgmsg(vis, "bgr8"))


def main():
    rospy.init_node("aruco_target")
    ArucoTarget()
    rospy.spin()


if __name__ == "__main__":
    main()
