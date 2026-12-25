#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""ROS1 视觉伺服节点：根据 /vision/target_ground 控制小车转向并靠近红色靶标，停在设定的安全距离。

订阅：/vision/target_ground（PointStamped，坐标系默认 base_footprint：x 前、y 左）
发布：/cmd_vel（geometry_msgs/Twist）

控制律：
    bearing = atan2(y, x)
    |bearing| > align_thresh  -> 原地转向（线速度 0，角速度 k_ang * bearing）
    否则                      -> 边走边对正：linear = k_lin * (dist - standoff)
    当 |dist - standoff| < dist_tol 且 |bearing| < bearing_tol 持续 converge_hold 秒 -> 收敛（发零速）

参数（命令行用 _param:=value 覆盖）：
    _standoff:=0.8      停车距离（m）
    _dist_tol:=0.03     距离容差（m）
    _bearing_tol:=0.08  对准容差（rad，约 4.6°）
    _align_thresh:=0.15 超过这个偏角先原地转
    _lost_timeout:=1.0  目标丢失超时（s），超时自动停车
    _stop_on_converge:=false  测试时设 true：收敛后打印 CONVERGED 并发零速退出
"""
import math

import rospy
from geometry_msgs.msg import PointStamped, Twist


def clip(v, lo, hi):
    return max(lo, min(hi, v))


class VisionFollowNode(object):
    def __init__(self):
        self.target_topic = rospy.get_param("~target_topic", "/vision/target_ground")
        self.cmd_topic = rospy.get_param("~cmd_topic", "/cmd_vel")

        self.standoff = float(rospy.get_param("~standoff", 0.8))
        self.dist_tol = float(rospy.get_param("~dist_tol", 0.03))
        self.bearing_tol = float(rospy.get_param("~bearing_tol", 0.08))
        self.align_thresh = float(rospy.get_param("~align_thresh", 0.15))
        self.k_ang = float(rospy.get_param("~k_ang", 1.0))
        self.k_lin = float(rospy.get_param("~k_lin", 0.4))
        self.max_ang = float(rospy.get_param("~max_ang", 0.6))
        self.max_lin = float(rospy.get_param("~max_lin", 0.15))
        self.max_rev = float(rospy.get_param("~max_rev", 0.08))
        self.min_x = float(rospy.get_param("~min_x", 0.15))
        self.lost_timeout = float(rospy.get_param("~lost_timeout", 1.0))
        self.converge_hold = float(rospy.get_param("~converge_hold", 1.0))
        self.control_rate = float(rospy.get_param("~control_rate", 20.0))
        self.stop_on_converge = bool(rospy.get_param("~stop_on_converge", False))

        self.pub = rospy.Publisher(self.cmd_topic, Twist, queue_size=1)
        self.sub = rospy.Subscriber(self.target_topic, PointStamped, self.target_cb, queue_size=1)

        self.target = None          # (x, y) in target frame
        self.last_time = None
        self.converged_since = None
        self.converged_announced = False
        self.last_warn = rospy.Time(0)

        self.timer = rospy.Timer(rospy.Duration(1.0 / self.control_rate), self.control)
        rospy.loginfo("vision_follow 已启动: topic=%s standoff=%.2f m, stop_on_converge=%s",
                      self.target_topic, self.standoff, self.stop_on_converge)

    def target_cb(self, msg):
        self.target = (msg.point.x, msg.point.y)
        self.last_time = rospy.Time.now()

    def stop(self, publish=True):
        if publish:
            self.pub.publish(Twist())
        self.converged_since = None

    def control(self, event):
        now = rospy.Time.now()
        lost = (self.target is None or self.last_time is None or
                (now - self.last_time).to_sec() > self.lost_timeout)
        if lost:
            self.stop()
            if (now - self.last_warn).to_sec() > 2.0:
                rospy.logwarn_throttle(2.0, "目标丢失超过 %.1f s，停车等待", self.lost_timeout)
                self.last_warn = now
            return

        x, y = self.target
        dist = math.hypot(x, y)
        bearing = math.atan2(y, x) if dist > 1e-6 else 0.0

        dist_err = dist - self.standoff
        at_goal = abs(dist_err) < self.dist_tol and abs(bearing) < self.bearing_tol
        if at_goal:
            self.pub.publish(Twist())
            if self.converged_since is None:
                self.converged_since = now
            elapsed = (now - self.converged_since).to_sec()
            if elapsed >= self.converge_hold:
                if not self.converged_announced:
                    rospy.loginfo("CONVERGED dist=%.3f m bearing=%.3f rad target=(%.3f, %.3f)",
                                  dist, bearing, x, y)
                    self.converged_announced = True
                if self.stop_on_converge:
                    self.pub.publish(Twist())
                    rospy.loginfo("STOP")
                    rospy.signal_shutdown("converged")
            return
        self.converged_since = None

        cmd = Twist()
        if abs(bearing) > self.align_thresh or x < self.min_x:
            # 先原地转向对准目标（目标在侧面/接近正后方时尤甚）
            cmd.linear.x = 0.0
            cmd.angular.z = clip(self.k_ang * bearing, -self.max_ang, self.max_ang)
        else:
            # 小偏角边走边修，超阈值先原地转
            cmd.linear.x = clip(self.k_lin * dist_err, -self.max_rev, self.max_lin)
            cmd.angular.z = clip(self.k_ang * bearing, -self.max_ang, self.max_ang)
        self.pub.publish(cmd)


def main():
    rospy.init_node("vision_follow")
    VisionFollowNode()
    rospy.spin()


if __name__ == "__main__":
    main()
