#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""评估 /vision/target_ground 的定位误差：把目标点从 base_footprint 转到 odom 与已知真值比较。

前提：odom 原点 = Gazebo 世界原点（本项目已验证），所以靶标 spawn 的世界坐标就是真值。
注意：基座离地面点 z=-0.01（base_link 比 base_footprint 高 0.01 m），这里只比较地面投影 xy。

用法（仿真和 vision_target 节点都起来后）：
    python3 eval_target_error.py --gt-x -0.8 --gt-y -0.3 --samples 50
输出：
    终端打印 mean / max / std 误差（cm），并写 vision_lab/output/target_error_report.txt
"""
import argparse
import os

import numpy as np
import rospy
from geometry_msgs.msg import PointStamped
import tf2_ros
from tf import transformations as tfs

HERE = os.path.dirname(os.path.abspath(__file__))


def parse_args():
    p = argparse.ArgumentParser()
    p.add_argument("--topic", default="/vision/target_ground")
    p.add_argument("--odom-frame", default="odom")
    p.add_argument("--gt-x", type=float, required=True)
    p.add_argument("--gt-y", type=float, required=True)
    p.add_argument("--samples", type=int, default=50)
    p.add_argument("--timeout", type=float, default=30.0, help="等待样本的超时（秒）")
    p.add_argument("--report", default=os.path.join(HERE, "output", "target_error_report.txt"))
    return p.parse_args()


def main():
    args = parse_args()
    rospy.init_node("eval_target_error", anonymous=True)
    tf_buffer = tf2_ros.Buffer()
    tf2_ros.TransformListener(tf_buffer)
    box = {"samples": []}

    def cb(msg):
        try:
            tf = tf_buffer.lookup_transform(args.odom_frame, msg.header.frame_id,
                                            msg.header.stamp, rospy.Duration(0.1))
        except Exception:
            try:
                tf = tf_buffer.lookup_transform(args.odom_frame, msg.header.frame_id,
                                                rospy.Time(0), rospy.Duration(0.1))
            except Exception:
                return
        tr = tf.transform.translation
        q = tf.transform.rotation
        R = np.array(tfs.quaternion_matrix([q.x, q.y, q.z, q.w])[:3, :3])
        p = np.array([msg.point.x, msg.point.y, msg.point.z])
        p_odom = R.dot(p) + np.array([tr.x, tr.y, tr.z])
        box["samples"].append((p_odom[0], p_odom[1], rospy.Time.now().to_sec()))

    rospy.Subscriber(args.topic, PointStamped, cb, queue_size=50)
    rospy.loginfo("等待 %d 个目标点（超时 %.0f s），真值 odom=(%.3f, %.3f)...",
                  args.samples, args.timeout, args.gt_x, args.gt_y)
    t0 = rospy.Time.now().to_sec()
    rate = rospy.Rate(20)
    while not rospy.is_shutdown() and len(box["samples"]) < args.samples:
        if rospy.Time.now().to_sec() - t0 > args.timeout:
            break
        rate.sleep()

    n = len(box["samples"])
    if n == 0:
        print("没收到目标点，检查视觉节点是否有检测/TF。")
        return 1
    arr = np.array(box["samples"])
    dx = arr[:, 0] - args.gt_x
    dy = arr[:, 1] - args.gt_y
    err = np.hypot(dx, dy) * 100.0
    lines = [
        "samples: %d" % n,
        "ground_truth_odom_xy_m: (%.3f, %.3f)" % (args.gt_x, args.gt_y),
        "estimate_mean_odom_xy_m: (%.4f, %.4f)" % (arr[:, 0].mean(), arr[:, 1].mean()),
        "mean_error_cm: %.2f" % err.mean(),
        "std_error_cm: %.2f" % err.std(),
        "max_error_cm: %.2f" % err.max(),
        "min_error_cm: %.2f" % err.min(),
        "bias_dx_cm: %.2f" % (dx.mean() * 100.0),
        "bias_dy_cm: %.2f" % (dy.mean() * 100.0),
    ]
    text = "\n".join(lines)
    print(text)
    report = args.report
    try:
        os.makedirs(os.path.dirname(report), exist_ok=True)
        with open(report, "w", encoding="utf-8") as f:
            f.write(text + "\n")
        print("已保存：", report)
    except Exception as e:
        print("报告保存失败：", e)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
