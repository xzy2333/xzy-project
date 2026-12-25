#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""ROS1 节点：YOLO11n ONNX CPU 检测（订阅相机图像，发布检测结果 JSON + 调试图）。

订阅：~image_topic（默认 /camera/rgb/image_raw）
发布：~detection_topic（std_msgs/String，JSON：stamp/frame_id/width/height/detections）
      ~debug_topic（sensor_msgs/Image，画框调试图；可关）
私有参数：
  _model:=.../models/yolo11n_op19.onnx
  _conf:=0.35  _iou:=0.45
  _publish_debug:=true  _log_interval:=5.0

用法（仿真起来后）：
  source /opt/ros/noetic/setup.bash
  python3 ~/xzy-project/vision_lab/yolo_ros.py

注意：COCO 80 类预训练模型不认识红色靶标/ArUco，不要拿它替代红靶标 HSV 或 ArUco。
"""
import json
import os
import time

import cv2
import numpy as np
import onnxruntime as ort
import rospy
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from std_msgs.msg import String

from yolo_detect import COCO_NAMES, letterbox, nms

BASE = os.path.dirname(os.path.abspath(__file__))


class YoloNode(object):
    def __init__(self):
        self.conf = float(rospy.get_param("~conf", 0.35))
        self.iou = float(rospy.get_param("~iou", 0.45))
        self.image_topic = rospy.get_param("~image_topic", "/camera/rgb/image_raw")
        self.detection_topic = rospy.get_param("~detection_topic", "/vision/yolo_detections")
        self.debug_topic = rospy.get_param("~debug_topic", "/vision/yolo_debug_image")
        self.publish_debug = bool(rospy.get_param("~publish_debug", True))
        self.log_interval = float(rospy.get_param("~log_interval", 5.0))
        model_path = os.path.expanduser(rospy.get_param(
            "~model", os.path.join(BASE, "models", "yolo11n_op19.onnx")))
        if not os.path.isfile(model_path):
            raise SystemExit("找不到模型: %s" % model_path)

        self.session = ort.InferenceSession(model_path, providers=["CPUExecutionProvider"])
        self.input_name = self.session.get_inputs()[0].name
        self.bridge = CvBridge()

        self.pub_det = rospy.Publisher(self.detection_topic, String, queue_size=10)
        self.pub_debug = None
        if self.publish_debug:
            self.pub_debug = rospy.Publisher(self.debug_topic, Image, queue_size=1)
        self.sub = rospy.Subscriber(self.image_topic, Image, self.image_cb,
                                    queue_size=1, buff_size=2 ** 24)

        self.n_frames = 0
        self.sum_ms = 0.0
        self.sum_pre = 0.0
        self.sum_infer = 0.0
        self.sum_post = 0.0
        self.last_log = time.time()
        self.last_dets = []
        rospy.loginfo("yolo_ros 启动: model=%s conf=%.2f iou=%.2f topic=%s",
                      model_path, self.conf, self.iou, self.image_topic)

    def detect(self, img):
        t0 = time.perf_counter()
        canvas, r, left, top = letterbox(img)
        blob = canvas[:, :, ::-1].transpose(2, 0, 1)[None].astype(np.float32) / 255.0
        blob = np.ascontiguousarray(blob)
        t1 = time.perf_counter()

        out = self.session.run(None, {self.input_name: blob})[0]  # (1, 84, N)
        t2 = time.perf_counter()

        pred = out[0].T  # (N, 84): cx, cy, w, h, 80 类分数
        cls_scores = pred[:, 4:]
        cls_ids = cls_scores.argmax(axis=1)
        scores = cls_scores[np.arange(pred.shape[0]), cls_ids]
        mask = scores >= self.conf
        pred = pred[mask]
        cls_ids = cls_ids[mask]
        scores = scores[mask]

        h, w = img.shape[:2]
        if pred.shape[0] > 0:
            cx, cy, bw, bh = pred[:, 0], pred[:, 1], pred[:, 2], pred[:, 3]
            boxes = np.stack([
                (cx - bw / 2.0 - left) / r,
                (cy - bh / 2.0 - top) / r,
                (cx + bw / 2.0 - left) / r,
                (cy + bh / 2.0 - top) / r,
            ], axis=1)
            boxes[:, [0, 2]] = boxes[:, [0, 2]].clip(0, w)
            boxes[:, [1, 3]] = boxes[:, [1, 3]].clip(0, h)
        else:
            boxes = np.zeros((0, 4), dtype=np.float32)

        kept = []
        for cid in np.unique(cls_ids):
            inds = np.where(cls_ids == cid)[0]
            for k in nms(boxes[inds], scores[inds], self.iou):
                kept.append((inds[k], int(cid), float(scores[inds[k]])))
        kept.sort(key=lambda x: x[2], reverse=True)

        dets = []
        vis = img.copy()
        for idx, cid, score in kept:
            x1, y1, x2, y2 = [float(v) for v in boxes[idx]]
            name = COCO_NAMES[cid] if cid < len(COCO_NAMES) else str(cid)
            dets.append({
                "class": name,
                "conf": round(score, 4),
                "box": [round(x1, 1), round(y1, 1), round(x2, 1), round(y2, 1)],
            })
            ix1, iy1, ix2, iy2 = [int(round(v)) for v in (x1, y1, x2, y2)]
            cv2.rectangle(vis, (ix1, iy1), (ix2, iy2), (0, 255, 0), 2)
            cv2.putText(vis, "%s %.2f" % (name, score), (ix1, max(15, iy1 - 5)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)

        t3 = time.perf_counter()
        ms = {"pre": (t1 - t0) * 1000.0, "infer": (t2 - t1) * 1000.0,
              "post": (t3 - t2) * 1000.0, "total": (t3 - t0) * 1000.0}
        return vis, dets, ms

    def image_cb(self, msg):
        try:
            img = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception as e:
            rospy.logwarn_throttle(2.0, "图像转换失败: %s", e)
            return
        vis, dets, ms = self.detect(img)

        stamp = msg.header.stamp if msg.header.stamp else rospy.Time.now()
        payload = {
            "stamp": round(stamp.to_sec(), 3),
            "frame_id": msg.header.frame_id,
            "width": int(img.shape[1]),
            "height": int(img.shape[0]),
            "detections": dets,
        }
        self.pub_det.publish(String(data=json.dumps(payload, ensure_ascii=False)))
        if self.pub_debug is not None:
            try:
                dbg = self.bridge.cv2_to_imgmsg(vis, "bgr8")
                dbg.header = msg.header
                self.pub_debug.publish(dbg)
            except Exception as e:
                rospy.logwarn_throttle(2.0, "调试图发布失败: %s", e)

        self.n_frames += 1
        self.sum_ms += ms["total"]
        self.sum_pre += ms["pre"]
        self.sum_infer += ms["infer"]
        self.sum_post += ms["post"]
        self.last_dets = dets
        now = time.time()
        if now - self.last_log >= self.log_interval:
            dt = now - self.last_log
            n = self.n_frames
            rospy.loginfo("处理 %.1f fps, 平均 %.1f ms/帧 (pre %.1f infer %.1f post %.1f), 最近检出 %d: %s",
                          n / dt, self.sum_ms / n, self.sum_pre / n, self.sum_infer / n,
                          self.sum_post / n, len(dets),
                          ", ".join("%s %.2f" % (d["class"], d["conf"]) for d in dets[:3]))
            self.n_frames = 0
            self.sum_ms = 0.0
            self.sum_pre = 0.0
            self.sum_infer = 0.0
            self.sum_post = 0.0
            self.last_log = now


def main():
    rospy.init_node("yolo_ros")
    YoloNode()
    rospy.spin()


if __name__ == "__main__":
    main()
