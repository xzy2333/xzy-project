#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""YOLO11n ONNX 单帧检测（CPU，onnxruntime）。

用法：
  python3 yolo_detect.py                       # 笔记本摄像头抓一帧
  python3 yolo_detect.py --source 0
  python3 yolo_detect.py --source path/to.jpg
  python3 yolo_detect.py --conf 0.35 --iou 0.45

输出：
  output/yolo_result.jpg   画框结果
  output/yolo_input.jpg    摄像头抓到的原始帧（--source 为图片时不写）
"""
import argparse
import os
import time

import cv2
import numpy as np
import onnxruntime as ort

BASE = os.path.dirname(os.path.abspath(__file__))

COCO_NAMES = [
    "person", "bicycle", "car", "motorcycle", "airplane", "bus", "train",
    "truck", "boat", "traffic light", "fire hydrant", "stop sign",
    "parking meter", "bench", "bird", "cat", "dog", "horse", "sheep", "cow",
    "elephant", "bear", "zebra", "giraffe", "backpack", "umbrella", "handbag",
    "tie", "suitcase", "frisbee", "skis", "snowboard", "sports ball", "kite",
    "baseball bat", "baseball glove", "skateboard", "surfboard",
    "tennis racket", "bottle", "wine glass", "cup", "fork", "knife", "spoon",
    "bowl", "banana", "apple", "sandwich", "orange", "broccoli", "carrot",
    "hot dog", "pizza", "donut", "cake", "chair", "couch", "potted plant",
    "bed", "dining table", "toilet", "tv", "laptop", "mouse", "remote",
    "keyboard", "cell phone", "microwave", "oven", "toaster", "sink",
    "refrigerator", "book", "clock", "vase", "scissors", "teddy bear",
    "hair drier", "toothbrush",
]


def letterbox(img, size=640):
    h, w = img.shape[:2]
    r = min(size / float(w), size / float(h))
    nw, nh = int(round(w * r)), int(round(h * r))
    resized = cv2.resize(img, (nw, nh), interpolation=cv2.INTER_LINEAR) if (nw, nh) != (w, h) else img
    canvas = np.full((size, size, 3), 114, dtype=np.uint8)
    top = int(round((size - nh) / 2.0))
    left = int(round((size - nw) / 2.0))
    canvas[top:top + nh, left:left + nw] = resized
    return canvas, r, left, top


def nms(boxes, scores, iou_thr):
    order = scores.argsort()[::-1]
    keep = []
    while order.size > 0:
        i = order[0]
        keep.append(i)
        if order.size == 1:
            break
        rest = order[1:]
        xx1 = np.maximum(boxes[i, 0], boxes[rest, 0])
        yy1 = np.maximum(boxes[i, 1], boxes[rest, 1])
        xx2 = np.minimum(boxes[i, 2], boxes[rest, 2])
        yy2 = np.minimum(boxes[i, 3], boxes[rest, 3])
        inter = np.maximum(0.0, xx2 - xx1) * np.maximum(0.0, yy2 - yy1)
        ai = (boxes[i, 2] - boxes[i, 0]) * (boxes[i, 3] - boxes[i, 1])
        ar = (boxes[rest, 2] - boxes[rest, 0]) * (boxes[rest, 3] - boxes[rest, 1])
        iou = inter / (ai + ar - inter + 1e-9)
        order = rest[iou <= iou_thr]
    return keep


def detect(sess, inp_name, img, conf=0.35, iou=0.45):
    t0 = time.perf_counter()
    canvas, r, left, top = letterbox(img)
    blob = canvas[:, :, ::-1].transpose(2, 0, 1)[None].astype(np.float32) / 255.0
    blob = np.ascontiguousarray(blob)
    t1 = time.perf_counter()

    out = sess.run(None, {inp_name: blob})[0]  # (1, 84, N)
    t2 = time.perf_counter()

    pred = out[0].T  # (N, 84): cx, cy, w, h, 80 类分数
    cls_scores = pred[:, 4:]
    cls_ids = cls_scores.argmax(axis=1)
    scores = cls_scores[np.arange(pred.shape[0]), cls_ids]
    mask = scores >= conf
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
        for k in nms(boxes[inds], scores[inds], iou):
            kept.append((inds[k], int(cid), float(scores[inds[k]])))
    kept.sort(key=lambda x: x[2], reverse=True)
    t3 = time.perf_counter()

    vis = img.copy()
    for idx, cid, score in kept:
        x1, y1, x2, y2 = boxes[idx]
        x1, y1, x2, y2 = int(round(x1)), int(round(y1)), int(round(x2)), int(round(y2))
        name = COCO_NAMES[cid] if cid < len(COCO_NAMES) else str(cid)
        cv2.rectangle(vis, (x1, y1), (x2, y2), (0, 255, 0), 2)
        cv2.putText(vis, "%s %.2f" % (name, score), (x1, max(15, y1 - 5)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)
    return vis, kept, boxes, (t1 - t0, t2 - t1, t3 - t2, t3 - t0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--source", default="0", help="摄像头编号或图片路径")
    ap.add_argument("--model", default=os.path.join(BASE, "models", "yolo11n_op19.onnx"))
    ap.add_argument("--conf", type=float, default=0.35)
    ap.add_argument("--iou", type=float, default=0.45)
    ap.add_argument("--repeat", type=int, default=10, help="重复测速次数")
    args = ap.parse_args()

    if args.source.isdigit():
        cap = cv2.VideoCapture(int(args.source))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        img = None
        for _ in range(10):
            ok, frame = cap.read()
            if ok and frame is not None:
                img = frame
                break
            time.sleep(0.1)
        cap.release()
        if img is None:
            raise SystemExit("摄像头抓帧失败: %s" % args.source)
        cv2.imwrite(os.path.join(BASE, "output", "yolo_input.jpg"), img)
        src_desc = "camera %s" % args.source
    else:
        img = cv2.imread(args.source)
        if img is None:
            raise SystemExit("读不到图片: %s" % args.source)
        src_desc = args.source

    sess = ort.InferenceSession(args.model, providers=["CPUExecutionProvider"])
    inp = sess.get_inputs()[0]

    for _ in range(2):
        detect(sess, inp.name, img, args.conf, args.iou)

    times = []
    vis = None
    kept = boxes = None
    for _ in range(args.repeat):
        vis, kept, boxes, t = detect(sess, inp.name, img, args.conf, args.iou)
        times.append(t)

    out_path = os.path.join(BASE, "output", "yolo_result.jpg")
    cv2.imwrite(out_path, vis)

    print("source:", src_desc, " shape:", tuple(img.shape), " 检出:", len(kept))
    for idx, cid, score in kept:
        x1, y1, x2, y2 = boxes[idx]
        print("  %-12s conf=%.3f box=(%.0f,%.0f,%.0f,%.0f)" %
              (COCO_NAMES[cid], score, x1, y1, x2, y2))
    arr = np.array(times) * 1000.0
    print("端到端 ms（含预处理+推理+后处理，不含画图）: mean=%.1f p50=%.1f min=%.1f max=%.1f" %
          (arr[:, 3].mean(), np.median(arr[:, 3]), arr[:, 3].min(), arr[:, 3].max()))
    print("  分项均值 ms: pre=%.1f infer=%.1f post=%.1f" %
          (arr[:, 0].mean(), arr[:, 1].mean(), arr[:, 2].mean()))
    print("已保存:", out_path)


if __name__ == "__main__":
    main()
