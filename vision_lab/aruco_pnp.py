#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""ArUco 标记检测 + PnP 位姿估计（笔记本摄像头，使用第 1 步标定内参）。

用法：
  python3 aruco_pnp.py --source 0 --marker-size 0.05
  python3 aruco_pnp.py --source some.jpg --marker-size 0.05 --id 0

--marker-size 是标记黑色方块的实际边长（米）。
输出 output/aruco_result.jpg（画框+坐标轴）、output/aruco_input.jpg（摄像头原帧）。
"""
import argparse
import os
import time

import cv2
import numpy as np

BASE = os.path.dirname(os.path.abspath(__file__))


def load_camera(path):
    fs = cv2.FileStorage(path, cv2.FILE_STORAGE_READ)
    if not fs.isOpened():
        raise SystemExit("打不开标定文件: %s" % path)
    K = fs.getNode("camera_matrix").mat()
    D = fs.getNode("distortion_coefficients").mat()
    fs.release()
    return K, D


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--source", default="0", help="摄像头编号或图片路径")
    ap.add_argument("--marker-size", type=float, default=0.05, help="黑色方块边长（米）")
    ap.add_argument("--id", type=int, default=0, help="要跟踪的 marker id")
    ap.add_argument("--camera", default=os.path.join(BASE, "output", "camera_params.yaml"))
    args = ap.parse_args()

    K, D = load_camera(args.camera)
    print("相机内参 fx=%.2f fy=%.2f cx=%.2f cy=%.2f" %
          (K[0, 0], K[1, 1], K[0, 2], K[1, 2]))

    if args.source.isdigit():
        cap = cv2.VideoCapture(int(args.source))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        img = None
        for _ in range(10):
            ok, frame = cap.read()
            if ok and frame is not None:
                time.sleep(0.2)
                ok, frame = cap.read()
                if ok and frame is not None:
                    img = frame
                    break
        cap.release()
        if img is None:
            raise SystemExit("摄像头抓帧失败")
        cv2.imwrite(os.path.join(BASE, "output", "aruco_input.jpg"), img)
    else:
        img = cv2.imread(args.source)
        if img is None:
            raise SystemExit("读不到图片: %s" % args.source)

    aruco_dict = cv2.aruco.Dictionary_get(cv2.aruco.DICT_4X4_50)
    params = cv2.aruco.DetectorParameters_create()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX

    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    corners, ids, _ = cv2.aruco.detectMarkers(gray, aruco_dict, parameters=params)
    vis = img.copy()
    found = False
    if ids is not None and len(ids) > 0:
        cv2.aruco.drawDetectedMarkers(vis, corners, ids)
        rvecs, tvecs, _ = cv2.aruco.estimatePoseSingleMarkers(corners, args.marker_size, K, D)
        print("检测到 marker ids:", [int(x) for x in ids.flatten()])
        for i, cid in enumerate(ids.flatten()):
            rvec = rvecs[i].reshape(3, 1)
            tvec = tvecs[i].reshape(3, 1)
            R, _ = cv2.Rodrigues(rvec)
            depth = float(tvec[2])
            dist = float(np.linalg.norm(tvec))
            normal = R[:, 2]
            if int(cid) == args.id:
                found = True
                cv2.drawFrameAxes(vis, K, D, rvec, tvec, args.marker_size * 0.5)
                # marker 原点在相机光学坐标系(右x/下y/前z)下的位置
                print("marker %d: t_cam=(%+.4f, %+.4f, %+.4f) m, 直线距离=%.4f m, 深度 z=%.4f m" %
                      (int(cid), tvec[0, 0], tvec[1, 0], tvec[2, 0], dist, depth))
                print("  rvec=(%+.4f, %+.4f, %+.4f) rad, marker 法向(相机系)=(%+.3f, %+.3f, %+.3f)" %
                      (rvec[0, 0], rvec[1, 0], rvec[2, 0], normal[0], normal[1], normal[2]))

    out_path = os.path.join(BASE, "output", "aruco_result.jpg")
    cv2.imwrite(out_path, vis)
    print("已保存:", out_path)
    if not found:
        raise SystemExit("未检测到 id=%d 的 marker（或图片里没有标记）" % args.id)


if __name__ == "__main__":
    main()
