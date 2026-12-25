#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""笔记本摄像头内参标定（OpenCV，无 ROS 依赖）。

用法：
    python3 calibrate_camera.py
    python3 calibrate_camera.py --captures output/captures/corners.npz   # 用已保存角点重算

采集：空格采一帧（建议 12~20 帧，棋盘格出现在画面不同位置/角度），q/ESC 结束。
标定：先全量标定，逐帧算重投影误差；把超过 --outlier-threshold（默认 1.0 px）
      的异常帧剔除后重新标定，并在报告里写清楚剔了哪些帧。
输出（vision_lab/output/）：
    camera_params.yaml          内参矩阵、畸变系数、图像尺寸、RMS
    calibration_report.txt      每帧误差、保留/剔除帧号
    undistort_before_after.jpg  去畸变前后对比（取最后一帧保留帧）
    captures/                   原始角点 corners.npz + 采集帧 jpg（便于重算/复查）
"""
import argparse
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))


def parse_args():
    p = argparse.ArgumentParser(description="笔记本摄像头内参标定")
    p.add_argument("--camera", type=int, default=0, help="摄像头编号，默认 0")
    p.add_argument("--corners", type=int, nargs=2, default=[9, 6],
                   metavar=("COLS", "ROWS"), help="棋盘格内角点数，默认 9 6")
    p.add_argument("--square-size", type=float, default=0.025,
                   help="方格边长（米），默认 0.025（25 mm）")
    p.add_argument("--min-frames", type=int, default=10, help="最少采集帧数，默认 10")
    p.add_argument("--width", type=int, default=640)
    p.add_argument("--height", type=int, default=480)
    p.add_argument("--outlier-threshold", type=float, default=1.0,
                   help="逐帧平均重投影误差超过该值（px）视为异常帧并剔除，默认 1.0")
    p.add_argument("--no-auto-reject", action="store_true", help="不自动剔除异常帧")
    p.add_argument("--captures", default="", help="已有 corners.npz，跳过采集直接重算")
    p.add_argument("--out", default=os.path.join(HERE, "output"))
    return p.parse_args()


def open_camera(index, width, height):
    cap = cv2.VideoCapture(index, cv2.CAP_V4L2)
    if not cap.isOpened():
        cap = cv2.VideoCapture(index)
    if not cap.isOpened():
        return None
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    return cap


def capture(args, cols, rows, objp):
    cap_dir = os.path.join(args.out, "captures")
    os.makedirs(cap_dir, exist_ok=True)
    cap = open_camera(args.camera, args.width, args.height)
    if cap is None:
        print("打不开摄像头，检查编号或权限。")
        return None
    actual_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    actual_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    print("摄像头已打开: %dx%d" % (actual_w, actual_h))
    print("操作: 把棋盘格（手机全屏或打印件）举在镜头前，完整 9x6 内角点可见时按 空格 采集，")
    print("      每次换位置/角度/距离，采 12~20 帧；按 q 或 ESC 结束并标定。")

    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
    flags = cv2.CALIB_CB_ADAPTIVE_THRESH + cv2.CALIB_CB_NORMALIZE_IMAGE
    img_points, obj_points, frames = [], [], []
    image_size = None

    while True:
        ok, frame = cap.read()
        if not ok:
            print("读取帧失败，退出。")
            break
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        image_size = (gray.shape[1], gray.shape[0])
        found, corners = cv2.findChessboardCorners(gray, (cols, rows), flags)
        vis = frame.copy()
        if found:
            corners = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)
            cv2.drawChessboardCorners(vis, (cols, rows), corners, True)
        status = "BOARD FOUND" if found else "no board"
        cv2.putText(vis, "captured: %d   %s" % (len(img_points), status),
                    (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                    (0, 200, 0) if found else (0, 0, 255), 2)
        cv2.putText(vis, "SPACE=capture   q/ESC=finish",
                    (10, vis.shape[0] - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2)
        cv2.imshow("camera calibration", vis)

        key = cv2.waitKey(1) & 0xFF
        if key == ord(" "):
            if found:
                idx = len(img_points) + 1
                img_points.append(corners)
                obj_points.append(objp.copy())
                frames.append(frame.copy())
                cv2.imwrite(os.path.join(cap_dir, "frame_%02d.jpg" % idx), frame)
                print("已采集第 %d 帧（若画面糊了/手抖，这一帧后面会被误差检查发现）" % idx)
            else:
                print("当前画面没检测到完整棋盘格，未采集。")
        elif key in (ord("q"), 27):
            break

    cap.release()
    cv2.destroyAllWindows()

    if len(img_points) < args.min_frames:
        print("只采集了 %d 帧（至少需要 %d 帧），未标定。" % (len(img_points), args.min_frames))
        return None

    # 保存角点与帧，便于事后重算/剔除异常帧
    corners_npz = os.path.join(cap_dir, "corners.npz")
    np.savez_compressed(
        corners_npz,
        corners=np.array([c.reshape(-1, 2) for c in img_points], dtype=np.float32),
        image_size=np.array(image_size, dtype=np.int32),
    )
    print("已保存角点：", corners_npz)
    return img_points, obj_points, frames, image_size, cap_dir


def load_captures(path, cols, rows, objp):
    data = np.load(path)
    corners = data["corners"]
    image_size = tuple(int(v) for v in data["image_size"])
    if corners.shape[1] != cols * rows:
        print("角点数不匹配：文件 %d，参数 %dx%d=%d"
              % (corners.shape[1], cols, rows, cols * rows))
        return None
    img_points = [corners[i].reshape(-1, 1, 2) for i in range(corners.shape[0])]
    obj_points = [objp.copy() for _ in range(corners.shape[0])]
    frames = []
    cap_dir = os.path.dirname(os.path.abspath(path))
    for i in range(corners.shape[0]):
        frame = cv2.imread(os.path.join(cap_dir, "frame_%02d.jpg" % (i + 1)))
        frames.append(frame)
    return img_points, obj_points, frames, image_size, cap_dir


def run_calibration(obj_points, img_points, image_size):
    rms, mtx, dist, rvecs, tvecs = cv2.calibrateCamera(
        obj_points, img_points, image_size, None, None)
    errors = []
    for i in range(len(obj_points)):
        proj, _ = cv2.projectPoints(obj_points[i], rvecs[i], tvecs[i], mtx, dist)
        err = float(np.mean(np.linalg.norm(
            proj.reshape(-1, 2) - img_points[i].reshape(-1, 2), axis=1)))
        errors.append(err)
    return float(rms), mtx, dist, rvecs, tvecs, errors


def main():
    args = parse_args()
    cols, rows = args.corners
    os.makedirs(args.out, exist_ok=True)

    objp = np.zeros((cols * rows, 3), np.float32)
    objp[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * args.square_size

    if args.captures:
        loaded = load_captures(args.captures, cols, rows, objp)
    else:
        loaded = capture(args, cols, rows, objp)
    if loaded is None:
        return 1
    img_points, obj_points, frames, image_size, cap_dir = loaded
    n_all = len(img_points)

    # 1) 先全量标定，看每帧误差
    rms_all, mtx_all, dist_all, _, _, errors_all = run_calibration(
        obj_points, img_points, image_size)

    keep = list(range(n_all))
    dropped = []
    rms, mtx, dist, errors = rms_all, mtx_all, dist_all, errors_all
    if not args.no_auto_reject:
        bad = [i for i, e in enumerate(errors_all) if e > args.outlier_threshold]
        if bad:
            keep = [i for i in range(n_all) if i not in bad]
            dropped = bad
            if len(keep) < args.min_frames:
                print("异常帧过多：%d/%d 帧超过 %.2f px，剩余 %d 帧不足 %d，建议重新采集。"
                      % (len(bad), n_all, args.outlier_threshold, len(keep), args.min_frames))
                for i in bad:
                    print("  帧 %02d 平均误差 %.4f px" % (i + 1, errors_all[i]))
                return 1
            rms, mtx, dist, _, _, errors = run_calibration(
                [obj_points[i] for i in keep], [img_points[i] for i in keep], image_size)

    # 2) 保存结果：报告逐帧标注（保留/剔除）
    yaml_path = os.path.join(args.out, "camera_params.yaml")
    fs = cv2.FileStorage(yaml_path, cv2.FILE_STORAGE_WRITE)
    fs.write("image_width", image_size[0])
    fs.write("image_height", image_size[1])
    fs.write("camera_matrix", mtx)
    fs.write("distortion_coefficients", dist)
    fs.write("rms_reprojection_error", rms)
    fs.write("frames_used", len(keep))
    fs.write("frames_dropped", len(dropped))
    fs.write("pattern_inner_corners", "%dx%d" % (cols, rows))
    fs.write("square_size_m", args.square_size)
    fs.release()

    report_path = os.path.join(args.out, "calibration_report.txt")
    with open(report_path, "w", encoding="utf-8") as f:
        f.write("frames_captured: %d\n" % n_all)
        f.write("frames_used: %d\n" % len(keep))
        f.write("frames_dropped: %s\n" % (", ".join("%02d" % (i + 1) for i in dropped) or "none"))
        f.write("outlier_threshold_px: %.2f%s\n"
                % (args.outlier_threshold, " (auto-reject disabled)" if args.no_auto_reject else ""))
        f.write("rms_reprojection_error_px: %.4f\n" % rms)
        f.write("mean_reprojection_error_px: %.4f\n" % float(np.mean(errors)))
        f.write("rms_before_reject_px: %.4f\n" % rms_all)
        f.write("camera_matrix:\n%s\n" % mtx)
        f.write("distortion_coefficients:\n%s\n" % dist)
        f.write("per_frame_mean_error_px (final calibration, all frames):\n")
        for i in range(n_all):
            tag = "keep" if i in keep else "DROP"
            f.write("  %02d: %.4f  %s\n" % (i + 1, errors_all[i], tag))
        if dropped:
            f.write("per_frame_mean_error_px (after reject, kept frames):\n")
            for k, i in enumerate(keep):
                f.write("  %02d: %.4f\n" % (i + 1, errors[k]))

    sample_idx = keep[-1]
    sample = frames[sample_idx]
    if sample is not None:
        undist = cv2.undistort(sample, mtx, dist)
        cv2.imwrite(os.path.join(args.out, "undistort_before_after.jpg"),
                    np.hstack([sample, undist]))

    print("")
    print("采集 %d 帧，保留 %d 帧，剔除 %s"
          % (n_all, len(keep), [i + 1 for i in dropped] or "无"))
    print("全量 RMS %.4f px -> 剔除后 RMS %.4f px（逐帧平均误差 %.4f px）"
          % (rms_all, rms, float(np.mean(errors))))
    print("相机内参 K =")
    print(mtx)
    print("畸变系数 =", dist.ravel())
    print("已保存：", yaml_path)
    print("已保存：", report_path)
    print("角点数据：", os.path.join(cap_dir, "corners.npz"))
    return 0


if __name__ == "__main__":
    sys.exit(main())
