#!/usr/bin/env python3
"""ROS1 multi-camera V4L2 publisher for the bus (4x ar0233yuv, /dev/video0..3).

Publishes /camera0~3/color/image_raw and /cameraN/color/camera_info with the
intrinsics stored in configs/calibration/bus_orin_calibration.yaml.
"""
import os, threading, time
from pathlib import Path
import cv2, yaml, rospy
from sensor_msgs.msg import Image, CameraInfo

ROOT = Path(__file__).resolve().parent.parent
CALIB_PATH = os.environ.get(
    "BUS_CALIBRATION_PATH",
    str(ROOT / "configs" / "calibration" / "bus_orin_calibration.yaml"),
)
CAMERAS = list(range(4))
FPS = 10.0

def load_params(i):
    with open(CALIB_PATH, "r", encoding="utf-8") as f:
        data = yaml.safe_load(f) or {}
    cam = (data.get("camera_intrinsics") or {}).get(f"camera{i}", {})
    dist = list(cam.get("dist_coeffs") or [0.0, 0.0, 0.0, 0.0, 0.0])
    dist = (dist + [0.0, 0.0, 0.0, 0.0, 0.0])[:5]
    return {
        "fx": float(cam.get("fx", 0.0)),
        "fy": float(cam.get("fy", 0.0)),
        "cx": float(cam.get("cx", 0.0)),
        "cy": float(cam.get("cy", 0.0)),
        "width": int(cam.get("width", 1920)),
        "height": int(cam.get("height", 1080)),
        "dist": [float(x) for x in dist],
    }

def worker(i):
    prm = load_params(i)
    img_pub = rospy.Publisher(f"/camera{i}/color/image_raw", Image, queue_size=2)
    info_pub = rospy.Publisher(f"/camera{i}/color/camera_info", CameraInfo, queue_size=2)
    cap = cv2.VideoCapture(i, cv2.CAP_V4L2)
    if not cap.isOpened():
        rospy.logerr(f"camera{i}: failed to open /dev/video{i}")
        return
    # NOTE: GMSL ar0233yuv V4L2 nodes (vi-output) are pre-configured by the kernel driver;
    # calling cap.set(width/height/fps) resets streaming and causes select() timeout.
    try:
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 2)
    except Exception:
        pass
    rospy.loginfo(f"camera{i}: opened /dev/video{i}, publishing /camera{i}/color/image_raw @ {FPS}Hz")
    period = 1.0 / FPS
    nxt = time.time()
    while not rospy.is_shutdown():
        ok, frame = cap.read()
        if not ok or frame is None:
            rospy.logwarn_throttle(1.0, f"camera{i}: read failed")
            continue
        now = rospy.Time.now()
        h, w = frame.shape[:2]
        img = Image()
        img.header.stamp = now
        img.header.frame_id = "camera_frame"
        img.height, img.width = h, w
        img.encoding = "bgr8"
        img.is_bigendian = 0
        img.step = w * 3
        img.data = frame.tobytes()
        img_pub.publish(img)
        ci = CameraInfo()
        ci.header = img.header
        ci.width, ci.height = w, h
        ci.distortion_model = "plumb_bob"
        ci.D = prm["dist"]
        ci.K = [prm["fx"], 0.0, prm["cx"], 0.0, prm["fy"], prm["cy"], 0.0, 0.0, 1.0]
        ci.R = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        ci.P = [prm["fx"], 0.0, prm["cx"], 0.0, 0.0, prm["fy"], prm["cy"], 0.0, 0.0, 0.0, 1.0, 0.0]
        info_pub.publish(ci)
        nxt += period
        dt = nxt - time.time()
        if dt > 0:
            time.sleep(dt)
        else:
            nxt = time.time()
    cap.release()

if __name__ == "__main__":
    rospy.init_node("bus_camera_pub4", anonymous=False)
    threads = [threading.Thread(target=worker, args=(i,), daemon=True) for i in CAMERAS]
    for t in threads:
        t.start()
    rospy.spin()
