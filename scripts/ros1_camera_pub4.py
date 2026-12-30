#!/usr/bin/env python3
"""ROS1 multi-camera V4L2 publisher for LicTruck (4x ar0233yuv, /dev/video0..3).
Publishes the same topic names and calibration as LicTruck camera_dev_params_*.yaml.
"""
import os, threading, time
import cv2, yaml, rospy
from sensor_msgs.msg import Image, CameraInfo

CFG_DIR = "/home/nvidia/work/LicTruck/src/camera_dev/config"
CAMERAS = list(range(4))
FPS = 10.0

def load_params(i):
    p = os.path.join(CFG_DIR, f"camera_dev_params_{i}.yaml")
    with open(p, "r", encoding="utf-8") as f:
        d = yaml.safe_load(f)
    cp = d.get("camera_params", {})
    di = d.get("device_info", {})
    return {
        "fx": float(cp["fx"]), "fy": float(cp["fy"]),
        "cx": float(cp["cx"]), "cy": float(cp["cy"]),
        "k1": float(cp.get("ra_distortion1", 0.0)),
        "k2": float(cp.get("ra_distortion2", 0.0)),
        "p1": float(cp.get("tan_distortion1", 0.0)),
        "p2": float(cp.get("tan_distortion2", 0.0)),
        "width": int(di.get("image_width", 1920)),
        "height": int(di.get("image_height", 1080)),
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
        ci.D = [prm["k1"], prm["k2"], prm["p1"], prm["p2"], 0.0]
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
    rospy.init_node("lictruck_camera_pub4", anonymous=False)
    threads = [threading.Thread(target=worker, args=(i,), daemon=True) for i in CAMERAS]
    for t in threads:
        t.start()
    rospy.spin()
