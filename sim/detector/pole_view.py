#!/usr/bin/env python3
"""The "pole camera" window: what the pole's pan-tilt camera sees, with the
detector's boxes drawn on it, like the "YOLO detections" panel of the old
Gazebo simulation.

Each detection message (yolo_msgs/DetectionArray on /pole/detections, from
yolo_ros or synthetic_detect.py) carries the stamp of the camera frame it
was found in, so the boxes are drawn on that very frame: the best box
(the one pole_tracking_sim uses) in green with its confidence, any others in
orange. The drone is small at range, so the best box is also shown
magnified in the top right corner. Frames the detector did not report on
are shown with "no detection". The line at the top gives the detector and
the fused estimate's error against the truth (TF enu -> drone).

The frames are also published on /pole/camera/annotated (rviz2 shows them).

    pole_view.py [--detector yolo] [--scale 0.5] [--no-window]

Runs with ROS 2 and yolo_ros's workspace sourced (yolo_msgs), as
pole_tracking.launch.py does, with the system Python (its OpenCV has a GUI).
"""
import argparse
import math
import os
import threading
import time
from collections import OrderedDict

import cv2
import rclpy
import rclpy.executors
import rclpy.time
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from tf2_ros import Buffer, TransformException, TransformListener
from yolo_msgs.msg import DetectionArray

CAMERA_IMAGE = "/airsim_node/drone/pole_Scene/image"
WINDOW = "pole camera"
GREEN, ORANGE, RED, WHITE = (60, 220, 40), (0, 150, 255), (60, 60, 255), (255, 255, 255)  # BGR
FRAMES_KEPT = 3.0     # s of camera frames kept for their detections (YOLO lags)
NO_DETECTION = 0.5    # s without a detection message: show the newest frame bare


def key(stamp):
    return stamp.sec, stamp.nanosec


def spin_quietly(node):
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


def draw(img, detections, scale, status, empty="no detection"):
    """The frame (BGR, full size) with the boxes, the zoom and the status line,
    scaled by `scale`."""
    h, w = img.shape[:2]
    # Sized for the full frame so they stay readable after scaling down.
    thick = max(1, round(1.5 / scale))
    font = 0.6 / scale
    pad = round(6 / scale)  # keep the lines off the drone itself
    boxes = []
    for d in detections:
        c, s = d.bbox.center.position, d.bbox.size
        half_w, half_h = max(s.x, 8) / 2, max(s.y, 8) / 2
        boxes.append((round(c.x - half_w), round(c.y - half_h), round(c.x + half_w), round(c.y + half_h),
                      d.score, d.class_name or "drone"))
    best = max(range(len(boxes)), key=lambda i: boxes[i][4]) if boxes else None

    inset = None
    if best is not None:
        # Crop before drawing, so the magnified view shows the raw pixels.
        x0, y0, x1, y1 = boxes[best][:4]
        half = max(x1 - x0, y1 - y0, 20)
        cx, cy = (x0 + x1) // 2, (y0 + y1) // 2
        ox, oy = max(cx - half, 0), max(cy - half, 0)
        crop = img[oy:cy + half, ox:cx + half]
        if crop.size:
            side = round(h * 0.4)
            inset = cv2.resize(crop, (side, side), interpolation=cv2.INTER_NEAREST)
            k = side / crop.shape[1], side / crop.shape[0]
            cv2.rectangle(inset, (round((x0 - ox) * k[0]), round((y0 - oy) * k[1])),
                          (round((x1 - ox) * k[0]), round((y1 - oy) * k[1])), GREEN, thick)
    img = img.copy()
    for i, (x0, y0, x1, y1, score, name) in enumerate(boxes):
        colour = GREEN if i == best else ORANGE
        cv2.rectangle(img, (x0 - pad, y0 - pad), (x1 + pad, y1 + pad), colour, thick)
        cv2.putText(img, "%s %.2f" % (name, score), (x0 - pad, max(y0 - 2 * pad, round(60 / scale))),
                    cv2.FONT_HERSHEY_SIMPLEX, font, colour, thick, cv2.LINE_AA)
    if best is None:
        cv2.putText(img, empty, (round(20 / scale), round(60 / scale)),
                    cv2.FONT_HERSHEY_SIMPLEX, font, RED, thick, cv2.LINE_AA)
    if inset is not None:
        side = inset.shape[0]
        margin = round(10 / scale)
        img[margin:margin + side, w - margin - side:w - margin] = inset
        cv2.rectangle(img, (w - margin - side, margin), (w - margin, margin + side), WHITE, thick)
        cv2.putText(img, "zoom", (w - margin - side, margin + side + round(24 / scale)),
                    cv2.FONT_HERSHEY_SIMPLEX, font, GREEN, thick, cv2.LINE_AA)
    cv2.putText(img, status, (round(20 / scale), round(28 / scale)),
                cv2.FONT_HERSHEY_SIMPLEX, font, WHITE, thick, cv2.LINE_AA)
    if scale != 1:
        img = cv2.resize(img, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
    return img


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--detector", default="yolo", help="its name, for the status line")
    ap.add_argument("--scale", type=float, default=0.5, help="window size relative to the camera")
    ap.add_argument("--no-window", action="store_true", help="only publish /pole/camera/annotated")
    args, ros_args = ap.parse_known_args()

    lock = threading.Lock()
    frames = OrderedDict()           # stamp -> (header, BGR image), the newest last
    shown = {"stamp": None, "detected": 0.0, "message": False}
    results = []                     # detection messages to draw, in arrival order
    error = {"value": None}

    rclpy.init(args=ros_args)
    node = Node("pole_view")
    bridge = CvBridge()
    tf = Buffer()
    TransformListener(tf, node)
    pub = node.create_publisher(Image, "/pole/camera/annotated", 2)

    def on_image(msg):
        img = bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        with lock:
            frames[key(msg.header.stamp)] = (msg.header, img)
            while next(iter(frames))[0] + next(iter(frames))[1] * 1e-9 < t - FRAMES_KEPT:
                frames.popitem(last=False)

    def on_detections(msg):
        with lock:
            results.append(msg)

    def on_fused(msg):
        try:
            t = tf.lookup_transform(msg.header.frame_id, "drone", rclpy.time.Time.from_msg(msg.header.stamp))
        except TransformException:
            return
        p, q = msg.pose.position, t.transform.translation
        error["value"] = math.dist((p.x, p.y, p.z), (q.x, q.y, q.z))

    node.create_subscription(Image, CAMERA_IMAGE, on_image, qos_profile_sensor_data)
    node.create_subscription(DetectionArray, "/pole/detections", on_detections, 20)
    node.create_subscription(PoseStamped, "/pole/fused", on_fused, 20)
    spinner = threading.Thread(target=spin_quietly, args=(node,), daemon=True)
    spinner.start()

    window = not args.no_window
    if window:
        cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO | cv2.WINDOW_GUI_NORMAL)
        cv2.resizeWindow(WINDOW, round(1920 * args.scale), round(1080 * args.scale))

    def status():
        e = error["value"]
        return "pole camera  |  detector: %s  |  fused error: %s" % (
            args.detector, "-" if e is None else "%.2f m" % e)

    def show(header, img, detections):
        empty = "no detection" if shown["message"] else "waiting for the detector"
        out = draw(img, detections, args.scale, status(), empty)
        msg = bridge.cv2_to_imgmsg(out, encoding="bgr8")
        msg.header = header
        pub.publish(msg)
        if window:
            cv2.imshow(WINDOW, out)

    try:
        while rclpy.ok():
            now = time.time()
            with lock:
                todo, results[:] = list(results), []
                newest = next(reversed(frames.items()), None)
                found = [(m, frames.get(key(m.header.stamp))) for m in todo]
            for msg, frame in found:
                shown["message"] = True
                if frame is not None:  # else the frame is gone already
                    show(frame[0], frame[1], msg.detections)
                    shown["stamp"] = key(msg.header.stamp)
                    if msg.detections:
                        shown["detected"] = now
            # Nothing reported for a while (missed frames, the detector still
            # loading): the newest frame, bare.
            if newest is not None and now - shown["detected"] > NO_DETECTION and newest[0] != shown["stamp"] \
                    and not any(f is not None for _, f in found):
                header, img = newest[1]
                show(header, img, [])
                shown["stamp"] = newest[0]
            if window:
                cv2.waitKey(15)
                if cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                    window = False  # closed: carry on publishing only
                    cv2.destroyAllWindows()
            else:
                time.sleep(0.015)
    except KeyboardInterrupt:
        pass
    try:
        rclpy.try_shutdown()
    except RuntimeError:
        pass
    spinner.join(timeout=2)


if __name__ == "__main__":
    if "QT_QPA_PLATFORM" not in os.environ and os.environ.get("DISPLAY"):
        os.environ["QT_QPA_PLATFORM"] = "xcb"  # OpenCV's Qt has no Wayland plugin
    main()
