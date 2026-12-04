#!/usr/bin/env python3
"""A CSI ribbon camera on /<id>/camera/rgb: the support robot's colour camera (an IMX219,
2026-12-04). The host's `scripts/jetson.sh cam start` captures it through NVIDIA's Argus
(which the Jazzy container lacks) and serves multipart JPEG on 127.0.0.1:7330; this node,
in the container, republishes each frame as:

    /<id>/camera/rgb             sensor_msgs/Image (bgr8): what the operator view's camera
                                 tile asks web_video_server for, the worker's D435 topic name
    /<id>/camera/rgb/compressed  sensor_msgs/CompressedImage (jpeg), as served, no re-encode
    /<id>/camera/camera_info     sensor_msgs/CameraInfo: NOMINAL intrinsics (below), not a
                                 calibration

    python3 nodes/csi_camera.py --robot-id robot_1 [--port 7330]

Colour only, no depth: a drive view, not the D435's mapping input. Sensor-data QoS (best
effort, newest wins) on every publisher, as the repo does for images everywhere: a reliable
image stream can back up its writer, and the snapshot proxy subscribes best effort anyway.
A host server that isn't up, or goes away, is retried every RETRY_S; the node never exits for it.
"""
from __future__ import annotations

import argparse
import socket
import sys
import time

JPEG_SOI, JPEG_EOI = b"\xff\xd8", b"\xff\xd9"
RETRY_S = 2.0
MAX_BUF = 4 * 1024 * 1024     # a frame is ~30-60 KB; more than this buffered = a broken stream

# Nominal pinhole for the 640x480 frame the host serves (1640x1232 binned and scaled, so the
# IMX219's full horizontal FOV, ~62 deg on the stock 3.04 mm lens): fx = 320 / tan(31 deg).
# Waveshare sells this sensor with 77-200 deg lenses too, where this is wrong; calibrate
# before anything measures with it.
WIDTH, HEIGHT, FX = 640, 480, 532.0


def split_jpegs(buf: bytes) -> tuple[list[bytes], bytes]:
    """Complete JPEGs in `buf` (SOI..EOI), and the unconsumed tail. The multipart headers
    between frames are skipped by looking for SOI. Inside a JPEG's entropy-coded data a 0xFF
    is always stuffed (FF 00), so FF D9 appears only as the real end marker; nvjpegenc writes
    no embedded thumbnail that would carry a second one."""
    frames = []
    while True:
        start = buf.find(JPEG_SOI)
        if start < 0:
            return frames, buf[-1:]          # keep a trailing 0xFF that may start an SOI
        end = buf.find(JPEG_EOI, start + 2)
        if end < 0:
            return frames, buf[start:]
        frames.append(buf[start:end + 2])
        buf = buf[end + 2:]


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--robot-id", default="robot_1")
    p.add_argument("--host", default="127.0.0.1")
    p.add_argument("--port", type=int, default=7330)
    args = p.parse_args(argv)

    import cv2
    import numpy as np
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, CompressedImage, Image

    rclpy.init()
    node = rclpy.create_node(f"csi_camera_{args.robot_id}")
    log = node.get_logger()
    base = f"/{args.robot_id}/camera"
    frame_id = f"{args.robot_id}/camera_link"
    pub_img = node.create_publisher(Image, f"{base}/rgb", qos_profile_sensor_data)
    pub_jpg = node.create_publisher(CompressedImage, f"{base}/rgb/compressed", qos_profile_sensor_data)
    pub_info = node.create_publisher(CameraInfo, f"{base}/camera_info", qos_profile_sensor_data)

    info = CameraInfo()
    info.header.frame_id, info.width, info.height = frame_id, WIDTH, HEIGHT
    info.distortion_model, info.d = "plumb_bob", [0.0] * 5
    info.k = [FX, 0.0, WIDTH / 2, 0.0, FX, HEIGHT / 2, 0.0, 0.0, 1.0]
    info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    info.p = [FX, 0.0, WIDTH / 2, 0.0, 0.0, FX, HEIGHT / 2, 0.0, 0.0, 0.0, 1.0, 0.0]

    def publish(jpeg: bytes):
        stamp = node.get_clock().now().to_msg()
        c = CompressedImage()
        c.header.stamp, c.header.frame_id, c.format, c.data = stamp, frame_id, "jpeg", jpeg
        pub_jpg.publish(c)
        if pub_img.get_subscription_count() > 0:      # decode only for someone who wants raw
            bgr = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
            if bgr is None:
                return
            m = Image()
            m.header.stamp, m.header.frame_id = stamp, frame_id
            m.height, m.width = bgr.shape[:2]
            m.encoding, m.is_bigendian, m.step = "bgr8", 0, bgr.shape[1] * 3
            m.data = bgr.tobytes()
            pub_img.publish(m)
        info.header.stamp = stamp
        pub_info.publish(info)

    log.info(f"csi_camera: 127.0.0.1:{args.port} (jetson.sh cam) -> {base}/rgb, {base}/rgb/compressed")
    warned = False
    try:
        while rclpy.ok():
            try:
                sock = socket.create_connection((args.host, args.port), timeout=5.0)
            except OSError as e:
                if not warned:
                    log.warning(f"no camera stream on {args.host}:{args.port} ({e}): "
                                "is `scripts/jetson.sh cam start` running on the host? retrying")
                    warned = True
                time.sleep(RETRY_S)
                continue
            log.info("camera stream connected")
            warned, buf, n, t0 = False, b"", 0, time.monotonic()
            try:
                while rclpy.ok():
                    chunk = sock.recv(65536)
                    if not chunk:
                        raise OSError("stream closed by the host")
                    buf += chunk
                    frames, buf = split_jpegs(buf)
                    if len(buf) > MAX_BUF:
                        buf = b""
                    for f in frames:
                        publish(f)
                        n += 1
                    if time.monotonic() - t0 >= 30.0:
                        log.info(f"camera: {n / (time.monotonic() - t0):.1f} fps")
                        n, t0 = 0, time.monotonic()
            except OSError as e:
                log.warning(f"camera stream lost ({e}); reconnecting")
            finally:
                sock.close()
            time.sleep(RETRY_S)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
