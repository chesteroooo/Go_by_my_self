#!/usr/bin/env python3
# =============================================================================
# aurora_sensor_bridge.py — publish the Aurora's camera + depth + 3D points as
# ROS topics, by talking to the Aurora Remote SDK DIRECTLY (ctypes, no catkin).
#
# WHY THIS EXISTS
#   The vendor ROS node (slamware_ros_sdk) does NOT use the Aurora Remote SDK at
#   all — grep it for `slamtec_aurora_sdk_dataprovider_` and you get nothing; it
#   goes through the older Slamware interface. That older path is what SIGSEGVs
#   ~1 s after "whole explore map synchronized" when you set
#   `no_preview_image:=false` to get images (reproduced 3/3, 2026-08-05).
#   The crash is in THAT wrapper, not in the SDK and not in the device.
#
#   So: leave `no_preview_image=true` in aurora_slam.launch (SLAM stays stable)
#   and get the images from here instead. Measured 2026-11-27 on the Jetson:
#   a second SDK session coexists with the running ROS node without disturbing
#   it (/robot_pose stayed 14.4 -> 15.5 Hz across repeated connects). The
#   "only ONE client can hold the Aurora" rule does NOT apply to this path.
#
# WHAT YOU GET (all on ONE pixel grid, 416x224, ~14 fps, over Ethernet —
#               zero USB ports, zero Jetson GPU):
#   /aurora/rect/image_raw   bgr8    416x224  colour, fisheye ALREADY undistorted
#   /aurora/rect/depth       32FC1   416x224  metres
#   /aurora/rect/points      PointCloud2      metric XYZ, one point per pixel
#   /aurora/preview/image_raw bgr8   640x480  wide fisheye view (--preview)
#   /aurora/semantic/label_map mono8 640x480  RAW class ids from the on-device
#                                    segmenter (7.5 fps). NOT colourised.
#   /aurora/semantic/labels  String (latched) {"label_set", "names"} id->name table
#
#   The rectified image is fetched with the depth frame's own timestamp, so the
#   colour/depth/XYZ triple is frame-exact — no alignment step, which is what
#   cost a whole CPU core on the D435i (`align_depth:=true` measured 91% of one
#   core; depth-only was ~5%).
#
#   POINT3D hands back metric XYZ per pixel, so none of this needs camera
#   intrinsics. That matters: the rectified image is 416x224, which is NOT a
#   proportional scale of the 640x480 calibration (640/416=1.54, 480/224=2.14),
#   so its intrinsics are not derivable from get_camera_calibration(). Use the
#   points, not a hand-rolled projection.
#
# TWO SDK GOTCHAS THIS HANDLES (both cost real debugging time):
#   1. peek_camera_preview_image() REQUIRES a caller-provided buffer. Passing
#      NULL to query the descriptor first returns -2 INVALID_ARGUMENT, not the
#      size. Allocate up front.
#   2. Enhanced imaging (depth + semantic) is NOT delivered to a session until
#      that session calls set_enhanced_imaging_subscription(). Without it
#      wait_next_frame() just returns -5 TIMEOUT forever, even while the vendor
#      ROS node is happily publishing depth at 14 Hz.
#
# Usage (robot up, same ROS master):
#   source /opt/ros/noetic/setup.bash
#   python3 aurora_sensor_bridge.py                  # image + depth + points
#   python3 aurora_sensor_bridge.py --preview        # also the 640x480 wide view
#   python3 aurora_sensor_bridge.py --no-points      # drop the cloud (cheapest)
#   python3 aurora_sensor_bridge.py --decimate 1     # full-density cloud
# Ctrl+C to quit.
# =============================================================================
import argparse
import ctypes as C
import json
import os
import sys
import time

import numpy as np

try:
    import rospy
    from sensor_msgs.msg import Image, PointCloud2, PointField
    from std_msgs.msg import String
except ModuleNotFoundError:
    sys.exit("rospy not found — source ROS first:\n  source /opt/ros/noetic/setup.bash")

# Default install path of the vendor SDK (built per CLAUDE.md "Aurora S Visual SLAM").
SDK_LIB = os.path.expanduser(
    "~/aurora_ros/src/aurora_remote_public/lib/linux_aarch64/libslamtec_aurora_remote_sdk.so")

AURORA_IP = "192.168.11.1"
AURORA_PORT = 7447                       # SLAMTEC_AURORA_SDK_REMOTE_SERVER_DEFAULT_PORT

ENHANCED_IMAGE_TYPE_DEPTH = 1            # slamtec_aurora_sdk_enhanced_image_type
ENHANCED_IMAGE_TYPE_SEMANTIC = 2
DEPTHCAM_FRAME_TYPE_DEPTH_MAP = 0        # slamtec_aurora_sdk_depthcam_frame_type
DEPTHCAM_FRAME_TYPE_POINT3D = 1

ERRORCODE = {0: "OK", -1: "OP_FAILED", -2: "INVALID_ARGUMENT", -3: "NOT_SUPPORTED",
             -4: "NOT_IMPLEMENTED", -5: "TIMEOUT", -6: "IO_ERROR", -7: "NOT_READY",
             -8: "INSUFFICIENT_BUFFER"}

# The frame the Aurora stamps on depth is `camera_depth_optical_frame`, which
# NOTHING publishes a transform for — verified: tf_echo says it "does not exist"
# while aurora_camera_left/right and aurora_imu_link do. Publishing under that
# name again would just reproduce the dangling frame, so use our own name and
# let the caller add the static edge (see --frame and the note in the README).
DEFAULT_FRAME = "aurora_depth_optical_frame"


# ----------------------------------------------------------------- ctypes ---
class SessionConfig(C.Structure):
    _fields_ = [("version", C.c_uint32), ("creation_flags", C.c_uint64)]


class Listener(C.Structure):
    # user_data + 12 callback pointers; all NULL since we poll rather than
    # subscribe to callbacks.
    _fields_ = [("user_data", C.c_void_p)] + [("cb%d" % i, C.c_void_p) for i in range(12)]


class ConnectionInfo(C.Structure):
    _fields_ = [("protocol_type", C.c_char * 16), ("address", C.c_char * 64),
                ("port", C.c_uint16)]


class ServerConnectionInfo(C.Structure):
    _fields_ = [("connection_info", ConnectionInfo * 8), ("connection_count", C.c_uint32)]


class ImageDesc(C.Structure):
    _fields_ = [("width", C.c_uint32), ("height", C.c_uint32), ("stride", C.c_uint32),
                ("format", C.c_uint32), ("data_size", C.c_uint32)]


class StereoImagePairDesc(C.Structure):
    _fields_ = [("timestamp_ns", C.c_uint64), ("is_stereo", C.c_uint32),
                ("left", ImageDesc), ("right", ImageDesc)]


class StereoImagePairBuffer(C.Structure):
    _fields_ = [("imgdata_left", C.c_void_p), ("imgdata_right", C.c_void_p),
                ("imgdata_left_size", C.c_size_t), ("imgdata_right_size", C.c_size_t)]


class EnhancedFrameDesc(C.Structure):
    _fields_ = [("timestamp_ns", C.c_uint64), ("image_desc", ImageDesc)]


class EnhancedFrameBuffer(C.Structure):
    _fields_ = [("frame_data", C.c_void_p), ("frame_data_size", C.c_size_t)]


class DepthcamConfigInfo(C.Structure):
    _fields_ = [("fps", C.c_float), ("frame_skip", C.c_int), ("image_width", C.c_int),
                ("image_height", C.c_int), ("binded_cam_id", C.c_int)]


class SemanticLabelName(C.Structure):
    _fields_ = [("name", C.c_char * 64)]


class SemanticLabelInfo(C.Structure):
    _fields_ = [("label_count", C.c_size_t), ("label_names", SemanticLabelName * 256)]


class AuroraSDK(object):
    """Thin ctypes wrapper over the bits of the Remote SDK this bridge needs."""

    def __init__(self, lib_path=SDK_LIB):
        if not os.path.exists(lib_path):
            sys.exit("Aurora SDK not found at %s\n"
                     "Build the vendor workspace first (see CLAUDE.md)." % lib_path)
        self.lib = C.CDLL(lib_path)
        self.lib.slamtec_aurora_sdk_create_session.restype = C.c_void_p
        self.lib.slamtec_aurora_sdk_dataprovider_semantic_segmentation_get_label_set_name \
            .restype = C.c_size_t
        self.handle = None
        # The SDK keeps the listener and the server-connection struct it is
        # handed and reads them after the call returns, so they must outlive it.
        # Passing C.byref(Listener()) inline frees the temporary the moment
        # create_session returns and the SDK then dereferences freed memory —
        # that is a SIGSEGV a few seconds in, caught by the SDK's own handler as
        # a bare "*FATAL*: Signal SIGSEGV caught!" with no other clue. Keep them
        # as attributes.
        self._listener = Listener()
        self._session_cfg = SessionConfig(0, 0)
        self._conn_info = ServerConnectionInfo()

    def connect(self, address, port):
        err = C.c_int(0)
        h = self.lib.slamtec_aurora_sdk_create_session(
            C.byref(self._session_cfg), C.sizeof(self._session_cfg),
            C.byref(self._listener), C.byref(err))
        if not h:
            raise RuntimeError("create_session failed, err=%d" % err.value)
        self.handle = C.c_void_p(h)

        info = self._conn_info
        info.connection_count = 1
        info.connection_info[0].protocol_type = b"tcp"
        info.connection_info[0].address = address.encode()
        info.connection_info[0].port = port
        rc = self.lib.slamtec_aurora_sdk_controller_connect(self.handle, C.byref(info))
        if rc != 0:
            raise RuntimeError("connect to %s:%d failed: %s"
                               % (address, port, ERRORCODE.get(rc, rc)))

    def subscribe_enhanced(self, image_type):
        """Gotcha 2: without this, depth never reaches THIS session."""
        rc = self.lib.slamtec_aurora_sdk_controller_set_enhanced_imaging_subscription(
            self.handle, C.c_uint32(image_type), C.c_int(1))
        subscribed = self.lib.slamtec_aurora_sdk_controller_is_enhanced_imaging_subscribed(
            self.handle, C.c_uint32(image_type))
        return rc == 0 and bool(subscribed)

    def semantic_labels(self):
        """(label_set_name, [class names]) — the id->name table for the mask."""
        info = SemanticLabelInfo()
        rc = self.lib.slamtec_aurora_sdk_dataprovider_semantic_segmentation_get_labels(
            self.handle, C.byref(info))
        if rc != 0 or not (0 < info.label_count <= 256):
            return self.semantic_label_set(), []
        names = [info.label_names[i].name.decode(errors="replace")
                 for i in range(info.label_count)]
        return self.semantic_label_set(), names

    def use_alternative_model(self, enable, timeout_ms=15000):
        """Switch the on-device segmenter between its two label sets.

        Measured on this device: default is `coco80` (81 classes, id 0 literally
        named `(null)`); the alternative is `cityscapes` (19 classes: road,
        sidewalk, building, wall, fence, pole, traffic light, traffic sign,
        vegetation, terrain, sky, person, rider, car, truck, bus, train,
        motorcycle, bicycle).

        NOTE this is DEVICE state, not session state — it changes what every
        client sees, and it persists after this process exits.
        """
        rc = self.lib.slamtec_aurora_sdk_controller_require_semantic_segmentation_alternative_model(
            self.handle, C.c_int(1 if enable else 0), C.c_uint64(timeout_ms))
        return rc == 0

    def peek_semantic(self, desc, buf):
        return self.lib.slamtec_aurora_sdk_dataprovider_semantic_segmentation_peek_frame(
            self.handle, C.byref(desc), C.byref(buf))

    def depthcam_config(self):
        cfg = DepthcamConfigInfo()
        rc = self.lib.slamtec_aurora_sdk_dataprovider_depthcam_get_config_info(
            self.handle, C.byref(cfg))
        return cfg if rc == 0 else None

    def semantic_label_set(self):
        buf = C.create_string_buffer(128)
        self.lib.slamtec_aurora_sdk_dataprovider_semantic_segmentation_get_label_set_name(
            self.handle, buf, 128)
        return buf.value.decode(errors="replace")

    def wait_depth_frame(self, timeout_ms=2000):
        return self.lib.slamtec_aurora_sdk_dataprovider_depthcam_wait_next_frame(
            self.handle, C.c_uint64(timeout_ms))

    def peek_depth_frame(self, frame_type, desc, buf):
        return self.lib.slamtec_aurora_sdk_dataprovider_depthcam_peek_frame(
            self.handle, C.c_int32(frame_type), C.byref(desc), C.byref(buf))

    def peek_rectified_image(self, timestamp_ns, desc, buf):
        return self.lib.slamtec_aurora_sdk_dataprovider_depthcam_peek_related_rectified_image(
            self.handle, C.c_uint64(timestamp_ns), C.byref(desc), C.byref(buf))

    def peek_preview_image(self, desc, buf):
        # Gotcha 1: buf must already point at real memory.
        return self.lib.slamtec_aurora_sdk_dataprovider_peek_camera_preview_image(
            self.handle, C.c_uint64(0), C.byref(desc), C.byref(buf), 1)

    def release(self):
        if self.handle:
            self.lib.slamtec_aurora_sdk_release_session(self.handle)
            self.handle = None


# ------------------------------------------------------------- ros helpers ---
def make_image(stamp, frame_id, array, encoding):
    msg = Image()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    msg.height, msg.width = array.shape[0], array.shape[1]
    msg.encoding = encoding
    msg.is_bigendian = 0
    msg.step = array.strides[0]
    msg.data = array.tobytes()
    return msg


def make_cloud(stamp, frame_id, xyz):
    """xyz: (H, W, 3) float32 — kept organised so row/col still map to pixels."""
    msg = PointCloud2()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    msg.height, msg.width = xyz.shape[0], xyz.shape[1]
    msg.fields = [PointField("x", 0, PointField.FLOAT32, 1),
                  PointField("y", 4, PointField.FLOAT32, 1),
                  PointField("z", 8, PointField.FLOAT32, 1)]
    msg.is_bigendian = False
    msg.point_step = 12
    msg.row_step = 12 * msg.width
    msg.is_dense = False                 # invalid points are NaN, see below
    msg.data = xyz.tobytes()
    return msg


# -------------------------------------------------------------------- main ---
def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default=AURORA_IP, help="Aurora address (default %(default)s)")
    ap.add_argument("--port", type=int, default=AURORA_PORT)
    ap.add_argument("--lib", default=SDK_LIB, help="path to libslamtec_aurora_remote_sdk.so")
    ap.add_argument("--frame", default=DEFAULT_FRAME, help="frame_id to stamp (default %(default)s)")
    ap.add_argument("--preview", action="store_true",
                    help="also publish the 640x480 wide fisheye preview (15 fps)")
    ap.add_argument("--no-points", action="store_true", help="skip the PointCloud2")
    ap.add_argument("--no-depth", action="store_true", help="skip the depth image")
    ap.add_argument("--decimate", type=int, default=2,
                    help="keep every Nth pixel in the cloud (default %(default)s; "
                         "1 = full 93k points)")
    ap.add_argument("--no-semantic", action="store_true",
                    help="skip the on-device segmentation mask")
    ap.add_argument("--alt-model", choices=["cityscapes", "coco80"], default=None,
                    help="switch the on-device segmenter's label set. DEVICE-WIDE "
                         "state: it affects every client and persists after exit")
    args = ap.parse_args()

    rospy.init_node("aurora_sensor_bridge")

    sdk = AuroraSDK(args.lib)
    rospy.loginfo("connecting to Aurora at %s:%d ...", args.host, args.port)
    sdk.connect(args.host, args.port)
    rospy.loginfo("connected")

    if not sdk.subscribe_enhanced(ENHANCED_IMAGE_TYPE_DEPTH):
        sdk.release()
        sys.exit("could not subscribe to enhanced DEPTH imaging")
    rospy.loginfo("subscribed to enhanced imaging: DEPTH")

    cfg = sdk.depthcam_config()
    if cfg:
        rospy.loginfo("depthcam: %dx%d @ %.1f fps (frame_skip=%d, cam_id=%d)",
                      cfg.image_width, cfg.image_height, cfg.fps,
                      cfg.frame_skip, cfg.binded_cam_id)
    want_semantic = not args.no_semantic
    if want_semantic and not sdk.subscribe_enhanced(ENHANCED_IMAGE_TYPE_SEMANTIC):
        rospy.logwarn("could not subscribe to enhanced SEMANTIC imaging — continuing "
                      "without the mask")
        want_semantic = False
    if args.alt_model is not None:
        if sdk.use_alternative_model(args.alt_model == "cityscapes"):
            rospy.loginfo("switched on-device segmenter to %s", args.alt_model)
        else:
            rospy.logwarn("could not switch segmenter to %s", args.alt_model)
        time.sleep(3.0)                     # the device reloads the model
    label_set, label_names = sdk.semantic_labels()
    rospy.loginfo("semantic label set: %s (%d classes)%s", label_set, len(label_names),
                  "" if want_semantic else " — NOT published, --no-semantic")

    pub_img = rospy.Publisher("/aurora/rect/image_raw", Image, queue_size=1)
    pub_depth = None if args.no_depth else rospy.Publisher(
        "/aurora/rect/depth", Image, queue_size=1)
    pub_points = None if args.no_points else rospy.Publisher(
        "/aurora/rect/points", PointCloud2, queue_size=1)
    pub_preview = rospy.Publisher("/aurora/preview/image_raw", Image,
                                  queue_size=1) if args.preview else None
    pub_seg = pub_labels = None
    if want_semantic:
        # Raw class IDs, NOT a colourised picture: downstream wants to test
        # `mask == 11` (person), and a colourmap would throw that away. The
        # id->name table goes out once on a latched topic so a consumer never
        # has to hardcode whether this device is on coco80 or cityscapes.
        pub_seg = rospy.Publisher("/aurora/semantic/label_map", Image, queue_size=1)
        pub_labels = rospy.Publisher("/aurora/semantic/labels", String,
                                     queue_size=1, latch=True)
        pub_labels.publish(String(json.dumps(
            {"label_set": label_set, "names": label_names})))

    # Buffers sized once. 8 MB covers 416x224 XYZ (1.1 MB) and 640x480x3 (0.9 MB)
    # with plenty of room, so a firmware-side resolution bump won't silently
    # truncate into INSUFFICIENT_BUFFER.
    BUF = 8 * 1024 * 1024
    depth_mem = C.create_string_buffer(BUF)
    depth_desc, depth_buf = EnhancedFrameDesc(), EnhancedFrameBuffer(
        C.cast(depth_mem, C.c_void_p), BUF)
    p3d_mem = C.create_string_buffer(BUF)
    p3d_desc, p3d_buf = EnhancedFrameDesc(), EnhancedFrameBuffer(
        C.cast(p3d_mem, C.c_void_p), BUF)
    rect_mem = C.create_string_buffer(BUF)
    rect_desc, rect_buf = EnhancedFrameDesc(), EnhancedFrameBuffer(
        C.cast(rect_mem, C.c_void_p), BUF)
    prev_mem_l = C.create_string_buffer(BUF)
    prev_mem_r = C.create_string_buffer(BUF)
    prev_desc = StereoImagePairDesc()
    prev_buf = StereoImagePairBuffer(C.cast(prev_mem_l, C.c_void_p),
                                     C.cast(prev_mem_r, C.c_void_p), BUF, BUF)
    seg_mem = C.create_string_buffer(BUF)
    seg_desc, seg_buf = EnhancedFrameDesc(), EnhancedFrameBuffer(
        C.cast(seg_mem, C.c_void_p), BUF)
    last_seg_ts = 0

    n_frames, n_dropped, t_report = 0, 0, time.time()
    rospy.loginfo("publishing — Ctrl+C to stop")
    try:
        while not rospy.is_shutdown():
            if sdk.wait_depth_frame(2000) != 0:
                n_dropped += 1
                continue

            rc = sdk.peek_depth_frame(DEPTHCAM_FRAME_TYPE_DEPTH_MAP, depth_desc, depth_buf)
            if rc != 0:
                n_dropped += 1
                continue
            d = depth_desc.image_desc
            ts_ns = depth_desc.timestamp_ns
            # One ROS stamp for every topic from this device frame, so the
            # colour/depth/XYZ triple stays exactly aligned downstream. (The
            # Jetson's wall clock may read 1970 — RTC battery — which is
            # self-consistent for ROS but means these stamps are not wall time.)
            stamp = rospy.Time.now()

            # Colour, fetched with the depth frame's own timestamp. Passing 0
            # here returns a stale cached frame (measured: 0.0 new fps), which
            # is why the timestamp is threaded through.
            if sdk.peek_rectified_image(ts_ns, rect_desc, rect_buf) == 0:
                r = rect_desc.image_desc
                if r.data_size:
                    rgb = np.frombuffer(rect_mem.raw[:r.data_size], dtype=np.uint8)
                    rgb = rgb.reshape(r.height, r.width, 3)
                    pub_img.publish(make_image(stamp, args.frame, rgb, "bgr8"))

            if pub_depth is not None and d.data_size:
                depth = np.frombuffer(depth_mem.raw[:d.data_size], dtype=np.float32)
                depth = depth.reshape(d.height, d.width)
                pub_depth.publish(make_image(stamp, args.frame, depth, "32FC1"))

            if pub_points is not None:
                if sdk.peek_depth_frame(DEPTHCAM_FRAME_TYPE_POINT3D,
                                        p3d_desc, p3d_buf) == 0:
                    p = p3d_desc.image_desc
                    if p.data_size:
                        xyz = np.frombuffer(p3d_mem.raw[:p.data_size], dtype=np.float32)
                        xyz = xyz.reshape(p.height, p.width, 3).copy()
                        # Invalid pixels come back either as exactly (0,0,0) or
                        # already non-finite, depending on the frame. The
                        # non-finite ones are fine; the zeros are not — left
                        # as-is they land at the sensor origin and a costmap
                        # reads them as an obstacle sitting on the robot. Map
                        # them to NaN too (hence is_dense=False above).
                        xyz[np.all(xyz == 0.0, axis=2)] = np.nan
                        if args.decimate > 1:
                            xyz = np.ascontiguousarray(
                                xyz[::args.decimate, ::args.decimate])
                        pub_points.publish(make_cloud(stamp, args.frame, xyz))

            if pub_seg is not None:
                # Segmentation runs at 7.5 fps against depth's 15, so peek it
                # without waiting and publish only when the frame is actually
                # new — blocking on it here would halve the depth rate.
                if sdk.peek_semantic(seg_desc, seg_buf) == 0:
                    s = seg_desc.image_desc
                    if s.data_size and seg_desc.timestamp_ns != last_seg_ts:
                        last_seg_ts = seg_desc.timestamp_ns
                        lab = np.frombuffer(seg_mem.raw[:s.data_size], dtype=np.uint8)
                        lab = lab.reshape(s.height, s.width)
                        # Its own stamp, not the depth stamp: this mask is from a
                        # different and slower camera frame, and pretending
                        # otherwise would make a stale mask look synchronised.
                        pub_seg.publish(make_image(stamp, args.frame + "_semantic",
                                                   lab, "mono8"))

            if pub_preview is not None:
                if sdk.peek_preview_image(prev_desc, prev_buf) == 0:
                    pl = prev_desc.left
                    if pl.data_size:
                        img = np.frombuffer(prev_mem_l.raw[:pl.data_size], dtype=np.uint8)
                        img = img.reshape(pl.height, pl.width, 3)
                        pub_preview.publish(
                            make_image(stamp, args.frame + "_preview", img, "bgr8"))

            n_frames += 1
            if time.time() - t_report >= 5.0:
                dt = time.time() - t_report
                rospy.loginfo("%.1f fps (%d frames, %d dropped)",
                              n_frames / dt, n_frames, n_dropped)
                n_frames, n_dropped, t_report = 0, 0, time.time()
    except KeyboardInterrupt:
        pass
    finally:
        sdk.release()
        rospy.loginfo("session released")


if __name__ == "__main__":
    main()
