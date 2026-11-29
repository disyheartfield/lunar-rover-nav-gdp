from pathlib import Path
import sys
import cv2
import numpy as np
import rosbag2_py

from scipy.spatial.transform import Rotation, Slerp
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

ROOT = Path.home() / "lunar_nav_ws"
RUN = ROOT / "data/recordings" / sys.argv[1]
BAG = RUN / "bag"

OUTPUT = ROOT / "results/maps" / (
    RUN.name + "_ground_truth_stereo_v2.ply"
)

FRAME_STEP = 5
PIXEL_STEP = 4
MIN_DEPTH = 0.2
MAX_DEPTH = 2.5
VOXEL_SIZE = 0.02

def read_topics(topics):
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(
            uri=str(BAG), storage_id="mcap"
        ),
        rosbag2_py.ConverterOptions("cdr", "cdr")
    )

    types = {
        t.name: get_message(t.type)
        for t in reader.get_all_topics_and_types()
        if t.name in topics
    }

    reader.set_filter(
        rosbag2_py.StorageFilter(topics=topics)
    )

    while reader.has_next():
        topic, data, _ = reader.read_next()
        yield topic, deserialize_message(data, types[topic])

def stamp(msg):
    return (
        msg.header.stamp.sec * 1000000000
        + msg.header.stamp.nanosec
    )

def vector(v):
    return np.array([v.x, v.y, v.z])

def rotation(q):
    return Rotation.from_quat([q.x, q.y, q.z, q.w])

def grayscale(msg):
    if msg.encoding not in ("mono8", "8UC1"):
        raise ValueError("Unexpected encoding: " + msg.encoding)

    return np.ndarray(
        (msg.height, msg.width),
        dtype=np.uint8,
        buffer=bytes(msg.data),
        strides=(msg.step, 1)
    ).copy()

print("Reading poses and calibration...", flush=True)

times = []
positions = []
quaternions = []
static = {}
calibration = {}

for topic, msg in read_topics([
    "/ground_truth/odom",
    "/tf_static",
    "/realsense/left/camera_info",
    "/realsense/right/camera_info"
]):
    if topic == "/ground_truth/odom":
        pose = msg.pose.pose
        times.append(stamp(msg) * 1e-9)
        positions.append(vector(pose.position))
        quaternions.append(
            rotation(pose.orientation).as_quat()
        )

    elif topic == "/tf_static":
        for t in msg.transforms:
            static[t.child_frame_id] = t.transform

    else:
        calibration.setdefault(topic, msg)

times = np.asarray(times)
positions = np.asarray(positions)
quaternions = np.asarray(quaternions)

times, indices = np.unique(times, return_index=True)
positions = positions[indices]
quaternions = quaternions[indices]

slerp = Slerp(
    times, Rotation.from_quat(quaternions)
)

left = calibration["/realsense/left/camera_info"]
right = calibration["/realsense/right/camera_info"]

fx, fy = left.k[0], left.k[4]
cx, cy = left.k[2], left.k[5]
baseline = -right.p[3] / right.p[0]

print("Focal length:", fx)
print("Stereo baseline:", baseline)

chassis = static["lunar_rover/chassis"]
camera = static["lunar_rover/chassis/realsense_left"]

R_chassis = rotation(chassis.rotation)
t_chassis = vector(chassis.translation)

R_camera = rotation(camera.rotation)
t_camera = vector(camera.translation)

# Configurable stereo matching parameters
matcher = cv2.StereoSGBM_create(
    minDisparity=0,
    numDisparities=96,
    blockSize=7,
    P1=8 * 49,
    P2=32 * 49,
    disp12MaxDiff=1,
    uniquenessRatio=20,
    speckleWindowSize=200,
    speckleRange=1,
    mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY
)

pending = {}
clouds = []
valid_fractions = []

pairs = 0
processed = 0
unmatched = 0

print("Processing synchronised stereo images...", flush=True)

for topic, msg in read_topics([
    "/realsense/left/image",
    "/realsense/right/image"
]):
    key = stamp(msg)

    side = "left" if "/left/" in topic else "right"

    pair = pending.setdefault(key, {})
    pair[side] = msg

    # Prevent unbounded memory usage
    while len(pending) > 30:
        del pending[min(pending)]
        unmatched += 1

    if "left" not in pair or "right" not in pair:
        continue

    del pending[key]
    pairs += 1

    if pairs % FRAME_STEP != 0:
        continue

    t = key * 1e-9

    if t < times[0] or t > times[-1]:
        continue

    img_l = grayscale(pair["left"])
    img_r = grayscale(pair["right"])

    disparity = matcher.compute(
        img_l, img_r
    ).astype(np.float32) / 16.0

    depth = np.full(disparity.shape, np.nan)

    valid_d = disparity > 0
    depth[valid_d] = (
        fx * baseline / disparity[valid_d]
    )

    valid_full = (
        np.isfinite(depth)
        & (depth >= MIN_DEPTH)
        & (depth <= MAX_DEPTH)
    )


    valid_fractions.append(valid_full.mean())

    if processed in [0, 10, 30, 60]:

        folder = ROOT / "results/stereo_diagnostics"
        folder.mkdir(parents=True, exist_ok=True)

        prefix = folder / f"frame_{processed:03d}"

        cv2.imwrite(str(prefix) + "_left.png", img_l)
        cv2.imwrite(str(prefix) + "_right.png", img_r)

        display = np.zeros(depth.shape, dtype=np.uint8)

        display[valid_full] = (
            255 * (1 - depth[valid_full] / MAX_DEPTH)
        ).clip(0, 255).astype(np.uint8)

        coloured = cv2.applyColorMap(
            display, cv2.COLORMAP_TURBO
        )

        coloured[~valid_full] = 0

        cv2.imwrite(
            str(prefix) + "_depth.png", coloured
        )

        np.save(str(prefix) + "_depth.npy", depth)

        print("Saved diagnostic frame:", processed)

    if processed == 60:
        print("Diagnostic complete.")
        sys.exit(0)


    v, u = np.mgrid[
        0:img_l.shape[0]:PIXEL_STEP,
        0:img_l.shape[1]:PIXEL_STEP
    ]

    z = depth[::PIXEL_STEP, ::PIXEL_STEP]
    valid = valid_full[::PIXEL_STEP, ::PIXEL_STEP]

    z = z[valid]
    x = (u[valid] - cx) * z / fx
    y = (v[valid] - cy) * z / fy

    points = np.column_stack((x, y, z))

    points = R_camera.apply(points) + t_camera
    points = R_chassis.apply(points) + t_chassis

    position = np.array([
        np.interp(t, times, positions[:, i])
        for i in range(3)
    ])

    points = slerp(t).apply(points) + position

    if len(points):
        clouds.append(points.astype(np.float32))

    processed += 1

    if processed % 50 == 0:
        print(
            "Processed:", processed,
            "Mean valid depth:",
            round(100*np.mean(valid_fractions), 1),
            "%",
            flush=True
        )

if not clouds:
    raise RuntimeError("No valid stereo points reconstructed")

points = np.concatenate(clouds)

print("Synchronised pairs:", pairs)
print("Unmatched timestamps:", unmatched + len(pending))
print("Processed frames:", processed)
print("Mean valid depth percentage:",
      100*np.mean(valid_fractions))

print("Raw points:", len(points))

voxels = np.floor(
    points / VOXEL_SIZE
).astype(np.int32)

_, indices = np.unique(
    voxels, axis=0, return_index=True
)

points = points[indices]

header = (
    "ply\n"
    "format binary_little_endian 1.0\n"
    f"element vertex {len(points)}\n"
    "property float x\n"
    "property float y\n"
    "property float z\n"
    "end_header\n"
)

with open(OUTPUT, "wb") as f:
    f.write(header.encode("ascii"))
    points.astype("<f4").tofile(f)

print("Final points:", len(points))

for i, axis in enumerate(["X", "Y", "Z"]):
    print(axis, "range:", np.ptp(points[:, i]), "m")

print("Saved:", OUTPUT)
