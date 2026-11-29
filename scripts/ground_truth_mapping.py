from pathlib import Path

import sys
import numpy as np
import rosbag2_py

from scipy.spatial.transform import Rotation, Slerp
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

ROOT = Path.home() / "lunar_nav_ws"

RUN = ROOT / "data/recordings" / sys.argv[1]
BAG = RUN / "bag"

OUTPUT = ROOT / "results/maps" / f"{RUN.name}_ground_truth_tof.ply"

FRAME_STEP = 5
PIXEL_STEP = 4
MIN_DEPTH = 0.15
MAX_DEPTH = 5.0


def read_topics(topics):

    reader = rosbag2_py.SequentialReader()

    reader.open(
        rosbag2_py.StorageOptions(
            uri=str(BAG),
            storage_id="mcap"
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


def timestamp(msg):
    return (
        msg.header.stamp.sec
        + msg.header.stamp.nanosec * 1e-9
    )


def vector(v):
    return np.array([v.x, v.y, v.z])


def rotation(q):
    return Rotation.from_quat([q.x, q.y, q.z, q.w])


print("Reading ground-truth poses and calibration...")

times = []
positions = []
quaternions = []
static = {}
camera_info = None

for topic, msg in read_topics([
    "/ground_truth/odom",
    "/tf_static",
    "/tof/camera_info"
]):

    if topic == "/ground_truth/odom":
        pose = msg.pose.pose

        times.append(timestamp(msg))
        positions.append(vector(pose.position))
        quaternions.append(rotation(pose.orientation).as_quat())

    elif topic == "/tf_static":

        for t in msg.transforms:
            static[t.child_frame_id] = t

    elif camera_info is None:
        camera_info = msg


times = np.asarray(times)
positions = np.asarray(positions)
quaternions = np.asarray(quaternions)

order = np.argsort(times)

times = times[order]
positions = positions[order]
quaternions = quaternions[order]

times, indices = np.unique(times, return_index=True)

positions = positions[indices]
quaternions = quaternions[indices]

slerp = Slerp(times, Rotation.from_quat(quaternions))

print("Ground-truth poses:", len(times))

chassis = static["lunar_rover/chassis"].transform
camera = static["lunar_rover/chassis/tof_camera"].transform

R_chassis = rotation(chassis.rotation)
t_chassis = vector(chassis.translation)

R_camera = rotation(camera.rotation)
t_camera = vector(camera.translation)

fx = camera_info.k[0]
fy = camera_info.k[4]
cx = camera_info.k[2]
cy = camera_info.k[5]

print("Camera intrinsics:", fx, fy, cx, cy)
print("Reconstructing point clouds...")

clouds = []
frame_count = 0
used_frames = 0

for topic, msg in read_topics(["/tof/depth_image"]):

    frame_count += 1

    if frame_count % FRAME_STEP != 0:
        continue

    t = timestamp(msg)

    if t < times[0] or t > times[-1]:
        continue

    if msg.encoding != "32FC1":
        raise ValueError("Unexpected encoding: " + msg.encoding)

    dtype = ">f4" if msg.is_bigendian else "<f4"

    depth = np.ndarray(
        shape=(msg.height, msg.width),
        dtype=dtype,
        buffer=bytes(msg.data),
        strides=(msg.step, 4)
    )

    v, u = np.mgrid[
        0:msg.height:PIXEL_STEP,
        0:msg.width:PIXEL_STEP
    ]

    z = depth[::PIXEL_STEP, ::PIXEL_STEP]

    valid = (
        np.isfinite(z)
        & (z >= MIN_DEPTH)
        & (z <= MAX_DEPTH)
    )

    z = z[valid]
    x = (u[valid] - cx) * z / fx
    y = (v[valid] - cy) * z / fy

    points = np.column_stack((x, y, z))

    # Camera optical frame -> chassis
    points = R_camera.apply(points) + t_camera

    # Chassis -> model origin
    points = R_chassis.apply(points) + t_chassis

    # Interpolate ground-truth rover pose
    p = np.array([
        np.interp(t, times, positions[:, i])
        for i in range(3)
    ])

    # Model origin -> world
    points = slerp(t).apply(points) + p

    clouds.append(points.astype(np.float32))
    used_frames += 1

    if used_frames % 50 == 0:
        print("Processed frames:", used_frames)


if not clouds:
    raise RuntimeError("No valid point clouds reconstructed")

points = np.concatenate(clouds)

print("Frames processed:", used_frames)
print("Total reconstructed points:", len(points))

# Remove redundant points using a 1 cm voxel grid
voxel_size = 0.01

voxels = np.floor(points / voxel_size).astype(np.int32)

_, indices = np.unique(
    voxels, axis=0, return_index=True
)

points = points[indices]

print("Points after downsampling:", len(points))

# Export binary PLY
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

print("Reconstruction complete.")
print("Saved to:", OUTPUT)
