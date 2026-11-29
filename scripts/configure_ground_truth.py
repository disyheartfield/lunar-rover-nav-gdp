from pathlib import Path
import xml.etree.ElementTree as ET
import math
import copy
import yaml

root = Path.home() / "lunar_nav_ws"

cfg = yaml.safe_load(
    (root / "config/sensors/default.yaml").read_text()
)

path = root / "models/rover_ground_truth.sdf"
tree = ET.parse(path)
model = tree.getroot().find("model")
chassis = model.find("link[@name='chassis']")

def set_value(parent, tag, value):
    element = parent.find(tag)
    if element is None:
        element = ET.SubElement(parent, tag)
    element.text = str(value)

def set_pose(sensor, position, orientation):
    values = position + [math.radians(a) for a in orientation]
    set_value(sensor, "pose", " ".join(map(str, values)))

def configure_camera(sensor, settings, pixel_format):
    set_value(sensor, "update_rate", settings["update_rate"])
    camera = sensor.find("camera")

    set_value(camera, "horizontal_fov",
              math.radians(settings["horizontal_fov"]))

    image = camera.find("image")
    set_value(image, "width", settings["width"])
    set_value(image, "height", settings["height"])
    set_value(image, "format", pixel_format)

    clip = camera.find("clip")
    set_value(clip, "near", settings["min_range"])
    set_value(clip, "far", settings["max_range"])

# ToF camera
tof = chassis.find("sensor[@name='tof_camera']")
set_pose(tof, cfg["tof"]["position"], cfg["tof"]["orientation"])
configure_camera(tof, cfg["tof"], "R8G8B8")

# RealSense stereo cameras
rs = cfg["realsense"]

for side, sign in [("left", 1), ("right", -1)]:
    sensor = chassis.find(f"sensor[@name='realsense_{side}']")

    position = rs["position"].copy()
    position[1] += sign * rs["baseline"] / 2

    set_pose(sensor, position, rs["orientation"])
    configure_camera(sensor, rs, "L8")

# Separate RGB camera
existing = chassis.find("sensor[@name='realsense_rgb']")

if existing is not None:
    chassis.remove(existing)

if rs["rgb_enabled"]:
    rgb = copy.deepcopy(
        chassis.find("sensor[@name='realsense_left']")
    )

    rgb.set("name", "realsense_rgb")
    set_pose(rgb, rs["position"], rs["orientation"])

    set_value(rgb, "topic", "/realsense/color/image")

    camera = rgb.find("camera")
    set_value(camera, "camera_info_topic",
              "/realsense/color/camera_info")

    rgb_settings = rs.copy()
    rgb_settings["horizontal_fov"] = 69

    configure_camera(rgb, rgb_settings, "R8G8B8")
    chassis.append(rgb)

# Integrated IMU approximation
imu = chassis.find("sensor[@name='imu']")
set_pose(imu, cfg["imu"]["position"],
         cfg["imu"]["orientation"])

set_value(imu, "update_rate", cfg["imu"]["update_rate"])

ET.indent(tree, space="  ")
tree.write(path, encoding="unicode")

print("ToF camera updated.")
print("RealSense stereo cameras updated.")
print("RealSense RGB camera added.")
print("Integrated IMU position updated.")
print("Ground-truth plugin and headlights preserved.")
