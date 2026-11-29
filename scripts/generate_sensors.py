from pathlib import Path
import xml.etree.ElementTree as ET
import math
import yaml
import sys

ROOT = Path(__file__).resolve().parents[1]

config_path = (
    Path(sys.argv[1]) if len(sys.argv) > 1
    else ROOT / "config/sensors/default.yaml"
)

with open(config_path) as f:
    cfg = yaml.safe_load(f)

tree = ET.parse(ROOT / "models/rover_baseline.sdf")
model = tree.getroot().find("model")
chassis = model.find("link[@name='chassis']")


def add(parent, tag, value):
    element = ET.SubElement(parent, tag)
    element.text = str(value)
    return element


def pose_text(position, orientation):
    values = position + [
        math.radians(a) for a in orientation
    ]
    return " ".join(map(str, values))


def add_camera(name, sensor_type, topic, c, position):

    sensor = ET.SubElement(
        chassis, "sensor",
        {"name": name, "type": sensor_type}
    )

    add(sensor, "pose", pose_text(
        position, c["orientation"]
    ))

    add(sensor, "always_on", "true")
    add(sensor, "update_rate", c["update_rate"])
    add(sensor, "visualize", "false")
    add(sensor, "topic", topic)

    camera = ET.SubElement(sensor, "camera")

    add(camera, "horizontal_fov",
        math.radians(c["horizontal_fov"]))

    image = ET.SubElement(camera, "image")
    add(image, "width", c["width"])
    add(image, "height", c["height"])
    add(image, "format", "R8G8B8")

    clip = ET.SubElement(camera, "clip")
    add(clip, "near", c["min_range"])
    add(clip, "far", c["max_range"])


# Remove existing sensors to prevent duplication
for sensor in list(chassis.findall("sensor")):
    chassis.remove(sensor)


# ToF geometric depth approximation
tof = cfg["tof"]

if tof["enabled"]:
    add_camera(
        "tof_camera", "rgbd_camera",
        "/tof", tof, tof["position"]
    )


# RealSense stereo camera pair
rs = cfg["realsense"]

if rs["enabled"]:

    x, y, z = rs["position"]
    b = rs["baseline"]

    add_camera(
        "realsense_left", "camera",
        "/realsense/left/image",
        rs, [x, y + b/2, z]
    )

    add_camera(
        "realsense_right", "camera",
        "/realsense/right/image",
        rs, [x, y - b/2, z]
    )


# Idealised IMU
imu = cfg["imu"]

if imu["enabled"]:

    sensor = ET.SubElement(
        chassis, "sensor",
        {"name": "imu", "type": "imu"}
    )

    add(sensor, "pose", pose_text(
        imu["position"], imu["orientation"]
    ))

    add(sensor, "always_on", "true")
    add(sensor, "update_rate", imu["update_rate"])
    add(sensor, "topic", "/imu")
    ET.SubElement(sensor, "imu")


# Wheel odometry update rate
for plugin in model.findall("plugin"):
    if "DiffDrive" in plugin.get("name", ""):
        rate = plugin.find("odom_publish_frequency")
        if rate is not None:
            rate.text = str(
                cfg["wheel_odometry"]["update_rate"]
            )


ET.indent(tree, space="  ")

output = ROOT / "models/rover.sdf"
tree.write(output, encoding="unicode")

print("Sensor-equipped rover generated.")
print("Configuration:", config_path)
print("Output:", output)
print("ToF, stereo pair and IMU configured.")
print("Star tracker measurement model pending.")
