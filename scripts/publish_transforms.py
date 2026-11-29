import math
import yaml
import numpy as np
from pathlib import Path

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster
from rclpy.qos import qos_profile_sensor_data

ROOT = Path(__file__).resolve().parents[1]


def quaternion(roll, pitch, yaw):
    cr, sr = math.cos(roll/2), math.sin(roll/2)
    cp, sp = math.cos(pitch/2), math.sin(pitch/2)
    cy, sy = math.cos(yaw/2), math.sin(yaw/2)

    return np.array([
        sr*cp*cy-cr*sp*sy,
        cr*sp*cy+sr*cp*sy,
        cr*cp*sy-sr*sp*cy,
        cr*cp*cy+sr*sp*sy
    ])


def multiply(a, b):
    x1, y1, z1, w1 = a
    x2, y2, z2, w2 = b

    return [
        w1*x2+x1*w2+y1*z2-z1*y2,
        w1*y2-x1*z2+y1*w2+z1*x2,
        w1*z2+x1*y2-y1*x2+z1*w2,
        w1*w2-x1*x2-y1*y2-z1*z2
    ]


class RoverTransforms(Node):

    def __init__(self):
        super().__init__('rover_transforms')

        self.dynamic = TransformBroadcaster(self)
        self.static = StaticTransformBroadcaster(self)

        with open(ROOT / 'config/sensors/default.yaml') as f:
            cfg = yaml.safe_load(f)

        camera = cfg['tof']

        position = camera['position']
        angles = [math.radians(a) for a in camera['orientation']]

        mounting = quaternion(*angles)

        optical = quaternion(-math.pi/2, 0, -math.pi/2)

        rotation = multiply(mounting, optical)

        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'lunar_rover/chassis'
        t.child_frame_id = 'lunar_rover/chassis/tof_camera'

        t.transform.translation.x = float(position[0])
        t.transform.translation.y = float(position[1])
        t.transform.translation.z = float(position[2])

        t.transform.rotation.x = float(rotation[0])
        t.transform.rotation.y = float(rotation[1])
        t.transform.rotation.z = float(rotation[2])
        t.transform.rotation.w = float(rotation[3])

        self.static.sendTransform(t)

        self.sub = self.create_subscription(
            Odometry, '/odom',
            self.odom_callback,
            qos_profile_sensor_data
        )

        self.get_logger().info('Rover transforms running')

    def odom_callback(self, msg):

        t = TransformStamped()
        t.header = msg.header
        t.child_frame_id = msg.child_frame_id

        t.transform.translation.x = msg.pose.pose.position.x
        t.transform.translation.y = msg.pose.pose.position.y
        t.transform.translation.z = msg.pose.pose.position.z
        t.transform.rotation = msg.pose.pose.orientation

        self.dynamic.sendTransform(t)


rclpy.init()
node = RoverTransforms()

try:
    rclpy.spin(node)
except KeyboardInterrupt:
    pass
finally:
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
