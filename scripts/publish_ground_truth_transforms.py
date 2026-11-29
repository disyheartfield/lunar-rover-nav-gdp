import math
import xml.etree.ElementTree as ET
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster

from publish_transforms_utils import quaternion, multiply


ROOT = Path(__file__).resolve().parents[1]


class GroundTruthTransforms(Node):

    def __init__(self):
        super().__init__('ground_truth_transforms')

        self.dynamic = TransformBroadcaster(self)
        self.static = StaticTransformBroadcaster(self)

        tree = ET.parse(ROOT / 'models/rover_ground_truth.sdf')
        chassis = tree.getroot().find(
            "model/link[@name='chassis']"
        )

        transforms = []

        def add_transform(parent, child, pose, camera=False):

            x, y, z, roll, pitch, yaw = pose

            rotation = quaternion(roll, pitch, yaw)

            if camera:
                optical = quaternion(
                    -math.pi/2, 0, -math.pi/2
                )
                rotation = multiply(rotation, optical)

            t = TransformStamped()
            t.header.stamp = self.get_clock().now().to_msg()
            t.header.frame_id = parent
            t.child_frame_id = child

            t.transform.translation.x = float(x)
            t.transform.translation.y = float(y)
            t.transform.translation.z = float(z)

            t.transform.rotation.x = float(rotation[0])
            t.transform.rotation.y = float(rotation[1])
            t.transform.rotation.z = float(rotation[2])
            t.transform.rotation.w = float(rotation[3])

            transforms.append(t)

        # Model origin to chassis
        pose = list(map(float, chassis.findtext('pose').split()))

        add_transform(
            'lunar_rover/model_origin',
            'lunar_rover/chassis',
            pose
        )

        # Chassis to each sensor
        for sensor in chassis.findall('sensor'):

            name = sensor.get('name')
            kind = sensor.get('type')

            pose = list(map(
                float, sensor.findtext('pose').split()
            ))

            add_transform(
                'lunar_rover/chassis',
                f'lunar_rover/chassis/{name}',
                pose,
                camera=kind in ['camera', 'rgbd_camera']
            )

        self.static.sendTransform(transforms)

        self.sub = self.create_subscription(
            Odometry,
            '/ground_truth/odom',
            self.odom_callback,
            qos_profile_sensor_data
        )

        self.get_logger().info(
            f'Published {len(transforms)} static transforms.'
        )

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
node = GroundTruthTransforms()

try:
    rclpy.spin(node)
except KeyboardInterrupt:
    pass
finally:
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
