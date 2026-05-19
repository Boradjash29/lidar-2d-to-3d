#!/usr/bin/env python3

import collections
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan, PointCloud2, PointField, JointState
from laser_geometry import LaserProjection
import sensor_msgs_py.point_cloud2 as pc2
import numpy as np

MAX_POINTS = 100000

# Name of the revolute joint that tilts the laser (must match the URDF)
TILT_JOINT_NAME = 'rod_joint'


def create_cloud(header, points_array: np.ndarray) -> PointCloud2:
    """
    Build a PointCloud2 message from an (N,3) float32 numpy array.
    Uses numpy tobytes() for fast serialization instead of a Python loop.
    """
    cloud = PointCloud2()
    cloud.header = header
    cloud.height = 1
    cloud.width = len(points_array)
    cloud.is_dense = True
    cloud.is_bigendian = False
    cloud.fields = [
        PointField(name='x', offset=0,  datatype=PointField.FLOAT32, count=1),
        PointField(name='y', offset=4,  datatype=PointField.FLOAT32, count=1),
        PointField(name='z', offset=8,  datatype=PointField.FLOAT32, count=1),
    ]
    cloud.point_step = 12
    cloud.row_step = cloud.point_step * cloud.width
    # Ensure contiguous float32 layout and serialize in one shot
    cloud.data = points_array.astype(np.float32).tobytes()
    return cloud


class Assemble3DCloud(Node):
    def __init__(self):
        super().__init__('assemble_3d_cloud')
        self.lp = LaserProjection()

        # Use a deque with a fixed max length for O(1) append and automatic eviction
        self.points: collections.deque = collections.deque(maxlen=MAX_POINTS)

        self.current_angle: float | None = None

        # ------------------------------------------------------------------ #
        # Sensor mounting offset relative to base_link.                       #
        # Set these to the actual physical offsets (in metres) of the servo   #
        # pivot from the robot's base_link origin.  Leave as zeros if the     #
        # lidar assembly is located at base_link.                              #
        # ------------------------------------------------------------------ #
        self.translation_offset = np.array([
            0.0,   # X – forward/backward offset (m)
            0.0,   # Y – left/right offset (m)
            0.0,   # Z – up/down offset (m)
        ])

        # Vertical offset from the servo pivot to the laser plane (m).
        # Measured from the rod_joint origin to the laser_link origin along Z.
        self.servo_to_laser_offset = np.array([0.0, 0.0, 0.15])

        # Subscribers
        self.create_subscription(LaserScan,  '/scan',         self.scan_cb,  10)
        self.create_subscription(JointState, '/joint_states', self.joint_cb, 10)

        # Publisher
        self.pub = self.create_publisher(PointCloud2, '/assembled_cloud', 10)

        self.get_logger().info(
            f'Assemble3DCloud ready — accumulating up to {MAX_POINTS} points.'
        )

    def joint_cb(self, msg: JointState):
        """
        Extract the tilt angle of TILT_JOINT_NAME.
        Filtering by name is mandatory: /joint_states may carry multiple joints
        in an unspecified order.
        """
        if TILT_JOINT_NAME in msg.name:
            idx = msg.name.index(TILT_JOINT_NAME)
            if idx < len(msg.position):
                self.current_angle = msg.position[idx]

    def scan_cb(self, msg: LaserScan):
        if self.current_angle is None:
            return

        # --- Convert 2D scan to a flat point cloud ---
        cloud2d = self.lp.projectLaser(msg)
        pts_list = list(pc2.read_points(cloud2d, field_names=('x', 'y', 'z'),
                                        skip_nans=True))
        if len(pts_list) == 0:
            return

        pts = np.array(pts_list, dtype=np.float64)   # shape (N, 3)

        # --- Apply rotation about X-axis (servo tilts the laser up/down) ---
        #
        # The rod_joint in the URDF has:
        #   origin rpy="π/2  0  -π/2"   axis xyz="0 0 1"
        #
        # Transforming the joint Z-axis by that RPY gives an effective
        # rotation axis of -X in the parent (laser_base_link) frame, which is
        # equivalent to an X-axis rotation with negated angle. We negate
        # current_angle so that positive joint angles produce the expected
        # upward tilt.  Adjust the sign if your servo is wired the other way.
        angle = -self.current_angle
        c, s = np.cos(angle), np.sin(angle)
        R_x = np.array([[1,  0,  0],
                        [0,  c, -s],
                        [0,  s,  c]])

        rotated = pts.dot(R_x.T)                          # (N, 3)

        # --- Apply fixed offsets ---
        translated = rotated + self.servo_to_laser_offset + self.translation_offset

        # --- Accumulate points (deque enforces the MAX_POINTS cap) ---
        for row in translated:
            self.points.append(row)

        # --- Build and publish PointCloud2 ---
        pts_array = np.array(self.points, dtype=np.float32)  # (M, 3)
        header = msg.header
        header.frame_id = 'base_link'
        self.pub.publish(create_cloud(header, pts_array))


def main(args=None):
    rclpy.init(args=args)
    node = Assemble3DCloud()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
