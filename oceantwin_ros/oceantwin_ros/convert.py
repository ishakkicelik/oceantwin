"""From the axes of the simulator to ROS messages and back.

The simulator uses north, east, down and forward, right, down. ROS uses east, north, up and
forward, left, up (REP 103). All conversions of the package are in this file.
"""
import numpy as np
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Point, Quaternion, Vector3
from sensor_msgs.msg import Image, PointCloud2, PointField
from std_msgs.msg import Header

from oceantwin_core.frames import (body_frd_flu, euler_from_rotation, quaternion_from_rotation, rotation_from_euler,
                               rotation_from_quaternion, rotation_ned_enu, world_ned_enu)

MAP = 'map'
SWAP = np.array([1, 0, 2])  # order of north, east, down in the east, north, up axes


def stamp(t):
    ns = max(0, round(t * 1e9))
    return Time(sec=ns // 1_000_000_000, nanosec=ns % 1_000_000_000)


def header(t, frame):
    return Header(stamp=stamp(t), frame_id=frame)


def point(position):
    e, n, u = world_ned_enu(position)
    return Point(x=float(e), y=float(n), z=float(u))


def world_vector(v):
    e, n, u = world_ned_enu(v)
    return Vector3(x=float(e), y=float(n), z=float(u))


def body_vector(v):
    x, y, z = body_frd_flu(v)
    return Vector3(x=float(x), y=float(y), z=float(z))


def quaternion(R):
    w, x, y, z = quaternion_from_rotation(rotation_ned_enu(R))
    return Quaternion(w=float(w), x=float(x), y=float(y), z=float(z))


def attitude(euler):
    return quaternion(rotation_from_euler(*euler))


def turned_down(angle):
    """Orientation of a sensor on the vehicle that looks down by the angle."""
    return Quaternion(w=float(np.cos(angle / 2)), x=0.0, y=float(np.sin(angle / 2)), z=0.0)


def ned(p):
    """A ROS point in north, east, down."""
    return world_ned_enu([p.x, p.y, p.z])


def heading(q):
    """Heading of a ROS orientation, clockwise from north, or None for an empty quaternion."""
    size = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z
    if size < 1e-6:
        return None
    R = rotation_from_quaternion(np.array([q.w, q.x, q.y, q.z]) / np.sqrt(size))
    return float(euler_from_rotation(rotation_ned_enu(R))[2])


def covariance(position=None, rotation=None):
    """6x6 covariance in row order. Each part is a list of variances or a matrix in ROS axes."""
    P = np.zeros((6, 6))
    for at, part in ((0, position), (3, rotation)):
        if part is not None:
            part = np.asarray(part, float)
            P[at:at + 3, at:at + 3] = part if part.ndim == 2 else np.diag(part)
    return P.ravel()


def picture(gray, t, frame):
    """Gray values 0 to 255 as an image."""
    gray = np.ascontiguousarray(gray, np.uint8)
    m = Image(header=header(t, frame), height=gray.shape[0], width=gray.shape[1], encoding='mono8', is_bigendian=0, step=gray.shape[1])
    m.data = gray.tobytes()
    return m


def cloud(points, t, frame):
    """Echoes in body axes of the simulator as a point cloud."""
    data = (np.asarray(points, np.float32).reshape(-1, 3) * np.array([1, -1, -1], np.float32)).astype('<f4')
    fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, n in enumerate('xyz')]
    m = PointCloud2(header=header(t, frame), height=1, width=len(data), fields=fields, is_bigendian=False,
                    point_step=12, row_step=12 * len(data), is_dense=True)
    m.data = data.tobytes()
    return m
