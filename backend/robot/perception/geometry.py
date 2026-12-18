"""Planar rotation and heading shared by approach and retreat."""
from math import atan2, cos, sin

import numpy as np


def rotation(yaw):
    return np.array([[cos(yaw), -sin(yaw)], [sin(yaw), cos(yaw)]])


def yaw(quaternion):
    x, y, z, w = quaternion.x, quaternion.y, quaternion.z, quaternion.w
    return atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
