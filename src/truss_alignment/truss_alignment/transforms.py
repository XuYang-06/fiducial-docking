#!/usr/bin/env python3

# Copyright 2026 IRL
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Rigid pose conversions reused from the camera package."""
import math
import numpy as np


def rotation_from_rpy(roll, pitch, yaw):
    """Return Rz(yaw) * Ry(pitch) * Rx(roll)."""
    cr = math.cos(roll)
    sr = math.sin(roll)
    cp = math.cos(pitch)
    sp = math.sin(pitch)
    cy = math.cos(yaw)
    sy = math.sin(yaw)
    return np.array(
        [
            [
                cy * cp,
                cy * sp * sr - sy * cr,
                cy * sp * cr + sy * sr,
            ],
            [
                sy * cp,
                sy * sp * sr + cy * cr,
                sy * sp * cr - cy * sr,
            ],
            [-sp, cp * sr, cp * cr],
        ],
        dtype=np.float64,
    )


def matrix_from_xyzrpy(values):
    """Build a homogeneous transform from x, y, z, roll, pitch, yaw."""
    transform = np.eye(4, dtype=np.float64)
    transform[:3, :3] = rotation_from_rpy(
        values[3],
        values[4],
        values[5],
    )
    transform[:3, 3] = values[:3]
    return transform


def matrix_from_pose(pose):
    """Build a homogeneous transform from a geometry Pose."""
    quaternion = np.array(
        [
            pose.orientation.x,
            pose.orientation.y,
            pose.orientation.z,
            pose.orientation.w,
        ],
        dtype=np.float64,
    )
    norm = float(np.linalg.norm(quaternion))
    if not math.isfinite(norm) or norm < 1.0e-9:
        raise ValueError("pose quaternion is invalid")
    x, y, z, w = quaternion / norm
    rotation = np.array(
        [
            [
                1.0 - 2.0 * (y * y + z * z),
                2.0 * (x * y - z * w),
                2.0 * (x * z + y * w),
            ],
            [
                2.0 * (x * y + z * w),
                1.0 - 2.0 * (x * x + z * z),
                2.0 * (y * z - x * w),
            ],
            [
                2.0 * (x * z - y * w),
                2.0 * (y * z + x * w),
                1.0 - 2.0 * (x * x + y * y),
            ],
        ],
        dtype=np.float64,
    )
    transform = np.eye(4, dtype=np.float64)
    transform[:3, :3] = rotation
    transform[:3, 3] = [
        pose.position.x,
        pose.position.y,
        pose.position.z,
    ]
    if not np.all(np.isfinite(transform)):
        raise ValueError("pose contains a non-finite value")
    return transform
