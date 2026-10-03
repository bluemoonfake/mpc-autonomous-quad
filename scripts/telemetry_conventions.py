"""Frame and angle conventions shared by flight telemetry tools.

PX4 publishes attitude as a body-FRD to world-NED rotation.  The project
uses body-FLU to world-ENU for ROS messages and plots.  The matrices below
match ``mpc_controller::px4_control::fluEnuToFrdNed`` in
``include/adapters/geometry_mapper.hpp``.
"""

from __future__ import annotations

import math
from typing import Iterable, Sequence

import numpy as np


_C_ENU_NED = np.array(
    [[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]],
    dtype=float,
)
_C_FRD_FLU = np.diag([1.0, -1.0, -1.0])


def _normalise_quaternion(q: Sequence[float]) -> np.ndarray:
    values = np.asarray(q, dtype=float).reshape(-1)
    if values.size < 4 or not np.all(np.isfinite(values[:4])):
        raise ValueError("quaternion must contain four finite values")
    values = values[:4]
    norm = float(np.linalg.norm(values))
    if norm < 1.0e-12:
        raise ValueError("quaternion norm is too small")
    return values / norm


def quaternion_to_matrix(q: Sequence[float]) -> np.ndarray:
    """Return a world-from-body rotation matrix for [w, x, y, z]."""
    w, x, y, z = _normalise_quaternion(q)
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=float,
    )


def matrix_to_quaternion(matrix: np.ndarray) -> np.ndarray:
    """Return a normalized [w, x, y, z] quaternion from a rotation matrix."""
    r = np.asarray(matrix, dtype=float)
    if r.shape != (3, 3) or not np.all(np.isfinite(r)):
        raise ValueError("rotation matrix must be finite and 3x3")

    trace = float(np.trace(r))
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        q = np.array(
            [0.25 * s, (r[2, 1] - r[1, 2]) / s, (r[0, 2] - r[2, 0]) / s, (r[1, 0] - r[0, 1]) / s]
        )
    elif r[0, 0] > r[1, 1] and r[0, 0] > r[2, 2]:
        s = math.sqrt(1.0 + r[0, 0] - r[1, 1] - r[2, 2]) * 2.0
        q = np.array(
            [(r[2, 1] - r[1, 2]) / s, 0.25 * s, (r[0, 1] + r[1, 0]) / s, (r[0, 2] + r[2, 0]) / s]
        )
    elif r[1, 1] > r[2, 2]:
        s = math.sqrt(1.0 + r[1, 1] - r[0, 0] - r[2, 2]) * 2.0
        q = np.array(
            [(r[0, 2] - r[2, 0]) / s, (r[0, 1] + r[1, 0]) / s, 0.25 * s, (r[1, 2] + r[2, 1]) / s]
        )
    else:
        s = math.sqrt(1.0 + r[2, 2] - r[0, 0] - r[1, 1]) * 2.0
        q = np.array(
            [(r[1, 0] - r[0, 1]) / s, (r[0, 2] + r[2, 0]) / s, (r[1, 2] + r[2, 1]) / s, 0.25 * s]
        )
    return _normalise_quaternion(q)


def frd_ned_to_flu_enu_quaternion(q_frd_ned: Sequence[float]) -> np.ndarray:
    """Convert PX4 body-FRD/world-NED quaternion to project FLU/ENU."""
    r_ned_frd = quaternion_to_matrix(q_frd_ned)
    r_enu_flu = _C_ENU_NED.T @ r_ned_frd @ _C_FRD_FLU.T
    return matrix_to_quaternion(r_enu_flu)


def quaternion_to_euler_rad(q: Sequence[float]) -> np.ndarray:
    """Convert [w, x, y, z] to roll, pitch, yaw in radians."""
    w, x, y, z = _normalise_quaternion(q)
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    sin_pitch = 2.0 * (w * y - z * x)
    pitch = math.asin(float(np.clip(sin_pitch, -1.0, 1.0)))
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return np.array([roll, pitch, yaw], dtype=float)


def euler_to_quaternion_rad(euler_rad: Iterable[float]) -> np.ndarray:
    """Convert roll, pitch, yaw in radians to [w, x, y, z]."""
    roll, pitch, yaw = np.asarray(list(euler_rad), dtype=float)[:3]
    cr, sr = math.cos(roll / 2.0), math.sin(roll / 2.0)
    cp, sp = math.cos(pitch / 2.0), math.sin(pitch / 2.0)
    cy, sy = math.cos(yaw / 2.0), math.sin(yaw / 2.0)
    return _normalise_quaternion(
        [
            cr * cp * cy + sr * sp * sy,
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
        ]
    )


def frd_ned_euler_to_flu_enu(euler_rad: Iterable[float]) -> np.ndarray:
    """Convert legacy PX4 Euler angles to the project Euler convention."""
    return quaternion_to_euler_rad(frd_ned_to_flu_enu_quaternion(euler_to_quaternion_rad(euler_rad)))


def unwrap_yaw(values_rad: Iterable[float], reference_rad: Iterable[float] | None = None) -> np.ndarray:
    """Unwrap yaw in radians and optionally align its initial branch to a reference."""
    values = np.unwrap(np.asarray(list(values_rad), dtype=float))
    if reference_rad is None or values.size == 0:
        return values
    reference = np.unwrap(np.asarray(list(reference_rad), dtype=float))
    if reference.size == 0:
        return values
    offset = round(float(reference[0] - values[0]) / (2.0 * math.pi)) * 2.0 * math.pi
    return values + offset
