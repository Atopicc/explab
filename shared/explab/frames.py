"""Change world ENU to NED and body FLU to FRD, or the reverse."""

import numpy as np

ENU_NED = np.array([[0, 1, 0], [1, 0, 0], [0, 0, -1]])
FLU_FRD = np.diag([1, -1, -1])


def multiply(a, b):
    x, y = a[:3], b[:3]
    return np.r_[a[3] * y + b[3] * x + np.cross(x, y), a[3] * b[3] - x @ y]


def convert_attitude(q):
    q = np.asarray(q, float)
    if q.shape != (4,) or not np.isclose(np.linalg.norm(q), 1):
        raise ValueError("unit quaternion required")
    a = np.array([1, 1, 0, 0]) / np.sqrt(2)
    b = np.array([-1, 0, 0, 0])
    return multiply(multiply(a, q), b)
