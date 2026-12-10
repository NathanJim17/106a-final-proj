"""UR7e workspace kinematics for the visual servoing, from lab 7 (kin_func / jacobian_func).

The joint twists are in base_link with the arm at home (all joints 0) stretched along +x. The flange is
wrist_3_link, the frame IK and TF use too.
"""
import numpy as np
from scipy.linalg import logm

# Columns: the spatial twists (v, w) of the six joints at home, base_link (lab 7's UR7E_TWISTS)
UR7E_TWISTS = np.array([
    [0.0, -0.1625, -0.1625, -0.1625, -0.1333, -0.0628],
    [0.0, 0.0, 0.0, 0.0, 0.8172, 0.0],
    [0.0, 0.0, 0.4250, 0.8172, 0.0, 0.8172],
    [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    [0.0, 1.0, 1.0, 1.0, 0.0, 1.0],
    [1.0, 0.0, 0.0, 0.0, -1.0, 0.0],
])


def hat(w):
    """3-vector -> skew-symmetric matrix."""
    return np.array([[0.0, -w[2], w[1]], [w[2], 0.0, -w[0]], [-w[1], w[0], 0.0]])


def twist_exp(xi, theta):
    """exp(xi^ theta) in SE(3) for a joint twist (unit w, or w = 0 for a sliding joint)."""
    v, w = xi[:3], xi[3:]
    g = np.eye(4)
    if np.linalg.norm(w) < 1e-9:
        g[:3, 3] = v * theta
        return g
    W = hat(w)
    R = np.eye(3) + np.sin(theta) * W + (1 - np.cos(theta)) * W @ W
    g[:3, :3] = R
    g[:3, 3] = (np.eye(3) - R) @ (W @ v) + np.outer(w, w) @ v * theta
    return g


def adjoint(g):
    R, p = g[:3, :3], g[:3, 3]
    ad = np.zeros((6, 6))
    ad[:3, :3] = R
    ad[3:, 3:] = R
    ad[:3, 3:] = hat(p) @ R
    return ad


def spatial_jacobian(twists, theta):
    """Columns: each joint's twist moved by the joints before it (product of exponentials)."""
    J = np.zeros((6, len(theta)))
    g = np.eye(4)
    for i in range(len(theta)):
        J[:, i] = adjoint(g) @ twists[:, i]
        g = g @ twist_exp(twists[:, i], theta[i])
    return J


def error_twist(g_d, g):
    """xi_e = log(g_d g^-1)^vee: the spatial velocity that takes g to g_d in 1 s."""
    L = np.real(logm(g_d @ np.linalg.inv(g)))
    return np.array([L[0, 3], L[1, 3], L[2, 3], L[2, 1], L[0, 2], L[1, 0]])


def quat_to_R(x, y, z, w):
    n = np.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def pose_matrix(p, R):
    g = np.eye(4)
    g[:3, :3] = R
    g[:3, 3] = p
    return g
