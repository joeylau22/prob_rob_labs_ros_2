"""Planar EKF localization, Table 7.2 of Probabilistic Robotics.

The state is the base_link pose [x, y, yaw] in the map frame. Prediction uses the
velocity motion model. The innovation is evaluated in camera_rgb_frame, then the
posterior is transformed back to base_link.
"""

import numpy as np


def wrap_angle(angle):
    return float((angle + np.pi) % (2.0 * np.pi) - np.pi)


def motion(state, v, omega, dt, omega_threshold):
    """Pose after applying body velocity (v, omega) for dt seconds."""
    x, y, theta = state
    if abs(omega) < omega_threshold:
        # Straight line. Heading still integrates omega so a rate just under
        # the threshold does not freeze the yaw.
        x = x + v * dt * np.cos(theta)
        y = y + v * dt * np.sin(theta)
        theta = theta + omega * dt
    else:
        radius = v / omega
        x = x - radius * np.sin(theta) + radius * np.sin(theta + omega * dt)
        y = y + radius * np.cos(theta) - radius * np.cos(theta + omega * dt)
        theta = theta + omega * dt
    return np.array([x, y, wrap_angle(theta)], dtype=float)


def motion_jacobians(state, v, omega, dt, omega_threshold):
    """G = df/d(state) (3x3) and V = df/d(v, omega) (3x2), matching motion()."""
    _, _, theta = state
    if abs(omega) < omega_threshold:
        c = np.cos(theta)
        s = np.sin(theta)
        g = np.array([
            [1.0, 0.0, -v * dt * s],
            [0.0, 1.0, v * dt * c],
            [0.0, 0.0, 1.0],
        ])
        velocity = np.array([
            [dt * c, 0.0],
            [dt * s, 0.0],
            [0.0, dt],
        ])
        return g, velocity

    radius = v / omega
    theta_n = theta + omega * dt
    g = np.array([
        [1.0, 0.0, radius * (-np.cos(theta) + np.cos(theta_n))],
        [0.0, 1.0, radius * (-np.sin(theta) + np.sin(theta_n))],
        [0.0, 0.0, 1.0],
    ])
    velocity = np.array([
        [
            (-np.sin(theta) + np.sin(theta_n)) / omega,
            v * (np.sin(theta) - np.sin(theta_n)) / omega ** 2
            + v * np.cos(theta_n) * dt / omega,
        ],
        [
            (np.cos(theta) - np.cos(theta_n)) / omega,
            -v * (np.cos(theta) - np.cos(theta_n)) / omega ** 2
            + v * np.sin(theta_n) * dt / omega,
        ],
        [0.0, dt],
    ])
    return g, velocity


def predict(state, covariance, v, omega, dt, alphas, omega_threshold):
    """Prediction step. alphas is (a1, a2, a3, a4) from Table 7.2."""
    if dt == 0.0:
        return state.copy(), covariance.copy()
    mean = motion(state, v, omega, dt, omega_threshold)
    g, velocity = motion_jacobians(state, v, omega, dt, omega_threshold)
    a1, a2, a3, a4 = alphas
    motion_noise = np.diag([
        a1 * v * v + a2 * omega * omega,
        a3 * v * v + a4 * omega * omega,
    ])
    predicted = g @ covariance @ g.T + velocity @ motion_noise @ velocity.T
    return mean, _symmetrize(predicted)


def base_to_camera(state, extrinsic):
    """camera_rgb_frame pose of a base_link pose. extrinsic is (x, y, yaw) in base_link."""
    c_x, c_y, c_yaw = extrinsic
    x, y, theta = state
    return np.array([
        x + c_x * np.cos(theta) - c_y * np.sin(theta),
        y + c_x * np.sin(theta) + c_y * np.cos(theta),
        wrap_angle(theta + c_yaw),
    ], dtype=float)


def camera_to_base(camera_state, extrinsic):
    c_x, c_y, c_yaw = extrinsic
    theta = wrap_angle(camera_state[2] - c_yaw)
    return np.array([
        camera_state[0] - c_x * np.cos(theta) + c_y * np.sin(theta),
        camera_state[1] - c_x * np.sin(theta) - c_y * np.cos(theta),
        theta,
    ], dtype=float)


def camera_jacobian(state, extrinsic):
    """Jacobian of base_to_camera with respect to the base pose."""
    c_x, c_y, _ = extrinsic
    theta = state[2]
    a = -c_x * np.sin(theta) - c_y * np.cos(theta)
    b = c_x * np.cos(theta) - c_y * np.sin(theta)
    return np.array([
        [1.0, 0.0, a],
        [0.0, 1.0, b],
        [0.0, 0.0, 1.0],
    ])


def _inverse_camera_jacobian(state, extrinsic):
    jacobian = camera_jacobian(state, extrinsic)
    return np.array([
        [1.0, 0.0, -jacobian[0, 2]],
        [0.0, 1.0, -jacobian[1, 2]],
        [0.0, 0.0, 1.0],
    ])


def expected_measurement(camera_state, landmark_xy):
    """Range and bearing of a landmark from the camera, and H (2x3) in that frame."""
    dx = landmark_xy[0] - camera_state[0]
    dy = landmark_xy[1] - camera_state[1]
    q = dx * dx + dy * dy
    if q < 1e-12:
        return None
    distance = np.sqrt(q)
    bearing = wrap_angle(np.arctan2(dy, dx) - camera_state[2])
    measurement = np.array([distance, bearing], dtype=float)
    jacobian = np.array([
        [-dx / distance, -dy / distance, 0.0],
        [dy / q, -dx / q, -1.0],
    ])
    return measurement, jacobian


def update(state, covariance, measurement, measurement_cov, landmark_xy, extrinsic):
    """Innovation in camera_rgb_frame, then transform the posterior back to base_link."""
    camera = base_to_camera(state, extrinsic)
    jacobian = camera_jacobian(state, extrinsic)
    camera_cov = jacobian @ covariance @ jacobian.T
    expected = expected_measurement(camera, landmark_xy)
    if expected is None:
        return state.copy(), covariance.copy()
    predicted, measurement_jacobian = expected
    innovation = np.asarray(measurement, dtype=float) - predicted
    innovation[1] = wrap_angle(innovation[1])
    noise = np.asarray(measurement_cov, dtype=float)
    innovation_cov = measurement_jacobian @ camera_cov @ measurement_jacobian.T + noise
    gain = np.linalg.solve(innovation_cov, (camera_cov @ measurement_jacobian.T).T).T
    camera = camera + gain @ innovation
    camera[2] = wrap_angle(camera[2])
    identity = np.eye(3)
    residual = identity - gain @ measurement_jacobian
    camera_cov = residual @ camera_cov @ residual.T + gain @ noise @ gain.T

    posterior = camera_to_base(camera, extrinsic)
    back = _inverse_camera_jacobian(posterior, extrinsic)
    return posterior, _symmetrize(back @ camera_cov @ back.T)


def _symmetrize(matrix):
    return 0.5 * (matrix + matrix.T)


def _quat_normalize(quaternion):
    quaternion = np.asarray(quaternion, dtype=float)
    norm = np.linalg.norm(quaternion)
    if norm == 0.0:
        return np.array([0.0, 0.0, 0.0, 1.0])
    return quaternion / norm


def _quat_inverse(quaternion):
    return np.array([-quaternion[0], -quaternion[1], -quaternion[2], quaternion[3]])


def _quat_multiply(left, right):
    lx, ly, lz, lw = left
    rx, ry, rz, rw = right
    return np.array([
        lw * rx + lx * rw + ly * rz - lz * ry,
        lw * ry - lx * rz + ly * rw + lz * rx,
        lw * rz + lx * ry - ly * rx + lz * rw,
        lw * rw - lx * rx - ly * ry - lz * rz,
    ])


def _rotate(quaternion, vector):
    rotated = _quat_multiply(
        _quat_multiply(quaternion, np.array([vector[0], vector[1], vector[2], 0.0])),
        _quat_inverse(quaternion))
    return rotated[:3]


def map_odom_transform(map_translation, map_quaternion, odom_translation, odom_quaternion):
    """T_map_odom = T_map_base * inverse(T_odom_base). Quaternions are xyzw."""
    map_q = _quat_normalize(map_quaternion)
    odom_q = _quat_normalize(odom_quaternion)
    map_t = np.asarray(map_translation, dtype=float)
    odom_t = np.asarray(odom_translation, dtype=float)
    odom_q_inv = _quat_inverse(odom_q)
    odom_t_inv = -_rotate(odom_q_inv, odom_t)
    translation = map_t + _rotate(map_q, odom_t_inv)
    quaternion = _quat_normalize(_quat_multiply(map_q, odom_q_inv))
    return translation, quaternion
