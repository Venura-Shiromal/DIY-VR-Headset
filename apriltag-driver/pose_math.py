"""Pose, rotation, and quaternion helpers shared by the camera tools."""

import cv2
import numpy as np


def solve_tag_pose(
    object_corners: np.ndarray,
    image_corners: np.ndarray,
    camera_matrix: np.ndarray,
    dist_coeffs: np.ndarray,
) -> tuple[np.ndarray, np.ndarray, float] | None:
    """Solve a square tag pose, selecting the finite positive-depth fit with lowest reprojection error.

    IPPE_SQUARE is the primary planar-square solution. ITERATIVE is also tried
    because IPPE's alternate planar solution can have a substantially worse fit
    at oblique angles even when solvePnP reports success.
    """
    object_points = np.asarray(object_corners, dtype=np.float64)
    image_points = np.asarray(image_corners, dtype=np.float64)
    if (
        object_points.shape != (4, 3)
        or image_points.shape != (4, 2)
        or not np.all(np.isfinite(object_points))
        or not np.all(np.isfinite(image_points))
    ):
        return None

    candidates: list[tuple[np.ndarray, np.ndarray, float]] = []
    for method in (cv2.SOLVEPNP_IPPE_SQUARE, cv2.SOLVEPNP_ITERATIVE):
        try:
            solved, rotation_vector, translation = cv2.solvePnP(
                object_points,
                image_points,
                camera_matrix,
                dist_coeffs,
                flags=method,
            )
        except cv2.error:
            continue
        if not solved or not np.all(np.isfinite(rotation_vector)) or not np.all(np.isfinite(translation)):
            continue
        if float(translation[2, 0]) <= 0.0:
            continue

        rotation, _ = cv2.Rodrigues(rotation_vector)
        projected, _ = cv2.projectPoints(
            object_points,
            rotation_vector,
            translation,
            camera_matrix,
            dist_coeffs,
        )
        residual = projected.reshape(4, 2) - image_points
        reprojection_rmse = float(np.sqrt(np.mean(np.sum(residual * residual, axis=1))))
        if np.all(np.isfinite(rotation)) and np.isfinite(reprojection_rmse):
            candidates.append((rotation, translation.reshape(3, 1), reprojection_rmse))

    return min(candidates, key=lambda pose: pose[2]) if candidates else None


def compose_cube_pose(
    rotation_cam_from_tag: np.ndarray,
    translation_cam_from_tag: np.ndarray,
    rotation_tag_to_cube: np.ndarray,
    translation_tag_to_cube: np.ndarray,
) -> tuple[np.ndarray, np.ndarray]:
    """Compose the camera-from-tag pose with this project's tag extrinsic convention."""
    rotation_cam_from_tag = np.asarray(rotation_cam_from_tag, dtype=np.float64)
    rotation_tag_to_cube = np.asarray(rotation_tag_to_cube, dtype=np.float64)
    translation_cam_from_tag = np.asarray(translation_cam_from_tag, dtype=np.float64).reshape(3)
    translation_tag_to_cube = np.asarray(translation_tag_to_cube, dtype=np.float64).reshape(3)
    if (
        rotation_cam_from_tag.shape != (3, 3)
        or rotation_tag_to_cube.shape != (3, 3)
        or not np.all(np.isfinite(rotation_cam_from_tag))
        or not np.all(np.isfinite(rotation_tag_to_cube))
        or not np.all(np.isfinite(translation_cam_from_tag))
        or not np.all(np.isfinite(translation_tag_to_cube))
    ):
        raise ValueError("pose extrinsics must be finite 3D vectors and 3x3 matrices")

    center_cam = (
        translation_cam_from_tag
        + rotation_cam_from_tag @ translation_tag_to_cube
    )
    # R_tag_to_cube maps cube-basis vectors into tag coordinates, so it
    # post-multiplies R_cam_from_tag without a transpose here.
    rotation_cam_from_cube = rotation_cam_from_tag @ rotation_tag_to_cube
    return center_cam, rotation_cam_from_cube


def matrix_to_quaternion(rotation: np.ndarray) -> np.ndarray:
    """Convert a 3x3 rotation matrix to a normalized [w, x, y, z] quaternion."""
    matrix = np.asarray(rotation, dtype=np.float64)
    if matrix.shape != (3, 3) or not np.all(np.isfinite(matrix)):
        raise ValueError("rotation must be a finite 3x3 matrix")

    trace = float(np.trace(matrix))
    if trace > 0.0:
        scale = np.sqrt(trace + 1.0) * 2.0
        quaternion = np.array(
            [
                0.25 * scale,
                (matrix[2, 1] - matrix[1, 2]) / scale,
                (matrix[0, 2] - matrix[2, 0]) / scale,
                (matrix[1, 0] - matrix[0, 1]) / scale,
            ]
        )
    else:
        largest_diagonal = int(np.argmax(np.diag(matrix)))
        if largest_diagonal == 0:
            scale = np.sqrt(max(0.0, 1.0 + matrix[0, 0] - matrix[1, 1] - matrix[2, 2])) * 2.0
            quaternion = np.array(
                [
                    (matrix[2, 1] - matrix[1, 2]) / scale,
                    0.25 * scale,
                    (matrix[0, 1] + matrix[1, 0]) / scale,
                    (matrix[0, 2] + matrix[2, 0]) / scale,
                ]
            )
        elif largest_diagonal == 1:
            scale = np.sqrt(max(0.0, 1.0 + matrix[1, 1] - matrix[0, 0] - matrix[2, 2])) * 2.0
            quaternion = np.array(
                [
                    (matrix[0, 2] - matrix[2, 0]) / scale,
                    (matrix[0, 1] + matrix[1, 0]) / scale,
                    0.25 * scale,
                    (matrix[1, 2] + matrix[2, 1]) / scale,
                ]
            )
        else:
            scale = np.sqrt(max(0.0, 1.0 + matrix[2, 2] - matrix[0, 0] - matrix[1, 1])) * 2.0
            quaternion = np.array(
                [
                    (matrix[1, 0] - matrix[0, 1]) / scale,
                    (matrix[0, 2] + matrix[2, 0]) / scale,
                    (matrix[1, 2] + matrix[2, 1]) / scale,
                    0.25 * scale,
                ]
            )

    norm = float(np.linalg.norm(quaternion))
    if not np.isfinite(norm) or norm < 1e-12:
        raise ValueError("rotation produced an invalid quaternion")
    return quaternion / norm


def quaternion_to_matrix(quaternion: np.ndarray) -> np.ndarray:
    """Convert a [w, x, y, z] quaternion to a 3x3 rotation matrix."""
    values = np.asarray(quaternion, dtype=np.float64)
    if values.shape != (4,) or not np.all(np.isfinite(values)):
        raise ValueError("quaternion must be a finite [w, x, y, z] vector")
    norm = float(np.linalg.norm(values))
    if norm < 1e-12:
        raise ValueError("quaternion norm must be non-zero")
    w, x, y, z = values / norm
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def average_quaternions(quaternions: np.ndarray, weights: np.ndarray) -> np.ndarray:
    """Area-weight normalized quaternions after hemisphere-aligning to the largest weight."""
    values = np.asarray(quaternions, dtype=np.float64)
    weight_values = np.asarray(weights, dtype=np.float64)
    if values.ndim != 2 or values.shape[1] != 4 or len(values) == 0:
        raise ValueError("quaternions must be a non-empty Nx4 array")
    if weight_values.shape != (len(values),) or not np.all(np.isfinite(weight_values)):
        raise ValueError("weights must be one finite value per quaternion")
    if np.any(weight_values <= 0.0) or not np.all(np.isfinite(values)):
        raise ValueError("quaternions must be finite and weights must be positive")

    norms = np.linalg.norm(values, axis=1)
    if np.any(norms < 1e-12):
        raise ValueError("quaternion norms must be non-zero")
    values = values / norms[:, np.newaxis]
    reference = values[int(np.argmax(weight_values))]
    aligned = values.copy()
    aligned[np.dot(aligned, reference) < 0.0] *= -1.0

    mean = np.average(aligned, axis=0, weights=weight_values)
    norm = float(np.linalg.norm(mean))
    if not np.isfinite(norm) or norm < 1e-12:
        raise ValueError("weighted quaternion mean is degenerate")
    return mean / norm


def rotation_matrix_to_rpy(
    rotation: np.ndarray,
    euler_order: str = "ZYX",
    degrees: bool = True,
) -> tuple[float, float, float]:
    """Extract roll, pitch, yaw from Rz(yaw) @ Ry(pitch) @ Rx(roll)."""
    if euler_order != "ZYX":
        raise ValueError(f"Unsupported Euler order: {euler_order}")
    matrix = np.asarray(rotation, dtype=np.float64)
    if matrix.shape != (3, 3) or not np.all(np.isfinite(matrix)):
        raise ValueError("rotation must be a finite 3x3 matrix")

    pitch = float(np.arcsin(np.clip(-matrix[2, 0], -1.0, 1.0)))
    if abs(np.cos(pitch)) > 1e-8:
        roll = float(np.arctan2(matrix[2, 1], matrix[2, 2]))
        yaw = float(np.arctan2(matrix[1, 0], matrix[0, 0]))
    else:
        roll = float(np.arctan2(-matrix[1, 2], matrix[1, 1]))
        yaw = 0.0

    angles = (roll, pitch, yaw)
    if degrees:
        return tuple(float(np.rad2deg(angle)) for angle in angles)
    return angles


def rotation_matrix_from_rpy(
    roll: float,
    pitch: float,
    yaw: float,
    euler_order: str = "ZYX",
    degrees: bool = True,
) -> np.ndarray:
    """Build a rotation matrix using Rz(yaw) @ Ry(pitch) @ Rx(roll)."""
    if euler_order != "ZYX":
        raise ValueError(f"Unsupported Euler order: {euler_order}")
    angles = np.asarray([roll, pitch, yaw], dtype=np.float64)
    if not np.all(np.isfinite(angles)):
        raise ValueError("roll, pitch, and yaw must be finite")
    if degrees:
        angles = np.deg2rad(angles)
    roll_radians, pitch_radians, yaw_radians = angles
    cosine_roll, sine_roll = np.cos(roll_radians), np.sin(roll_radians)
    cosine_pitch, sine_pitch = np.cos(pitch_radians), np.sin(pitch_radians)
    cosine_yaw, sine_yaw = np.cos(yaw_radians), np.sin(yaw_radians)
    rotation_x = np.array(
        [
            [1.0, 0.0, 0.0],
            [0.0, cosine_roll, -sine_roll],
            [0.0, sine_roll, cosine_roll],
        ]
    )
    rotation_y = np.array(
        [
            [cosine_pitch, 0.0, sine_pitch],
            [0.0, 1.0, 0.0],
            [-sine_pitch, 0.0, cosine_pitch],
        ]
    )
    rotation_z = np.array(
        [
            [cosine_yaw, -sine_yaw, 0.0],
            [sine_yaw, cosine_yaw, 0.0],
            [0.0, 0.0, 1.0],
        ]
    )
    return rotation_z @ rotation_y @ rotation_x


def invert_pitch_in_rotation(
    rotation: np.ndarray,
    euler_order: str = "ZYX",
    degrees: bool = True,
) -> np.ndarray:
    """Invert only the extracted pitch angle and reconstruct the same ZYX convention."""
    return apply_rpy_axis_inversions(
        rotation,
        invert_pitch=True,
        euler_order=euler_order,
        degrees=degrees,
    )


def apply_rpy_axis_inversions(
    rotation: np.ndarray,
    invert_pitch: bool = False,
    invert_yaw: bool = False,
    euler_order: str = "ZYX",
    degrees: bool = True,
    invert_roll: bool = False,
) -> np.ndarray:
    """Apply selected Euler-axis sign flips once, then rebuild the rotation."""
    roll, pitch, yaw = rotation_matrix_to_rpy(
        rotation,
        euler_order=euler_order,
        degrees=degrees,
    )
    if invert_roll:
        roll = -roll
    if invert_pitch:
        pitch = -pitch
    if invert_yaw:
        yaw = -yaw
    return rotation_matrix_from_rpy(
        roll,
        pitch,
        yaw,
        euler_order=euler_order,
        degrees=degrees,
    )
