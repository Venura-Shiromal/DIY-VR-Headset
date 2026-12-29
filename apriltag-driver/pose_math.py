"""Pose and rotation-matrix helpers shared by the camera tools."""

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
        if (
            not solved
            or not np.all(np.isfinite(rotation_vector))
            or not np.all(np.isfinite(translation))
        ):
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

    center_cam = translation_cam_from_tag + rotation_cam_from_tag @ translation_tag_to_cube
    rotation_cam_from_cube = rotation_cam_from_tag @ rotation_tag_to_cube
    return center_cam, rotation_cam_from_cube


def average_rotation_matrices(
    rotations: np.ndarray,
    weights: np.ndarray,
) -> np.ndarray:
    """Area-weight rotation matrices and project their mean back onto SO(3)."""
    values = np.asarray(rotations, dtype=np.float64)
    weight_values = np.asarray(weights, dtype=np.float64)
    if values.ndim != 3 or values.shape[1:] != (3, 3) or len(values) == 0:
        raise ValueError("rotations must be a non-empty Nx3x3 array")
    if weight_values.shape != (len(values),) or not np.all(np.isfinite(weight_values)):
        raise ValueError("weights must be one finite value per rotation")
    if np.any(weight_values <= 0.0) or not np.all(np.isfinite(values)):
        raise ValueError("rotations must be finite and weights must be positive")

    weighted_mean = np.average(values, axis=0, weights=weight_values)
    left, _, right_transpose = np.linalg.svd(weighted_mean)
    orientation = left @ right_transpose
    correction = np.eye(3, dtype=np.float64)
    correction[2, 2] = 1.0 if np.linalg.det(orientation) >= 0.0 else -1.0
    projected = left @ correction @ right_transpose
    if not np.all(np.isfinite(projected)):
        raise ValueError("rotation averaging produced a non-finite result")
    return projected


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


def apply_rpy_signs(
    rpy: dict[str, float],
    invert_roll: bool = False,
    invert_pitch: bool = False,
    invert_yaw: bool = False,
) -> dict[str, float]:
    """Apply requested sign changes directly to the RPY values."""
    signs = {
        "roll": -1.0 if invert_roll else 1.0,
        "pitch": -1.0 if invert_pitch else 1.0,
        "yaw": -1.0 if invert_yaw else 1.0,
    }
    result = {axis: float(rpy[axis]) * signs[axis] for axis in signs}
    if not all(np.isfinite(value) for value in result.values()):
        raise ValueError("roll, pitch, and yaw must be finite")
    return result
