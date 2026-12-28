"""Run pose-math checks without opening a camera: python sanity_check.py."""

from types import SimpleNamespace

import cv2
import numpy as np

from calibrate_cube import (
    CUBE_ROTATIONS,
    FACES,
    OBJECT_CORNERS,
    angular_error_degrees,
    build_calibration,
    face_connectivity,
    load_capture_face_mapping,
    missing_face_pairs,
    render_tag_offsets,
    solve_detection_poses,
    solve_face_extrinsics,
)
import driver
from config import (
    HALF_CUBE_M,
    INVERT_PITCH,
    INVERT_YAW,
    TAG_OFFSETS,
    camera_matrix,
    dist_coeffs,
)
from pose_math import (
    apply_rpy_axis_inversions,
    average_quaternions,
    compose_cube_pose,
    invert_pitch_in_rotation,
    matrix_to_quaternion,
    quaternion_to_matrix,
    rotation_matrix_from_rpy,
    rotation_matrix_to_rpy,
)


def axis_rotation(axis: str, degrees: float) -> np.ndarray:
    angle = np.deg2rad(degrees)
    cosine = np.cos(angle)
    sine = np.sin(angle)
    if axis == "x":
        return np.array([[1, 0, 0], [0, cosine, -sine], [0, sine, cosine]])
    if axis == "y":
        return np.array([[cosine, 0, sine], [0, 1, 0], [-sine, 0, cosine]])
    if axis == "z":
        return np.array([[cosine, -sine, 0], [sine, cosine, 0], [0, 0, 1]])
    raise ValueError(f"Unknown axis: {axis}")


def main() -> None:
    capture_face_map = load_capture_face_mapping()
    assert capture_face_map[1] == "front"
    assert "back" not in capture_face_map.values()

    for tag in TAG_OFFSETS.values():
        extrinsic = np.asarray(tag["R_tag_to_cube"], dtype=np.float64)
        determinant = float(np.linalg.det(extrinsic))
        assert np.allclose(extrinsic.T @ extrinsic, np.eye(3), atol=1e-10)
        assert np.isclose(determinant, 1.0, atol=1e-10)
        assert np.allclose(
            quaternion_to_matrix(matrix_to_quaternion(extrinsic)),
            extrinsic,
            atol=1e-10,
        )

    rotation_tag_to_cube = CUBE_ROTATIONS[3]
    rotation_cam_from_cube = (
        axis_rotation("z", 24.0)
        @ axis_rotation("y", -17.0)
        @ axis_rotation("x", 31.0)
    )
    # In config, R_tag_to_cube maps cube-basis vectors into tag coordinates.
    # Therefore R_cam_from_tag = R_cam_from_cube @ R_tag_to_cube.T, and the
    # driver's post-multiply by R_tag_to_cube recovers the known cube rotation.
    rotation_cam_from_tag = rotation_cam_from_cube @ rotation_tag_to_cube.T
    offset_tag_to_cube = np.array([0.0, 0.0, -HALF_CUBE_M])
    expected_translation = np.array([0.12, -0.08, 0.73])
    translation_cam_from_tag = (
        expected_translation - rotation_cam_from_tag @ offset_tag_to_cube
    )
    recovered_translation, recovered_rotation = compose_cube_pose(
        rotation_cam_from_tag,
        translation_cam_from_tag,
        rotation_tag_to_cube,
        offset_tag_to_cube,
    )
    assert np.allclose(recovered_rotation, rotation_cam_from_cube, atol=1e-10)
    assert np.allclose(recovered_translation, expected_translation, atol=1e-10)
    assert np.allclose(
        rotation_matrix_to_rpy(rotation_cam_from_cube),
        (31.0, -17.0, 24.0),
        atol=1e-10,
    )
    inverted_rotation = invert_pitch_in_rotation(rotation_cam_from_cube)
    assert np.allclose(
        rotation_matrix_to_rpy(inverted_rotation),
        (31.0, 17.0, 24.0),
        atol=1e-10,
    )
    assert np.allclose(
        rotation_matrix_from_rpy(31.0, 17.0, 24.0),
        inverted_rotation,
        atol=1e-10,
    )
    yaw_inverted_rotation = apply_rpy_axis_inversions(
        rotation_cam_from_cube,
        invert_yaw=True,
    )
    assert np.allclose(
        rotation_matrix_to_rpy(yaw_inverted_rotation),
        (31.0, -17.0, -24.0),
        atol=1e-10,
    )
    both_axes_inverted = apply_rpy_axis_inversions(
        rotation_cam_from_cube,
        invert_pitch=True,
        invert_yaw=True,
    )
    assert np.allclose(
        rotation_matrix_to_rpy(both_axes_inverted),
        (31.0, 17.0, -24.0),
        atol=1e-10,
    )

    quaternion = matrix_to_quaternion(rotation_cam_from_cube)
    recovered_quaternion = average_quaternions(
        np.stack([quaternion, -quaternion]),
        np.array([4.0, 1.0]),
    )
    assert np.allclose(
        quaternion_to_matrix(recovered_quaternion),
        rotation_cam_from_cube,
        atol=1e-10,
    )
    assert np.allclose(
        quaternion_to_matrix(matrix_to_quaternion(rotation_cam_from_cube)),
        rotation_cam_from_cube,
        atol=1e-10,
    )

    known = {
        face: (np.eye(3) if index == 0 else CUBE_ROTATIONS[index * 3])
        for index, face in enumerate(FACES)
    }
    calibrated_faces = ("front", "right", "left", "top", "bottom")
    face_to_id = {face: index for index, face in enumerate(calibrated_faces)}
    id_to_face = {tag_id: face for face, tag_id in face_to_id.items()}
    overlapping_pairs = (
        ("front", "right"),
        ("front", "left"),
        ("right", "top"),
        ("left", "bottom"),
    )
    samples = [
        {
            "id_a": face_to_id[face_a],
            "id_b": face_to_id[face_b],
            "rotation_a_from_b": known[face_a] @ known[face_b].T,
            "snap_error_deg": 0.0,
        }
        for face_a, face_b in overlapping_pairs
    ]
    recovered_extrinsics, calibration_report = solve_face_extrinsics(id_to_face, samples)
    assert set(recovered_extrinsics) == set(calibrated_faces)
    assert "back" not in recovered_extrinsics
    for face, extrinsic in recovered_extrinsics.items():
        assert np.allclose(extrinsic, known[face], atol=1e-10)
        assert np.allclose(extrinsic.T @ extrinsic, np.eye(3), atol=1e-10)
        assert np.isclose(np.linalg.det(extrinsic), 1.0, atol=1e-10)
    partial_calibration = build_calibration(
        id_to_face,
        recovered_extrinsics,
        calibration_report,
    )
    assert set(partial_calibration["faces"]) == set(calibrated_faces)
    assert "back" not in render_tag_offsets(partial_calibration)

    live_face_map = {1: "front", 2: "right", 3: "left", 0: "top", 4: "bottom"}
    incomplete_samples = [
        {
            "id_a": 2,
            "id_b": 0,
            "rotation_a_from_b": np.eye(3),
            "snap_error_deg": 0.0,
        },
        {
            "id_a": 3,
            "id_b": 4,
            "rotation_a_from_b": np.eye(3),
            "snap_error_deg": 0.0,
        },
    ]
    connected_faces, isolated_faces = face_connectivity(live_face_map, incomplete_samples)
    assert connected_faces == {"front"}
    assert isolated_faces == {"right", "left", "top", "bottom"}
    suggestions = missing_face_pairs(
        live_face_map,
        incomplete_samples,
        connected_faces,
    )
    assert ("front", "left", 1, 3) in suggestions
    assert ("front", "bottom", 1, 4) in suggestions
    try:
        solve_face_extrinsics(live_face_map, incomplete_samples)
    except RuntimeError as error:
        assert "front-left (IDs 1-3)" in str(error)
        assert "front-bottom (IDs 1-4)" in str(error)
    else:
        raise AssertionError("Disconnected calibration unexpectedly solved.")

    reference_only, _ = solve_face_extrinsics({50: "front"}, [])
    assert set(reference_only) == {"front"}
    assert np.array_equal(reference_only["front"], np.eye(3))
    reference_calibration = build_calibration(
        {50: "front"},
        reference_only,
        {
            "captured_pair_observations": 0,
            "mean_snap_error_deg": None,
            "max_snap_error_deg": None,
            "pair_votes": {},
            "pairwise_closure_error_deg": {},
        },
    )
    assert set(reference_calibration["faces"]) == {"front"}

    angle = np.deg2rad(40.0)
    rotation_y = np.array(
        [
            [np.cos(angle), 0.0, np.sin(angle)],
            [0.0, 1.0, 0.0],
            [-np.sin(angle), 0.0, np.cos(angle)],
        ]
    )
    camera_from_cube = np.diag([1.0, -1.0, -1.0]) @ rotation_y
    front_extrinsic = np.eye(3)
    right_extrinsic = next(
        matrix for matrix in CUBE_ROTATIONS if np.allclose(matrix[2], [-1, 0, 0])
    )
    cube_center = np.array([0.0, 0.0, 0.75])
    synthetic_detections = []
    for tag_id, extrinsic in ((1, front_extrinsic), (2, right_extrinsic)):
        camera_from_tag = camera_from_cube @ extrinsic.T
        tag_center_offset = np.array([0.0, 0.0, -HALF_CUBE_M])
        camera_from_tag_translation = cube_center - camera_from_tag @ tag_center_offset
        rotation_vector, _ = cv2.Rodrigues(camera_from_tag)
        corners, _ = cv2.projectPoints(
            OBJECT_CORNERS,
            rotation_vector,
            camera_from_tag_translation.reshape(3, 1),
            camera_matrix,
            dist_coeffs,
        )
        synthetic_detections.append(
            SimpleNamespace(tag_id=tag_id, corners=corners.reshape(4, 2))
        )

    solved_poses = solve_detection_poses(synthetic_detections)
    observed_pair = solved_poses[1]["rotation"].T @ solved_poses[2]["rotation"]
    expected_pair = front_extrinsic @ right_extrinsic.T
    assert angular_error_degrees(observed_pair, expected_pair) < 1e-6

    original_offsets = driver.TAG_OFFSETS
    driver.TAG_OFFSETS = {
        1: {
            "R_tag_to_cube": np.eye(3),
            "t_tag_to_cube": (0.0, 0.0, -HALF_CUBE_M),
        }
    }
    try:
        camera_from_cube = rotation_matrix_from_rpy(31.0, -17.0, 24.0)
        translation_cube = np.array([0.0, 0.0, 0.72])
        rotation_vector, _ = cv2.Rodrigues(camera_from_cube)
        corners, _ = cv2.projectPoints(
            driver.OBJECT_CORNERS,
            rotation_vector,
            translation_cube.reshape(3, 1),
            camera_matrix,
            dist_coeffs,
        )
        calibrated = SimpleNamespace(tag_id=1, corners=corners.reshape(4, 2))
        unknown = SimpleNamespace(tag_id=99, corners=corners.reshape(4, 2))
        partial_pose = driver.estimate_cube_pose([unknown, calibrated], invert_pitch=False)
        assert partial_pose is not None
        assert partial_pose["tags"] == [1]
        assert np.isclose(partial_pose["rpy"]["pitch"], -17.0, atol=0.1)
        inverted_pose = driver.estimate_cube_pose([calibrated], invert_pitch=True)
        assert inverted_pose is not None
        assert np.isclose(inverted_pose["rpy"]["pitch"], 17.0, atol=0.1)
        default_pose = driver.estimate_cube_pose([calibrated])
        assert default_pose is not None
        assert INVERT_PITCH is True
        assert INVERT_YAW is False
        assert np.isclose(default_pose["rpy"]["pitch"], 17.0, atol=0.1)
        assert np.isclose(default_pose["rpy"]["roll"], 31.0, atol=0.1)
        assert np.isclose(default_pose["rpy"]["yaw"], 24.0, atol=0.1)
        yaw_pose = driver.estimate_cube_pose(
            [calibrated],
            invert_pitch=False,
            invert_yaw=True,
        )
        assert yaw_pose is not None
        assert np.isclose(yaw_pose["rpy"]["pitch"], -17.0, atol=0.1)
        assert np.isclose(yaw_pose["rpy"]["roll"], 31.0, atol=0.1)
        assert np.isclose(yaw_pose["rpy"]["yaw"], -24.0, atol=0.1)
        assert np.allclose(
            quaternion_to_matrix(inverted_pose["quat"]),
            inverted_pose["rotation"],
            atol=1e-10,
        )
        assert np.allclose(
            rotation_matrix_from_rpy(**inverted_pose["rpy"]),
            inverted_pose["rotation"],
            atol=1e-10,
        )
        assert np.allclose(
            quaternion_to_matrix(yaw_pose["quat"]),
            rotation_matrix_from_rpy(**yaw_pose["rpy"]),
            atol=1e-10,
        )
        assert driver.estimate_cube_pose([unknown]) is None
    finally:
        driver.TAG_OFFSETS = original_offsets

    print(
        "Pose math, independent pitch/yaw inversion, calibration connectivity guidance, "
        "partial-face calibration, unknown-ID filtering, and IPPE pose checks passed."
    )


if __name__ == "__main__":
    main()
