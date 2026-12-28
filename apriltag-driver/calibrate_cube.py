"""Interactively map the physical cube's tag IDs and verify their rotations.

Capture several views containing two or more tags, then map their IDs to the
physical faces. Relative PnP rotations are invariant to cube/camera motion.
"""

import argparse
from collections import Counter, defaultdict, deque
import itertools
import json
import logging
import os
from pathlib import Path
import re
import time
from typing import Any

import cv2
import numpy as np
from pupil_apriltags import Detector

from config import (
    CAM_INDEX,
    DETECTOR_THREADS,
    FRAME_H,
    FRAME_W,
    HALF_CUBE_M,
    MIN_DETECTION_AREA_PX,
    TAG_SIZE_M,
    camera_matrix,
    dist_coeffs,
)
from pose_math import solve_tag_pose

LOGGER = logging.getLogger("cube-calibration")
HERE = Path(__file__).resolve().parent
CALIBRATION_PATH = HERE / "cube_calibration.json"
CONFIG_PATH = HERE / "config.py"
FACES = ("front", "back", "right", "left", "top", "bottom")
FACE_INDEX = {face: index for index, face in enumerate(FACES)}
REFERENCE_FACE = "front"
REFERENCE_TAG_ID = 1
SNAP_ERROR_LIMIT_DEG = 12.0
OBJECT_CORNERS = np.array(
    [
        [-TAG_SIZE_M / 2, TAG_SIZE_M / 2, 0.0],
        [TAG_SIZE_M / 2, TAG_SIZE_M / 2, 0.0],
        [TAG_SIZE_M / 2, -TAG_SIZE_M / 2, 0.0],
        [-TAG_SIZE_M / 2, -TAG_SIZE_M / 2, 0.0],
    ],
    dtype=np.float64,
)


def cube_rotations() -> tuple[np.ndarray, ...]:
    """Return all 24 proper signed-permutation rotations of a cube."""
    rotations = []
    for permutation in itertools.permutations(range(3)):
        for signs in itertools.product((-1, 1), repeat=3):
            matrix = np.zeros((3, 3), dtype=np.float64)
            matrix[np.arange(3), permutation] = signs
            if np.linalg.det(matrix) > 0.5:
                rotations.append(matrix)
    return tuple(rotations)


CUBE_ROTATIONS = cube_rotations()


def project_to_rotation(matrix: np.ndarray) -> np.ndarray:
    """Project a finite near-rotation matrix onto SO(3)."""
    value = np.asarray(matrix, dtype=np.float64)
    if value.shape != (3, 3) or not np.all(np.isfinite(value)):
        raise ValueError("Expected a finite 3x3 rotation matrix")
    left, _, right = np.linalg.svd(value)
    result = left @ right
    if np.linalg.det(result) < 0:
        left[:, -1] *= -1
        result = left @ right
    return result


def angular_error_degrees(left: np.ndarray, right: np.ndarray) -> float:
    """Return the shortest SO(3) angular distance between two rotations."""
    relative = project_to_rotation(left).T @ project_to_rotation(right)
    cosine = np.clip((np.trace(relative) - 1.0) / 2.0, -1.0, 1.0)
    return float(np.rad2deg(np.arccos(cosine)))


def snap_to_cube_rotation(matrix: np.ndarray) -> tuple[np.ndarray, float]:
    """Snap a pose-relative rotation to the nearest proper cube rotation."""
    projected = project_to_rotation(matrix)
    snapped = min(CUBE_ROTATIONS, key=lambda candidate: angular_error_degrees(projected, candidate))
    return snapped.copy(), angular_error_degrees(projected, snapped)


def tag_area(corners: np.ndarray) -> float:
    contour = np.asarray(corners, dtype=np.float32).reshape((-1, 1, 2))
    return float(cv2.contourArea(contour))


def solve_detection_poses(detections: list[Any]) -> dict[int, dict[str, Any]]:
    """Keep the largest valid detection for each ID and solve its camera pose."""
    poses: dict[int, dict[str, Any]] = {}
    for detection in detections:
        tag_id = int(detection.tag_id)
        corners = np.asarray(detection.corners, dtype=np.float64)
        if corners.shape != (4, 2) or not np.all(np.isfinite(corners)):
            continue
        area = tag_area(corners)
        if area < MIN_DETECTION_AREA_PX:
            continue

        solved_pose = solve_tag_pose(OBJECT_CORNERS, corners, camera_matrix, dist_coeffs)
        if solved_pose is None:
            continue
        rotation_cam_from_tag, _, _ = solved_pose
        if not np.all(np.isfinite(rotation_cam_from_tag)):
            continue
        previous = poses.get(tag_id)
        if previous is None or area > previous["area"]:
            poses[tag_id] = {
                "rotation": rotation_cam_from_tag,
                "area": area,
            }
    return poses


def open_camera(camera_index: int) -> cv2.VideoCapture:
    capture = cv2.VideoCapture(camera_index)
    capture.set(cv2.CAP_PROP_FRAME_WIDTH, FRAME_W)
    capture.set(cv2.CAP_PROP_FRAME_HEIGHT, FRAME_H)
    if not capture.isOpened():
        capture.release()
        raise RuntimeError(f"Could not open camera index {camera_index}")
    return capture


def draw_detections(frame: np.ndarray, detections: list[Any], poses: dict[int, dict[str, Any]]) -> None:
    for detection in detections:
        tag_id = int(detection.tag_id)
        corners = np.asarray(detection.corners, dtype=np.int32)
        accepted = tag_id in poses
        color = (50, 220, 110) if accepted else (80, 130, 230)
        cv2.polylines(frame, [corners], True, color, 2)
        origin = tuple(corners[0])
        label = f"ID {tag_id}  {tag_area(detection.corners):.0f}px"
        cv2.putText(
            frame,
            label,
            origin,
            cv2.FONT_HERSHEY_SIMPLEX,
            0.52,
            color,
            2,
            cv2.LINE_AA,
        )


def load_capture_face_mapping() -> dict[int, str]:
    """Use the last saved mapping for live feedback, or the known front reference."""
    if not CALIBRATION_PATH.exists():
        return {REFERENCE_TAG_ID: REFERENCE_FACE}
    calibration = load_calibration(CALIBRATION_PATH)
    return {
        int(entry["tag_id"]): face
        for face, entry in calibration["faces"].items()
    }


def face_connectivity(
    id_to_face: dict[int, str],
    pair_samples: list[dict[str, Any]],
) -> tuple[set[str], set[str]]:
    """Return faces connected and isolated relative to the mapped front face."""
    mapped_faces = set(id_to_face.values())
    if REFERENCE_FACE not in mapped_faces:
        return set(), mapped_faces

    adjacency: dict[str, set[str]] = defaultdict(set)
    for sample in pair_samples:
        face_a = id_to_face.get(sample["id_a"])
        face_b = id_to_face.get(sample["id_b"])
        if face_a is None or face_b is None or face_a == face_b:
            continue
        adjacency[face_a].add(face_b)
        adjacency[face_b].add(face_a)

    connected = {REFERENCE_FACE}
    queue = deque([REFERENCE_FACE])
    while queue:
        face = queue.popleft()
        for neighbor in adjacency[face] - connected:
            connected.add(neighbor)
            queue.append(neighbor)
    return connected, mapped_faces - connected


def missing_face_pairs(
    id_to_face: dict[int, str],
    pair_samples: list[dict[str, Any]],
    connected_faces: set[str],
) -> list[tuple[str, str, int, int]]:
    """Suggest unobserved edges linking every isolated face to the connected graph."""
    face_to_id = {face: tag_id for tag_id, face in id_to_face.items()}
    observed_pairs = set()
    for sample in pair_samples:
        face_a = id_to_face.get(sample["id_a"])
        face_b = id_to_face.get(sample["id_b"])
        if face_a is None or face_b is None or face_a == face_b:
            continue
        observed_pairs.add(tuple(sorted((face_a, face_b), key=FACE_INDEX.__getitem__)))

    isolated_faces = set(face_to_id) - connected_faces
    candidates = []
    for isolated in sorted(isolated_faces, key=FACE_INDEX.__getitem__):
        for connected in sorted(connected_faces, key=FACE_INDEX.__getitem__):
            pair = tuple(sorted((isolated, connected), key=FACE_INDEX.__getitem__))
            if pair not in observed_pairs:
                candidates.append(
                    (pair[0], pair[1], face_to_id[pair[0]], face_to_id[pair[1]])
                )
    return candidates


def run_capture(
    camera_index: int,
    id_to_face: dict[int, str] | None = None,
) -> tuple[set[int], list[dict[str, Any]]]:
    """Capture pairwise observations when the user presses S."""
    if id_to_face is None:
        id_to_face = load_capture_face_mapping()
    detector = Detector(
        families="tag36h11",
        nthreads=DETECTOR_THREADS,
        quad_decimate=1.5,
        refine_edges=True,
    )
    capture = open_camera(camera_index)
    captured_ids: set[int] = set()
    pair_samples: list[dict[str, Any]] = []
    window = "Cube face calibration"
    print("Show two or more cube faces at once, then press S to capture their relative poses.")
    print("Rotate the cube to collect overlapping face pairs; press Q when done.")
    print(
        "Live face connectivity uses the saved mapping (IDs can still be remapped "
        "after capture): "
        + ", ".join(
            f"{face}=ID {tag_id}"
            for tag_id, face in sorted(
                id_to_face.items(),
                key=lambda item: FACE_INDEX[item[1]],
            )
        )
    )
    last_connectivity: tuple[tuple[str, ...], tuple[str, ...]] | None = None
    try:
        while True:
            ok, frame = capture.read()
            if not ok or frame is None:
                raise RuntimeError("Camera stopped returning frames")

            detections = detector.detect(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))
            poses = solve_detection_poses(detections)
            captured_ids.update(poses)
            draw_detections(frame, detections, poses)
            visible = ", ".join(str(tag_id) for tag_id in sorted(poses)) or "none"
            connected, isolated = face_connectivity(id_to_face, pair_samples)
            connected_names = sorted(connected, key=FACE_INDEX.__getitem__)
            isolated_names = sorted(isolated, key=FACE_INDEX.__getitem__)
            connectivity_state = (tuple(connected_names), tuple(isolated_names))
            if connectivity_state != last_connectivity:
                print(
                    "Reference connectivity — connected: "
                    + (", ".join(connected_names) or "none")
                    + "; still isolated: "
                    + (", ".join(isolated_names) or "none")
                )
                last_connectivity = connectivity_state
            cv2.putText(
                frame,
                f"Valid IDs: {visible} | pairs captured: {len(pair_samples)}",
                (12, 24),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.55,
                (255, 255, 255),
                2,
                cv2.LINE_AA,
            )
            cv2.putText(
                frame,
                "Connected to front: " + (", ".join(connected_names) or "none"),
                (12, 48),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.48,
                (60, 220, 110),
                2,
                cv2.LINE_AA,
            )
            cv2.putText(
                frame,
                "Still isolated: " + (", ".join(isolated_names) or "none"),
                (12, 72),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.48,
                (60, 150, 255) if isolated_names else (255, 255, 255),
                2 if isolated_names else 1,
                cv2.LINE_AA,
            )
            cv2.putText(
                frame,
                "S: capture this view   Q: finish",
                (12, 96),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                (255, 255, 255),
                1,
                cv2.LINE_AA,
            )
            cv2.imshow(window, frame)
            key = cv2.waitKey(1) & 0xFF
            if key == ord("q"):
                break
            if key != ord("s"):
                continue
            if len(poses) < 2:
                print("Capture skipped: show at least two valid tag IDs together.")
                continue

            ids = sorted(poses)
            new_pairs = 0
            for index, id_a in enumerate(ids):
                for id_b in ids[index + 1 :]:
                    rotation_a_from_b = (
                        poses[id_a]["rotation"].T @ poses[id_b]["rotation"]
                    )
                    snapped, error = snap_to_cube_rotation(rotation_a_from_b)
                    pair_samples.append(
                        {
                            "id_a": id_a,
                            "id_b": id_b,
                            "rotation_a_from_b": snapped,
                            "snap_error_deg": error,
                        }
                    )
                    new_pairs += 1
            print(f"Captured IDs {ids}; added {new_pairs} pair observations.")
            connected, isolated = face_connectivity(id_to_face, pair_samples)
            print(
                "Reference connectivity — connected: "
                + (", ".join(sorted(connected, key=FACE_INDEX.__getitem__)) or "none")
                + "; still isolated: "
                + (", ".join(sorted(isolated, key=FACE_INDEX.__getitem__)) or "none")
            )
    finally:
        capture.release()
        cv2.destroyAllWindows()

    if not captured_ids:
        raise RuntimeError("No valid tags were captured.")
    return captured_ids, pair_samples


def request_face_mapping(captured_ids: set[int]) -> dict[int, str]:
    """Ask the operator to identify captured IDs; blank omits an untagged face."""
    by_id: dict[int, str] = {}
    used_ids: set[int] = set()
    print("\nMap the printed tag IDs to the physical cube faces.")
    print("IDs observed during capture: " + ", ".join(map(str, sorted(captured_ids))))
    for face in FACES:
        while True:
            raw_id = input(f"Tag ID on {face} (blank if no tag): ").strip()
            if not raw_id:
                if face == "front":
                    print("The front face is the required cube reference.")
                    continue
                break
            try:
                tag_id = int(raw_id)
            except ValueError:
                print("Enter a numeric tag ID.")
                continue
            if tag_id not in captured_ids:
                print("That ID was not captured; recapture the face before mapping it.")
                continue
            if tag_id in used_ids:
                print("Each physical face must map to a distinct tag ID.")
                continue
            by_id[tag_id] = face
            used_ids.add(tag_id)
            break
    return by_id


def matrix_key(matrix: np.ndarray) -> tuple[int, ...]:
    return tuple(np.rint(matrix).astype(int).reshape(-1).tolist())


def solve_face_extrinsics(
    id_to_face: dict[int, str],
    pair_samples: list[dict[str, Any]],
) -> tuple[dict[str, np.ndarray], dict[str, Any]]:
    """Solve face transforms relative to front using the driver's post-multiply."""
    requested_faces = set(id_to_face.values())
    if not id_to_face or "front" not in requested_faces:
        raise RuntimeError("Map at least the front reference tag before saving calibration.")
    if requested_faces - set(FACES):
        raise RuntimeError("Face mapping contains an unsupported face name.")
    if len(requested_faces) != len(id_to_face):
        raise RuntimeError("Each calibrated face must have a distinct tag ID.")

    grouped: dict[tuple[str, str], list[np.ndarray]] = defaultdict(list)
    snap_errors: list[float] = []
    for sample in pair_samples:
        id_a, id_b = sample["id_a"], sample["id_b"]
        if id_a not in id_to_face or id_b not in id_to_face:
            continue
        face_a, face_b = id_to_face[id_a], id_to_face[id_b]
        if face_a == face_b:
            continue

        # Q_ab = R_cam_from_tag_a.T @ R_cam_from_tag_b.
        # Since E_i = R_tag_i_to_cube and R_cam_from_cube = R_cam_from_tag_i @ E_i,
        # Q_ab = E_a @ E_b.T. The face-order normalization below preserves this.
        relative = sample["rotation_a_from_b"]
        if FACE_INDEX[face_a] > FACE_INDEX[face_b]:
            face_a, face_b = face_b, face_a
            relative = relative.T
        grouped[(face_a, face_b)].append(relative)
        snap_errors.append(float(sample["snap_error_deg"]))

    consensus: dict[tuple[str, str], np.ndarray] = {}
    pair_votes: dict[str, Any] = {}
    for pair, observations in grouped.items():
        keys = Counter(matrix_key(value) for value in observations)
        most_common = keys.most_common()
        if len(most_common) > 1 and most_common[0][1] == most_common[1][1]:
            raise RuntimeError(
                f"Pair {pair[0]}-{pair[1]} has a tied rotation vote; capture more views."
            )
        chosen = np.asarray(most_common[0][0], dtype=np.float64).reshape(3, 3)
        consensus[pair] = chosen
        pair_votes[f"{pair[0]}-{pair[1]}"] = {
            "observations": len(observations),
            "consensus_votes": most_common[0][1],
            "max_consensus_error_deg": max(
                angular_error_degrees(chosen, value) for value in observations
            ),
        }

    adjacency: dict[str, list[tuple[str, np.ndarray]]] = defaultdict(list)
    for (face_a, face_b), relative in consensus.items():
        # Q_ab = E_a @ E_b.T, therefore E_b = Q_ab.T @ E_a.
        adjacency[face_a].append((face_b, relative.T))
        adjacency[face_b].append((face_a, relative))

    extrinsics = {"front": np.eye(3, dtype=np.float64)}
    queue = deque(["front"])
    while queue:
        face = queue.popleft()
        for neighbor, relative_step in adjacency[face]:
            candidate = relative_step @ extrinsics[face]
            if neighbor in extrinsics:
                if angular_error_degrees(extrinsics[neighbor], candidate) > 1e-5:
                    raise RuntimeError(
                        f"Pair observations disagree around a loop at {neighbor}; "
                        "capture cleaner overlapping views."
                    )
                continue
            extrinsics[neighbor] = candidate
            queue.append(neighbor)

    missing = [face for face in requested_faces if face not in extrinsics]
    if missing:
        connected_faces = set(extrinsics)
        suggestions = missing_face_pairs(id_to_face, pair_samples, connected_faces)
        pair_text = ", ".join(
            f"{face_a}-{face_b} (IDs {id_a}-{id_b})"
            for face_a, face_b, id_a, id_b in suggestions
        )
        raise RuntimeError(
            "Mapped faces are not connected to the front reference by captured pairs: "
            + ", ".join(sorted(missing, key=FACE_INDEX.__getitem__))
            + ". Capture at least one missing pair to join each isolated face to the "
            "connected graph: "
            + (pair_text or "no candidate pairs available")
            + "."
        )

    edge_errors = {}
    for (face_a, face_b), observed in consensus.items():
        expected = extrinsics[face_a] @ extrinsics[face_b].T
        edge_errors[f"{face_a}-{face_b}"] = angular_error_degrees(expected, observed)

    for face, matrix in extrinsics.items():
        if not np.allclose(matrix.T @ matrix, np.eye(3), atol=1e-10):
            raise RuntimeError(f"Solved transform for {face} is not orthogonal.")
        if not np.isclose(np.linalg.det(matrix), 1.0, atol=1e-10):
            raise RuntimeError(f"Solved transform for {face} is not a proper rotation.")

    report = {
        "captured_pair_observations": sum(len(values) for values in grouped.values()),
        "mean_snap_error_deg": float(np.mean(snap_errors)) if snap_errors else None,
        "max_snap_error_deg": float(max(snap_errors)) if snap_errors else None,
        "pair_votes": pair_votes,
        "pairwise_closure_error_deg": edge_errors,
    }
    if report["max_snap_error_deg"] is not None and report["max_snap_error_deg"] > SNAP_ERROR_LIMIT_DEG:
        LOGGER.warning(
            "Maximum unsnapped relative-rotation error is %.2f degrees (limit %.1f).",
            report["max_snap_error_deg"],
            SNAP_ERROR_LIMIT_DEG,
        )
    return extrinsics, report


def build_calibration(
    id_to_face: dict[int, str],
    extrinsics: dict[str, np.ndarray],
    report: dict[str, Any],
) -> dict[str, Any]:
    faces = {}
    tag_offsets = {}
    for tag_id, face in sorted(id_to_face.items()):
        matrix = np.rint(extrinsics[face]).astype(int).tolist()
        offset = [0.0, 0.0, -float(HALF_CUBE_M)]
        face_entry = {
            "tag_id": tag_id,
            "R_tag_to_cube": matrix,
            "t_tag_to_cube": offset,
        }
        faces[face] = face_entry
        tag_offsets[str(tag_id)] = {
            "R_tag_to_cube": matrix,
            "t_tag_to_cube": offset,
        }
    return {
        "version": 1,
        "reference_face": "front",
        "matrix_convention": (
            "R_tag_to_cube maps cube-frame vectors into tag coordinates; "
            "R_cam_from_cube = R_cam_from_tag @ R_tag_to_cube."
        ),
        "translation_assumption": (
            "Tags are centered on their face and local +Z points outward; "
            "t_tag_to_cube = [0, 0, -HALF_CUBE_M] in each tag frame."
        ),
        "tag_size_m": float(TAG_SIZE_M),
        "half_cube_m": float(HALF_CUBE_M),
        "faces": faces,
        "tag_offsets": tag_offsets,
        "verification": report,
    }


def render_tag_offsets(calibration: dict[str, Any]) -> str:
    lines = ["TAG_OFFSETS = {"]
    for face in FACES:
        if face not in calibration["faces"]:
            continue
        entry = calibration["faces"][face]
        tag_id = int(entry["tag_id"])
        lines.append(f"    # Calibrated {face} face.")
        lines.append(f"    {tag_id}: {{")
        lines.append('        "R_tag_to_cube": (')
        for row in entry["R_tag_to_cube"]:
            formatted_row = ", ".join("{:.1f}".format(float(value)) for value in row)
            lines.append(f"            ({formatted_row}),")
        lines.append("        ),")
        offset = entry["t_tag_to_cube"]
        lines.append(
            '        "t_tag_to_cube": '
            f"({', '.join(f'{float(value):.8f}' for value in offset)}),"
        )
        lines.append("    },")
    lines.append("}")
    return "\n".join(lines)


def apply_tag_offsets(calibration: dict[str, Any]) -> None:
    source = CONFIG_PATH.read_text(encoding="utf-8")
    replacement = (
        "# BEGIN GENERATED TAG_OFFSETS\n"
        + render_tag_offsets(calibration)
        + "\n# END GENERATED TAG_OFFSETS"
    )
    updated, count = re.subn(
        r"(?ms)^# BEGIN GENERATED TAG_OFFSETS\s*\n.*?^# END GENERATED TAG_OFFSETS\s*$",
        replacement,
        source,
        count=1,
    )
    if count != 1:
        raise RuntimeError("Could not find the generated TAG_OFFSETS markers in config.py.")
    temporary = CONFIG_PATH.with_suffix(".py.tmp")
    temporary.write_text(updated, encoding="utf-8")
    os.replace(temporary, CONFIG_PATH)


def save_calibration(path: Path, calibration: dict[str, Any]) -> None:
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(json.dumps(calibration, indent=2) + "\n", encoding="utf-8")
    os.replace(temporary, path)


def print_calibration_table(calibration: dict[str, Any]) -> None:
    print("\nCalibrated face transforms (determinant and sticker correction matrix):")
    print("ID   FACE      DET(R)     R_tag_to_cube")
    for face in FACES:
        if face not in calibration["faces"]:
            continue
        entry = calibration["faces"][face]
        matrix = np.asarray(entry["R_tag_to_cube"], dtype=np.float64)
        compact = "; ".join(
            "[" + " ".join(f"{int(value):2d}" for value in row) + "]"
            for row in matrix
        )
        print(
            f"{entry['tag_id']:<4} {face:<9} "
            f"{np.linalg.det(matrix):.6f}  {compact}"
        )
    verification = calibration["verification"]
    if verification["mean_snap_error_deg"] is None:
        print("Relative-pose snap error: no pair observations (front reference only).")
    else:
        print(
            "Relative-pose snap error: "
            f"mean={verification['mean_snap_error_deg']:.2f} deg, "
            f"max={verification['max_snap_error_deg']:.2f} deg"
        )
    print("Pairwise closure errors (deg): " + str(verification["pairwise_closure_error_deg"]))


def load_calibration(path: Path) -> dict[str, Any]:
    data = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError(f"{path} must contain a calibration object.")
    faces = data.get("faces")
    if (
        not isinstance(faces, dict)
        or not faces
        or "front" not in faces
        or set(faces) - set(FACES)
    ):
        raise ValueError(f"{path} must contain a non-empty calibrated face subset including front.")
    try:
        tag_ids = [int(entry["tag_id"]) for entry in faces.values()]
    except (KeyError, TypeError, ValueError) as error:
        raise ValueError(f"{path} contains a face without a valid tag_id.") from error
    if len(set(tag_ids)) != len(tag_ids):
        raise ValueError(f"{path} assigns one tag ID to more than one face.")
    offsets = data.get("tag_offsets")
    if not isinstance(offsets, dict) or set(offsets) != {str(tag_id) for tag_id in tag_ids}:
        raise ValueError(f"{path} tag_offsets must contain exactly the calibrated IDs.")
    for face, entry in faces.items():
        try:
            matrix = np.asarray(entry["R_tag_to_cube"], dtype=np.float64)
            translation = np.asarray(entry["t_tag_to_cube"], dtype=np.float64)
        except (KeyError, TypeError, ValueError) as error:
            raise ValueError(f"Invalid extrinsic for face {face} in {path}.") from error
        if (
            matrix.shape != (3, 3)
            or not np.allclose(matrix.T @ matrix, np.eye(3), atol=1e-10)
            or not np.isclose(np.linalg.det(matrix), 1.0, atol=1e-10)
        ):
            raise ValueError(f"Invalid proper rotation for face {face} in {path}.")
        if translation.shape != (3,) or not np.all(np.isfinite(translation)):
            raise ValueError(f"Invalid translation for face {face} in {path}.")
    return data


def run_check(camera_index: int, calibration: dict[str, Any]) -> None:
    """Report camera-frame relative rotation error for visible calibrated pairs."""
    tag_faces = {
        int(entry["tag_id"]): face for face, entry in calibration["faces"].items()
    }
    transforms = {
        face: np.asarray(entry["R_tag_to_cube"], dtype=np.float64)
        for face, entry in calibration["faces"].items()
    }
    detector = Detector(
        families="tag36h11",
        nthreads=DETECTOR_THREADS,
        quad_decimate=1.5,
        refine_edges=True,
    )
    capture = open_camera(camera_index)
    window = "Cube calibration check (dry run)"
    last_report = 0.0
    try:
        while True:
            ok, frame = capture.read()
            if not ok or frame is None:
                raise RuntimeError("Camera stopped returning frames")
            detections = detector.detect(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))
            poses = solve_detection_poses(detections)
            draw_detections(frame, detections, poses)
            visible = [tag_id for tag_id in sorted(poses) if tag_id in tag_faces]
            errors = []
            for index, id_a in enumerate(visible):
                for id_b in visible[index + 1 :]:
                    face_a, face_b = tag_faces[id_a], tag_faces[id_b]
                    observed = poses[id_a]["rotation"].T @ poses[id_b]["rotation"]
                    expected = transforms[face_a] @ transforms[face_b].T
                    error = angular_error_degrees(expected, observed)
                    errors.append((face_a, face_b, error))

            y = 76
            for face_a, face_b, error in errors[:5]:
                cv2.putText(
                    frame,
                    f"{face_a}-{face_b}: {error:.1f} deg",
                    (12, y),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.55,
                    (60, 220, 110) if error <= SNAP_ERROR_LIMIT_DEG else (40, 80, 240),
                    2,
                    cv2.LINE_AA,
                )
                y += 24
            cv2.putText(
                frame,
                "DRY RUN: no files changed | Q: quit",
                (12, 24),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.55,
                (255, 255, 255),
                2,
                cv2.LINE_AA,
            )
            cv2.imshow(window, frame)
            now = time.monotonic()
            if errors and now - last_report >= 1.0:
                print(
                    "Visible pair angular errors: "
                    + ", ".join(
                        f"{face_a}-{face_b}={error:.2f} deg"
                        for face_a, face_b, error in errors
                    )
                )
                last_report = now
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break
    finally:
        capture.release()
        cv2.destroyAllWindows()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--camera-index", type=int, default=CAM_INDEX)
    parser.add_argument(
        "--dry-run",
        "--check",
        action="store_true",
        help="use cube_calibration.json to report live pairwise angular errors without writing",
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=CALIBRATION_PATH,
        help="calibration JSON output path",
    )
    parser.add_argument(
        "--no-apply",
        action="store_true",
        help="save JSON but do not replace TAG_OFFSETS in config.py",
    )
    args = parser.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(message)s")

    if args.dry_run:
        calibration = load_calibration(args.output)
        run_check(args.camera_index, calibration)
        return

    capture_mapping = load_capture_face_mapping()
    captured_ids, pair_samples = run_capture(args.camera_index, capture_mapping)
    id_to_face = request_face_mapping(captured_ids)
    extrinsics, report = solve_face_extrinsics(id_to_face, pair_samples)
    calibration = build_calibration(id_to_face, extrinsics, report)
    print_calibration_table(calibration)
    save_calibration(args.output, calibration)
    print(f"\nSaved calibration to {args.output}")

    if args.no_apply:
        print("config.py was not changed (--no-apply).")
        return
    max_error = report["max_snap_error_deg"]
    if max_error is not None and max_error > SNAP_ERROR_LIMIT_DEG:
        prompt = (
            f"Maximum snap error exceeds {SNAP_ERROR_LIMIT_DEG:.1f} deg. "
            "Apply anyway? [y/N] "
        )
        answer = input(prompt).strip().lower()
        if answer not in ("y", "yes"):
            print("config.py was left unchanged; improve the captures and try again.")
            return
    else:
        answer = input("Apply these measured matrices to config.py TAG_OFFSETS? [Y/n] ").strip().lower()
    if answer not in ("", "y", "yes"):
        print("config.py was left unchanged.")
        return
    apply_tag_offsets(calibration)
    print(f"Updated {CONFIG_PATH} TAG_OFFSETS from the saved calibration.")


if __name__ == "__main__":
    main()
