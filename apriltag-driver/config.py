"""Camera, tag layout, and local WebSocket server configuration."""

import numpy as np  # pyright: ignore[reportMissingImports]

TAG_SIZE_M = 0.045
HALF_CUBE_M = 0.03125
CAM_INDEX = 0
FRAME_W = 640
FRAME_H = 480
EULER_ORDER = "ZYX"
DEGREES = True
# Output-axis adjustments; independent of calibrated per-face TAG_OFFSETS.
INVERT_ROLL: bool = False
INVERT_PITCH: bool = False
INVERT_YAW: bool = False

# R_tag_to_cube is the cube-basis-to-tag-basis rotation used by
# R_cam_from_cube = R_cam_from_tag @ R_tag_to_cube. Matrices are listed as
# rows; each tag's local +Z points outward from its cube face. t_tag_to_cube
# points from the tag origin to the cube center, expressed in tag coordinates.
# Five-face calibration; the untagged back face is intentionally omitted.
# calibrate_cube.py replaces this block with only mapped tag IDs.
# BEGIN GENERATED TAG_OFFSETS
TAG_OFFSETS = {
    # Calibrated front face.
    1: {
        "R_tag_to_cube": (
            (1.0, 0.0, 0.0),
            (0.0, 1.0, 0.0),
            (0.0, 0.0, 1.0),
        ),
        "t_tag_to_cube": (0.00000000, 0.00000000, -0.03125000),
    },
    # Calibrated right face.
    2: {
        "R_tag_to_cube": (
            (0.0, 0.0, -1.0),
            (0.0, 1.0, 0.0),
            (1.0, 0.0, 0.0),
        ),
        "t_tag_to_cube": (0.00000000, 0.00000000, -0.03125000),
    },
    # Calibrated left face.
    3: {
        "R_tag_to_cube": (
            (0.0, 0.0, 1.0),
            (0.0, 1.0, 0.0),
            (-1.0, 0.0, 0.0),
        ),
        "t_tag_to_cube": (0.00000000, 0.00000000, -0.03125000),
    },
    # Calibrated top face.
    0: {
        "R_tag_to_cube": (
            (1.0, 0.0, 0.0),
            (0.0, 0.0, -1.0),
            (0.0, 1.0, 0.0),
        ),
        "t_tag_to_cube": (0.00000000, 0.00000000, -0.03125000),
    },
    # Calibrated bottom face.
    4: {
        "R_tag_to_cube": (
            (1.0, 0.0, 0.0),
            (0.0, 0.0, 1.0),
            (0.0, -1.0, 0.0),
        ),
        "t_tag_to_cube": (0.00000000, 0.00000000, -0.03125000),
    },
}
# END GENERATED TAG_OFFSETS
# Approximate 640x480 intrinsics. Replace with values calibrated for the
# selected camera; distortion coefficients are ordered as k1, k2, p1, p2, k3.
camera_matrix = np.array(
    [
        [600.0, 0.0, FRAME_W / 2],
        [0.0, 600.0, FRAME_H / 2],
        [0.0, 0.0, 1.0],
    ],
    dtype=np.float64,
)
dist_coeffs = np.zeros((5, 1), dtype=np.float64)

WS_HOST = "127.0.0.1"
WS_PORT = 8765
MIN_DETECTION_AREA_PX = 80.0
DETECTOR_THREADS = 2
