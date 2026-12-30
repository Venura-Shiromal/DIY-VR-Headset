"""Camera, tag layout, and local WebSocket server configuration."""

import numpy as np  # pyright: ignore[reportMissingImports]

TAG_SIZE_M = 0.045
HALF_CUBE_M = 0.03125
CAM_INDEX = 0
FRAME_W = 1280
FRAME_H = 720
EULER_ORDER = "ZYX"
DEGREES = True
# Output-axis adjustments; independent of calibrated per-face TAG_OFFSETS.
INVERT_ROLL: bool = True   # Pitch
INVERT_PITCH: bool = False
INVERT_YAW: bool = False

# Per-axis position inversion for UDP output to SteamVR (127.0.0.1:9009).
# Applied in driver.py right before sendto(); independent of roll/pitch/yaw.
INVERT_X: bool = True
INVERT_Y: bool = False
INVERT_Z: bool = True

# Per-axis position scale multipliers and offsets for UDP output to SteamVR.
# Units are meters (matching tag/cube pose units). Transforms are applied in
# invert -> scale -> offset order so offsets are not stretched by scale factors:
#   x = (-x if INVERT_X else x) * SCALE_X + OFFSET_X
#   y = (-y if INVERT_Y else y) * SCALE_Y + OFFSET_Y
#   z = (-z if INVERT_Z else z) * SCALE_Z + OFFSET_Z
# Default OFFSET_Y = 1.0 m (~100 cm) to lift the HMD to eye level.
OFFSET_X: float = 0.0
OFFSET_Y: float = -1.0
OFFSET_Z: float = 0.0
SCALE_X: float = 2.0
SCALE_Y: float = 4.0
SCALE_Z: float = 5.0

# One-Euro pose filter for smoothing AprilTag head-tracking output.
# Applied in driver.py after invert -> scale -> offset, just before the UDP
# sendto() to 127.0.0.1:9009.  Set POSE_FILTER_ENABLED = False to bypass.
#   POSE_FILTER_MIN_CUTOFF: lower  = stronger smoothing when still
#   POSE_FILTER_BETA:       higher = faster response on quick movements
#   POSE_FILTER_D_CUTOFF:   derivative (speed) estimator cutoff frequency
POSE_FILTER_ENABLED: bool = True
POSE_FILTER_MIN_CUTOFF: float = 1.2
POSE_FILTER_BETA: float = 0.04
POSE_FILTER_D_CUTOFF: float = 1.0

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
