"""Camera, tag layout, and local WebSocket server configuration."""

import numpy as np  # pyright: ignore[reportMissingImports]

TAG_SIZE_M = 0.045
HALF_CUBE_M = 0.03125
CAM_INDEX = 0
FRAME_W = 640
FRAME_H = 480

# Offset from each tag's center to the cube center, expressed in that tag's
# local frame. Tags are mounted at the centers of five cube faces.
TAG_OFFSETS = {
    0: (0.0, 0.0, -HALF_CUBE_M),
    1: (0.0, 0.0, -HALF_CUBE_M),
    2: (0.0, 0.0, -HALF_CUBE_M),
    3: (0.0, 0.0, -HALF_CUBE_M),
    4: (0.0, 0.0, -HALF_CUBE_M),
}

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
