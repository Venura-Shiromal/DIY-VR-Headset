"""On-demand AprilTag camera driver, local JSON WebSocket server, and SteamVR UDP bridge."""

import argparse
import asyncio
import json
import logging
import socket
import threading
import time
from typing import Any

import cv2
import numpy as np
from pupil_apriltags import Detector
from websockets.asyncio.server import ServerConnection, serve
from websockets.exceptions import ConnectionClosed

from config import (
    CAM_INDEX,
    DETECTOR_THREADS,
    DEGREES,
    EULER_ORDER,
    FRAME_H,
    FRAME_W,
    HALF_CUBE_M,
    INVERT_ROLL,
    INVERT_PITCH,
    INVERT_X,
    INVERT_Y,
    INVERT_YAW,
    INVERT_Z,
    MIN_DETECTION_AREA_PX,
    TAG_OFFSETS,
    TAG_SIZE_M,
    WS_HOST,
    WS_PORT,
    camera_matrix,
    dist_coeffs,
)

# Per-axis position scale multipliers and offsets (meters) for UDP output.
# Fall back to identity scale / zero offset if config.py predates these.
try:
    from config import OFFSET_X, OFFSET_Y, OFFSET_Z, SCALE_X, SCALE_Y, SCALE_Z
except ImportError:
    OFFSET_X = OFFSET_Y = OFFSET_Z = 0.0
    SCALE_X = SCALE_Y = SCALE_Z = 1.0

# One-Euro pose filter settings.  Fall back to sensible defaults if config.py
# predates these variables; PoseFilter is optional so the driver still works
# if pose_filter.py is missing.
try:
    from config import (
        POSE_FILTER_BETA,
        POSE_FILTER_D_CUTOFF,
        POSE_FILTER_ENABLED,
        POSE_FILTER_MIN_CUTOFF,
    )
except ImportError:
    POSE_FILTER_ENABLED = True
    POSE_FILTER_MIN_CUTOFF = 1.2
    POSE_FILTER_BETA = 0.04
    POSE_FILTER_D_CUTOFF = 1.0

try:
    from pose_filter import PoseFilter
except ImportError:  # pragma: no cover - pose_filter.py should always be present
    PoseFilter = None  # type: ignore[assignment]
from pose_math import (
    average_rotation_matrices,
    apply_rpy_signs,
    compose_cube_pose,
    rotation_matrix_to_rpy,
    solve_tag_pose,
)

LOGGER = logging.getLogger("apriltag-driver")
UDP_HOST = "127.0.0.1"
UDP_PORT = 9009

OBJECT_CORNERS = np.array(
    [
        [-TAG_SIZE_M / 2, TAG_SIZE_M / 2, 0.0],
        [TAG_SIZE_M / 2, TAG_SIZE_M / 2, 0.0],
        [TAG_SIZE_M / 2, -TAG_SIZE_M / 2, 0.0],
        [-TAG_SIZE_M / 2, -TAG_SIZE_M / 2, 0.0],
    ],
    dtype=np.float64,
)


def detection_area(corners: np.ndarray) -> float:
    """Return contour area in pixels for a detected quadrilateral."""
    contour = np.asarray(corners, dtype=np.float32).reshape((-1, 1, 2))
    return float(cv2.contourArea(contour))


def estimate_cube_pose(
    detections: list[Any],
    invert_pitch: bool = INVERT_PITCH,
    invert_yaw: bool = INVERT_YAW,
    invert_roll: bool = INVERT_ROLL,
) -> dict[str, Any] | None:
    """Fuse whichever calibrated face-tag poses are valid in this frame."""
    centers: list[np.ndarray] = []
    rotations: list[np.ndarray] = []
    weights: list[float] = []
    tag_ids: list[int] = []

    for detection in detections:
        tag_id = int(detection.tag_id)
        if tag_id not in TAG_OFFSETS:
            continue

        corners = np.asarray(detection.corners, dtype=np.float64)
        if corners.shape != (4, 2) or not np.all(np.isfinite(corners)):
            continue
        area = detection_area(corners)
        if area < MIN_DETECTION_AREA_PX:
            continue

        solved_pose = solve_tag_pose(
            OBJECT_CORNERS,
            corners,
            camera_matrix,
            dist_coeffs,
        )
        if solved_pose is None:
            continue

        rotation_cam_from_tag, translation_vector, _ = solved_pose
        tag_extrinsic = TAG_OFFSETS[tag_id]
        rotation_tag_to_cube = np.asarray(
            tag_extrinsic["R_tag_to_cube"],
            dtype=np.float64,
        )
        translation_tag_to_cube = np.asarray(
            tag_extrinsic["t_tag_to_cube"],
            dtype=np.float64,
        ).reshape(3, 1)
        center, rotation_cam_from_cube = compose_cube_pose(
            rotation_cam_from_tag,
            translation_vector,
            rotation_tag_to_cube,
            translation_tag_to_cube,
        )
        if (
            not np.all(np.isfinite(center))
            or not np.all(np.isfinite(rotation_cam_from_cube))
        ):
            continue

        centers.append(center)
        rotations.append(rotation_cam_from_cube)
        weights.append(area)
        tag_ids.append(tag_id)

    if not centers:
        return None

    area_weights = np.asarray(weights, dtype=np.float64)
    weighted_center = np.average(np.stack(centers), axis=0, weights=area_weights)
    fused_rotation = average_rotation_matrices(np.stack(rotations), area_weights)
    roll, pitch, yaw = rotation_matrix_to_rpy(
        fused_rotation,
        euler_order=EULER_ORDER,
        degrees=DEGREES,
    )
    rpy = apply_rpy_signs(
        {"roll": roll, "pitch": pitch, "yaw": yaw},
        invert_roll=invert_roll,
        invert_pitch=invert_pitch,
        invert_yaw=invert_yaw,
    )
    return {
        "position": weighted_center,
        "rotation": fused_rotation,
        "rpy": rpy,
        "tags": tag_ids,
    }


class CameraWorker:
    """Owns the camera and detector on one worker thread while tracking."""

    def __init__(
        self,
        loop: asyncio.AbstractEventLoop,
        messages: asyncio.Queue[str],
        preview: bool,
        invert_pitch: bool,
        invert_yaw: bool,
        invert_roll: bool,
        invert_x: bool = INVERT_X,
        invert_y: bool = INVERT_Y,
        invert_z: bool = INVERT_Z,
        offset_x: float = OFFSET_X,
        offset_y: float = OFFSET_Y,
        offset_z: float = OFFSET_Z,
        scale_x: float = SCALE_X,
        scale_y: float = SCALE_Y,
        scale_z: float = SCALE_Z,
        udp_host: str = UDP_HOST,
        udp_port: int = UDP_PORT,
    ) -> None:
        self._loop = loop
        self._messages = messages
        self._preview = preview
        self._invert_roll = invert_roll
        self._invert_pitch = invert_pitch
        self._invert_yaw = invert_yaw
        self._invert_x = invert_x
        self._invert_y = invert_y
        self._invert_z = invert_z
        self._offset_x = offset_x
        self._offset_y = offset_y
        self._offset_z = offset_z
        self._scale_x = scale_x
        self._scale_y = scale_y
        self._scale_z = scale_z
        self._udp_target = (udp_host, udp_port)
        self._pose_filter = (
            PoseFilter(
                enabled=POSE_FILTER_ENABLED,
                min_cutoff=POSE_FILTER_MIN_CUTOFF,
                beta=POSE_FILTER_BETA,
                d_cutoff=POSE_FILTER_D_CUTOFF,
            )
            if PoseFilter is not None
            else None
        )
        self._stop_event = threading.Event()
        self._thread = threading.Thread(target=self._run, name="apriltag-camera", daemon=True)

    def start(self) -> None:
        self._thread.start()

    def stop(self) -> None:
        self._stop_event.set()

    def join(self) -> None:
        self._thread.join()

    def _publish(self, message: dict[str, Any]) -> None:
        encoded = json.dumps(message, separators=(",", ":"), allow_nan=False)

        def enqueue() -> None:
            if message.get("type") == "pose" and self._stop_event.is_set():
                return
            if self._messages.full():
                try:
                    self._messages.get_nowait()
                except asyncio.QueueEmpty:
                    pass
            self._messages.put_nowait(encoded)

        self._loop.call_soon_threadsafe(enqueue)

    def _run(self) -> None:
        capture: cv2.VideoCapture | None = None
        udp_sock: socket.socket | None = None
        preview_window = "AprilTag Driver Preview"
        error: str | None = None
        opened = False

        try:
            udp_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            capture = cv2.VideoCapture(CAM_INDEX)
            capture.set(cv2.CAP_PROP_FRAME_WIDTH, FRAME_W)
            capture.set(cv2.CAP_PROP_FRAME_HEIGHT, FRAME_H)
            if not capture.isOpened():
                raise RuntimeError(f"Could not open camera index {CAM_INDEX}")

            detector = Detector(
                families="tag36h11",
                nthreads=DETECTOR_THREADS,
                quad_decimate=1.5,
                refine_edges=True,
            )
            opened = True
            self._publish({"type": "status", "tracking": True})

            # Clear filter state at the start of a tracking session so the
            # One-Euro filters do not carry over stale derivatives/offsets.
            if self._pose_filter is not None:
                self._pose_filter.reset()

            while not self._stop_event.is_set():
                ok, frame = capture.read()
                if not ok or frame is None:
                    raise RuntimeError("Camera stopped returning frames")

                grayscale = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
                detections = detector.detect(grayscale, estimate_tag_pose=False)
                estimate = estimate_cube_pose(
                    detections,
                    invert_roll=self._invert_roll,
                    invert_pitch=self._invert_pitch,
                    invert_yaw=self._invert_yaw,
                )

                if estimate is not None:
                    center = estimate["position"]
                    rpy = estimate["rpy"]
                    x = float(center[0])
                    y = float(center[1])
                    z = float(center[2])
                    # Apply transforms in invert -> scale -> offset order so that
                    # offsets are not stretched by scale factors.
                    if self._invert_x:
                        x = -x
                    if self._invert_y:
                        y = -y
                    if self._invert_z:
                        z = -z
                    x = x * self._scale_x + self._offset_x
                    y = y * self._scale_y + self._offset_y
                    z = z * self._scale_z + self._offset_z
                    # Apply the One-Euro pose filter after invert -> scale ->
                    # offset, immediately before packing/sending the UDP packet.
                    if self._pose_filter is not None:
                        x, y, z, f_roll, f_pitch, f_yaw = self._pose_filter.apply(
                            x,
                            y,
                            z,
                            roll=float(rpy["roll"]),
                            pitch=float(rpy["pitch"]),
                            yaw=float(rpy["yaw"]),
                        )
                    else:
                        f_roll, f_pitch, f_yaw = (
                            float(rpy["roll"]),
                            float(rpy["pitch"]),
                            float(rpy["yaw"]),
                        )
                    payload = (
                        f"{f_roll:.3f},"
                        f"{f_pitch:.3f},"
                        f"{f_yaw:.3f},"
                        f"{x:.4f},"
                        f"{y:.4f},"
                        f"{z:.4f}"
                    ).encode("ascii")
                    udp_sock.sendto(payload, self._udp_target)

                    self._publish(
                        {
                            "type": "pose",
                            "tracking": True,
                            "x": float(center[0]),
                            "y": float(center[1]),
                            "z": float(center[2]),
                            "rpy": rpy,
                            "tags": estimate["tags"],
                            "count": len(estimate["tags"]),
                            "ts": time.time(),
                        }
                    )

                if self._preview:
                    preview = frame.copy()
                    for detection in detections:
                        corners = np.asarray(detection.corners, dtype=np.int32)
                        cv2.polylines(preview, [corners], True, (60, 220, 100), 2)
                        corner = tuple(corners[0])
                        cv2.putText(
                            preview,
                            str(int(detection.tag_id)),
                            corner,
                            cv2.FONT_HERSHEY_SIMPLEX,
                            0.6,
                            (60, 220, 100),
                            2,
                        )
                    if estimate is not None:
                        cube_rotation_vector, _ = cv2.Rodrigues(estimate["rotation"])
                        cv2.drawFrameAxes(
                            preview,
                            camera_matrix,
                            dist_coeffs,
                            cube_rotation_vector,
                            estimate["position"].reshape(3, 1),
                            HALF_CUBE_M,
                        )
                    cv2.imshow(preview_window, preview)
                    if cv2.waitKey(1) & 0xFF == ord("q"):
                        self._stop_event.set()
        except Exception as exc:
            LOGGER.exception("Camera tracking failed")
            error = str(exc)
        finally:
            # Clear filter state when tracking stops so the next session starts
            # from a clean slate.
            if self._pose_filter is not None:
                self._pose_filter.reset()
            if capture is not None:
                capture.release()
            if udp_sock is not None:
                udp_sock.close()
            if self._preview:
                cv2.destroyAllWindows()
            status: dict[str, Any] = {"type": "status", "tracking": False}
            if error:
                status["error"] = error
            elif not opened and not self._stop_event.is_set():
                status["error"] = "Camera did not start"
            self._publish(status)


class DriverSession:
    """State transitions and outgoing messages for the sole control client."""

    def __init__(
        self,
        preview: bool,
        invert_pitch: bool = INVERT_PITCH,
        invert_yaw: bool = INVERT_YAW,
        invert_roll: bool = INVERT_ROLL,
        invert_x: bool = INVERT_X,
        invert_y: bool = INVERT_Y,
        invert_z: bool = INVERT_Z,
        offset_x: float = OFFSET_X,
        offset_y: float = OFFSET_Y,
        offset_z: float = OFFSET_Z,
        scale_x: float = SCALE_X,
        scale_y: float = SCALE_Y,
        scale_z: float = SCALE_Z,
        udp_host: str = UDP_HOST,
        udp_port: int = UDP_PORT,
    ) -> None:
        self.messages: asyncio.Queue[str] = asyncio.Queue(maxsize=32)
        self.preview = preview
        self.invert_roll = invert_roll
        self.invert_pitch = invert_pitch
        self.invert_yaw = invert_yaw
        self.invert_x = invert_x
        self.invert_y = invert_y
        self.invert_z = invert_z
        self.offset_x = offset_x
        self.offset_y = offset_y
        self.offset_z = offset_z
        self.scale_x = scale_x
        self.scale_y = scale_y
        self.scale_z = scale_z
        self.udp_host = udp_host
        self.udp_port = udp_port
        self.worker: CameraWorker | None = None
        self._transition_lock = asyncio.Lock()

    async def start(self, loop: asyncio.AbstractEventLoop) -> None:
        async with self._transition_lock:
            if self.worker is not None:
                return
            self._discard_pending_messages()
            self.worker = CameraWorker(
                loop,
                self.messages,
                self.preview,
                self.invert_pitch,
                self.invert_yaw,
                self.invert_roll,
                self.invert_x,
                self.invert_y,
                self.invert_z,
                self.offset_x,
                self.offset_y,
                self.offset_z,
                self.scale_x,
                self.scale_y,
                self.scale_z,
                udp_host=self.udp_host,
                udp_port=self.udp_port,
            )
            self.worker.start()

    async def stop(self) -> None:
        async with self._transition_lock:
            worker = self.worker
            if worker is None:
                self._enqueue_status({"type": "status", "tracking": False})
                return
            worker.stop()
            await asyncio.to_thread(worker.join)
            self.worker = None
            self._discard_pending_messages()
            self._enqueue_status({"type": "status", "tracking": False})

    def _discard_pending_messages(self) -> None:
        while not self.messages.empty():
            try:
                self.messages.get_nowait()
            except asyncio.QueueEmpty:
                break

    def _enqueue_status(self, message: dict[str, Any]) -> None:
        if self.messages.full():
            self._discard_pending_messages()
        self.messages.put_nowait(json.dumps(message, separators=(",", ":")))


async def send_messages(websocket: ServerConnection, session: DriverSession) -> None:
    while True:
        message = await session.messages.get()
        await websocket.send(message)


async def handle_client(
    websocket: ServerConnection,
    session: DriverSession,
    client_lock: asyncio.Lock,
) -> None:
    if client_lock.locked():
        await websocket.close(code=1013, reason="Another driver client is connected")
        return

    async with client_lock:
        session._enqueue_status({"type": "status", "tracking": False})
        writer = asyncio.create_task(send_messages(websocket, session))
        try:
            async for raw_message in websocket:
                try:
                    command = json.loads(raw_message)
                except json.JSONDecodeError:
                    await websocket.send(
                        json.dumps(
                            {"type": "error", "message": "Control message must be valid JSON"}
                        )
                    )
                    continue

                if not isinstance(command, dict):
                    await websocket.send(
                        json.dumps({"type": "error", "message": "Control message must be an object"})
                    )
                    continue

                if command.get("cmd") == "start":
                    await session.start(asyncio.get_running_loop())
                elif command.get("cmd") == "stop":
                    await session.stop()
                else:
                    await websocket.send(
                        json.dumps(
                            {"type": "error", "message": "Supported commands are start and stop"}
                        )
                    )
        except ConnectionClosed:
            LOGGER.info("Driver client disconnected")
        finally:
            writer.cancel()
            await asyncio.gather(writer, return_exceptions=True)
            await session.stop()
            session._discard_pending_messages()


async def run_server(
    preview: bool,
    host: str,
    port: int,
    udp_host: str = UDP_HOST,
    udp_port: int = UDP_PORT,
    invert_pitch: bool = INVERT_PITCH,
    invert_yaw: bool = INVERT_YAW,
    invert_roll: bool = INVERT_ROLL,
    invert_x: bool = INVERT_X,
    invert_y: bool = INVERT_Y,
    invert_z: bool = INVERT_Z,
    offset_x: float = OFFSET_X,
    offset_y: float = OFFSET_Y,
    offset_z: float = OFFSET_Z,
    scale_x: float = SCALE_X,
    scale_y: float = SCALE_Y,
    scale_z: float = SCALE_Z,
) -> None:
    session = DriverSession(
        preview,
        invert_pitch=invert_pitch,
        invert_yaw=invert_yaw,
        invert_roll=invert_roll,
        invert_x=invert_x,
        invert_y=invert_y,
        invert_z=invert_z,
        offset_x=offset_x,
        offset_y=offset_y,
        offset_z=offset_z,
        scale_x=scale_x,
        scale_y=scale_y,
        scale_z=scale_z,
        udp_host=udp_host,
        udp_port=udp_port,
    )
    client_lock = asyncio.Lock()

    async def connected(websocket: ServerConnection) -> None:
        await handle_client(websocket, session, client_lock)

    async with serve(
        connected,
        host,
        port,
        max_size=1024,
        ping_interval=20,
        ping_timeout=20,
    ):
        LOGGER.info(
            "AprilTag driver listening at ws://%s:%d and forwarding UDP to %s:%d",
            host,
            port,
            udp_host,
            udp_port,
        )
        await asyncio.Future()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--preview", action="store_true", help="show the OpenCV debug preview")
    parser.add_argument("--host", default=WS_HOST, help="WebSocket bind host")
    parser.add_argument("--port", type=int, default=WS_PORT, help="WebSocket bind port")
    parser.add_argument("--udp-host", default=UDP_HOST, help="SteamVR tracker UDP host")
    parser.add_argument("--udp-port", type=int, default=UDP_PORT, help="SteamVR tracker UDP port")
    roll_group = parser.add_mutually_exclusive_group()
    roll_group.add_argument(
        "--invert-roll",
        dest="invert_roll",
        action="store_true",
        help="invert output roll (default from config.py)",
    )
    roll_group.add_argument(
        "--no-invert-roll",
        dest="invert_roll",
        action="store_false",
        help="preserve output roll (override config.py)",
    )
    parser.set_defaults(invert_roll=INVERT_ROLL)
    pitch_group = parser.add_mutually_exclusive_group()
    pitch_group.add_argument(
        "--invert-pitch",
        dest="invert_pitch",
        action="store_true",
        help="invert output pitch (default from config.py)",
    )
    pitch_group.add_argument(
        "--no-invert-pitch",
        dest="invert_pitch",
        action="store_false",
        help="preserve output pitch (override config.py)",
    )
    parser.set_defaults(invert_pitch=INVERT_PITCH)
    yaw_group = parser.add_mutually_exclusive_group()
    yaw_group.add_argument(
        "--invert-yaw",
        dest="invert_yaw",
        action="store_true",
        help="invert output yaw (default from config.py)",
    )
    yaw_group.add_argument(
        "--no-invert-yaw",
        dest="invert_yaw",
        action="store_false",
        help="preserve output yaw (override config.py)",
    )
    parser.set_defaults(invert_yaw=INVERT_YAW)
    x_group = parser.add_mutually_exclusive_group()
    x_group.add_argument(
        "--invert-x",
        dest="invert_x",
        action="store_true",
        help="invert output X (default from config.py)",
    )
    x_group.add_argument(
        "--no-invert-x",
        dest="invert_x",
        action="store_false",
        help="preserve output X (override config.py)",
    )
    parser.set_defaults(invert_x=INVERT_X)
    y_group = parser.add_mutually_exclusive_group()
    y_group.add_argument(
        "--invert-y",
        dest="invert_y",
        action="store_true",
        help="invert output Y (default from config.py)",
    )
    y_group.add_argument(
        "--no-invert-y",
        dest="invert_y",
        action="store_false",
        help="preserve output Y (override config.py)",
    )
    parser.set_defaults(invert_y=INVERT_Y)
    z_group = parser.add_mutually_exclusive_group()
    z_group.add_argument(
        "--invert-z",
        dest="invert_z",
        action="store_true",
        help="invert output Z (default from config.py)",
    )
    z_group.add_argument(
        "--no-invert-z",
        dest="invert_z",
        action="store_false",
        help="preserve output Z (override config.py)",
    )
    parser.set_defaults(invert_z=INVERT_Z)
    offset_x_group = parser.add_argument_group("position offset (meters)")
    offset_x_group.add_argument(
        "--offset-x",
        dest="offset_x",
        type=float,
        default=OFFSET_X,
        help="X position offset in meters (default from config.py)",
    )
    offset_x_group.add_argument(
        "--offset-y",
        dest="offset_y",
        type=float,
        default=OFFSET_Y,
        help="Y position offset in meters (default from config.py)",
    )
    offset_x_group.add_argument(
        "--offset-z",
        dest="offset_z",
        type=float,
        default=OFFSET_Z,
        help="Z position offset in meters (default from config.py)",
    )
    scale_x_group = parser.add_argument_group("position scale multiplier")
    scale_x_group.add_argument(
        "--scale-x",
        dest="scale_x",
        type=float,
        default=SCALE_X,
        help="X position scale multiplier (default from config.py)",
    )
    scale_x_group.add_argument(
        "--scale-y",
        dest="scale_y",
        type=float,
        default=SCALE_Y,
        help="Y position scale multiplier (default from config.py)",
    )
    scale_x_group.add_argument(
        "--scale-z",
        dest="scale_z",
        type=float,
        default=SCALE_Z,
        help="Z position scale multiplier (default from config.py)",
    )
    args = parser.parse_args()

    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    if not 1 <= args.port <= 65535:
        parser.error("--port must be between 1 and 65535")
    if not 1 <= args.udp_port <= 65535:
        parser.error("--udp-port must be between 1 and 65535")
    LOGGER.info(
        "Pose rotation convention: EULER_ORDER=%s; R=Rz(yaw) @ Ry(pitch) @ Rx(roll); "
        "roll about +X, pitch about +Y, yaw about +Z; RPY signs are applied independently; "
        "INVERT_ROLL=%s, INVERT_PITCH=%s, INVERT_YAW=%s; "
        "INVERT_X=%s, INVERT_Y=%s, INVERT_Z=%s; "
        "OFFSET_X=%s, OFFSET_Y=%s, OFFSET_Z=%s; "
        "SCALE_X=%s, SCALE_Y=%s, SCALE_Z=%s",
        EULER_ORDER,
        args.invert_roll,
        args.invert_pitch,
        args.invert_yaw,
        args.invert_x,
        args.invert_y,
        args.invert_z,
        args.offset_x,
        args.offset_y,
        args.offset_z,
        args.scale_x,
        args.scale_y,
        args.scale_z,
    )
    try:
        asyncio.run(
            run_server(
                args.preview,
                args.host,
                args.port,
                args.udp_host,
                args.udp_port,
                args.invert_pitch,
                args.invert_yaw,
                args.invert_roll,
                args.invert_x,
                args.invert_y,
                args.invert_z,
                args.offset_x,
                args.offset_y,
                args.offset_z,
                args.scale_x,
                args.scale_y,
                args.scale_z,
            )
        )
    except KeyboardInterrupt:
        LOGGER.info("AprilTag driver stopped")


if __name__ == "__main__":
    main()