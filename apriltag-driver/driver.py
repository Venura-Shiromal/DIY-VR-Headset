"""On-demand AprilTag camera driver and local JSON WebSocket server."""

import argparse
import asyncio
import json
import logging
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
    INVERT_YAW,
    MIN_DETECTION_AREA_PX,
    TAG_OFFSETS,
    TAG_SIZE_M,
    WS_HOST,
    WS_PORT,
    camera_matrix,
    dist_coeffs,
)
from pose_math import (
    apply_rpy_axis_inversions,
    average_quaternions,
    compose_cube_pose,
    matrix_to_quaternion,
    quaternion_to_matrix,
    rotation_matrix_to_rpy,
    solve_tag_pose,
)

LOGGER = logging.getLogger("apriltag-driver")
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
    quaternions: list[np.ndarray] = []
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
        # t_tag_to_cube is the center's vector from the tag origin in tag coordinates.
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
        quaternions.append(matrix_to_quaternion(rotation_cam_from_cube))
        weights.append(area)
        tag_ids.append(tag_id)

    if not centers:
        return None

    area_weights = np.asarray(weights, dtype=np.float64)
    weighted_center = np.average(np.stack(centers), axis=0, weights=area_weights)
    weighted_quaternion = average_quaternions(np.stack(quaternions), area_weights)
    fused_rotation = quaternion_to_matrix(weighted_quaternion)
    if invert_roll or invert_pitch or invert_yaw:
        fused_rotation = apply_rpy_axis_inversions(
            fused_rotation,
            invert_roll=invert_roll,
            invert_pitch=invert_pitch,
            invert_yaw=invert_yaw,
            euler_order=EULER_ORDER,
            degrees=DEGREES,
        )
        weighted_quaternion = matrix_to_quaternion(fused_rotation)
    roll, pitch, yaw = rotation_matrix_to_rpy(
        fused_rotation,
        euler_order=EULER_ORDER,
        degrees=DEGREES,
    )
    return {
        "position": weighted_center,
        "rotation": fused_rotation,
        "quat": weighted_quaternion,
        "rpy": {"roll": roll, "pitch": pitch, "yaw": yaw},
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
    ) -> None:
        self._loop = loop
        self._messages = messages
        self._preview = preview
        self._invert_roll = invert_roll
        self._invert_pitch = invert_pitch
        self._invert_yaw = invert_yaw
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
        preview_window = "AprilTag Driver Preview"
        error: str | None = None
        opened = False

        try:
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
                    self._publish(
                        {
                            "type": "pose",
                            "tracking": True,
                            "x": float(center[0]),
                            "y": float(center[1]),
                            "z": float(center[2]),
                            "quat": [float(value) for value in estimate["quat"]],
                            "rpy": estimate["rpy"],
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
            if capture is not None:
                capture.release()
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
    ) -> None:
        self.messages: asyncio.Queue[str] = asyncio.Queue(maxsize=32)
        self.preview = preview
        self.invert_roll = invert_roll
        self.invert_pitch = invert_pitch
        self.invert_yaw = invert_yaw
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
    invert_pitch: bool = INVERT_PITCH,
    invert_yaw: bool = INVERT_YAW,
    invert_roll: bool = INVERT_ROLL,
) -> None:
    session = DriverSession(
        preview,
        invert_pitch=invert_pitch,
        invert_yaw=invert_yaw,
        invert_roll=invert_roll,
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
        LOGGER.info("AprilTag driver listening at ws://%s:%d", host, port)
        await asyncio.Future()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--preview", action="store_true", help="show the OpenCV debug preview")
    parser.add_argument("--host", default=WS_HOST, help="WebSocket bind host")
    parser.add_argument("--port", type=int, default=WS_PORT, help="WebSocket bind port")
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
    args = parser.parse_args()

    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    if not 1 <= args.port <= 65535:
        parser.error("--port must be between 1 and 65535")
    LOGGER.info(
        "Pose rotation convention: EULER_ORDER=%s; R=Rz(yaw) @ Ry(pitch) @ Rx(roll); "
        "roll about +X, pitch about +Y, yaw about +Z; quat=[w,x,y,z] from the same R; "
        "INVERT_ROLL=%s, INVERT_PITCH=%s, INVERT_YAW=%s",
        EULER_ORDER,
        args.invert_roll,
        args.invert_pitch,
        args.invert_yaw,
    )
    try:
        asyncio.run(
            run_server(
                args.preview,
                args.host,
                args.port,
                args.invert_pitch,
                args.invert_yaw,
                args.invert_roll,
            )
        )
    except KeyboardInterrupt:
        LOGGER.info("AprilTag driver stopped")


if __name__ == "__main__":
    main()
