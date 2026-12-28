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
    FRAME_H,
    FRAME_W,
    MIN_DETECTION_AREA_PX,
    TAG_OFFSETS,
    TAG_SIZE_M,
    WS_HOST,
    WS_PORT,
    camera_matrix,
    dist_coeffs,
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


def estimate_cube_center(detections: list[Any]) -> tuple[np.ndarray, list[int]] | None:
    """Estimate the cube center from area-weighted, valid tag poses."""
    centers: list[np.ndarray] = []
    weights: list[float] = []
    tag_ids: list[int] = []

    for detection in detections:
        tag_id = int(detection.tag_id)
        if tag_id not in TAG_OFFSETS:
            continue

        corners = np.asarray(detection.corners, dtype=np.float64)
        area = detection_area(corners)
        if area < MIN_DETECTION_AREA_PX:
            continue

        solved, rotation_vector, translation_vector = cv2.solvePnP(
            OBJECT_CORNERS,
            corners,
            camera_matrix,
            dist_coeffs,
            flags=cv2.SOLVEPNP_IPPE_SQUARE,
        )
        if not solved:
            continue

        rotation_matrix, _ = cv2.Rodrigues(rotation_vector)
        tag_to_center = np.asarray(TAG_OFFSETS[tag_id], dtype=np.float64).reshape(3, 1)
        center = rotation_matrix @ tag_to_center + translation_vector.reshape(3, 1)
        if not np.all(np.isfinite(center)):
            continue

        centers.append(center.reshape(3))
        weights.append(area)
        tag_ids.append(tag_id)

    if not centers:
        return None

    weighted_center = np.average(np.stack(centers), axis=0, weights=np.asarray(weights))
    return weighted_center, tag_ids


class CameraWorker:
    """Owns the camera and detector on one worker thread while tracking."""

    def __init__(
        self,
        loop: asyncio.AbstractEventLoop,
        messages: asyncio.Queue[str],
        preview: bool,
    ) -> None:
        self._loop = loop
        self._messages = messages
        self._preview = preview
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
                estimate = estimate_cube_center(detections)

                if estimate is not None:
                    center, tag_ids = estimate
                    self._publish(
                        {
                            "type": "pose",
                            "tracking": True,
                            "x": float(center[0]),
                            "y": float(center[1]),
                            "z": float(center[2]),
                            "tags": tag_ids,
                            "count": len(tag_ids),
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

    def __init__(self, preview: bool) -> None:
        self.messages: asyncio.Queue[str] = asyncio.Queue(maxsize=32)
        self.preview = preview
        self.worker: CameraWorker | None = None
        self._transition_lock = asyncio.Lock()

    async def start(self, loop: asyncio.AbstractEventLoop) -> None:
        async with self._transition_lock:
            if self.worker is not None:
                return
            self._discard_pending_messages()
            self.worker = CameraWorker(loop, self.messages, self.preview)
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


async def run_server(preview: bool, host: str, port: int) -> None:
    session = DriverSession(preview)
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
    args = parser.parse_args()

    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    if not 1 <= args.port <= 65535:
        parser.error("--port must be between 1 and 65535")
    try:
        asyncio.run(run_server(args.preview, args.host, args.port))
    except KeyboardInterrupt:
        LOGGER.info("AprilTag driver stopped")


if __name__ == "__main__":
    main()
