"""Forward AprilTag driver poses to opentrack over localhost UDP."""

import asyncio
import json
import logging
import math
import socket
import struct
import time
from typing import Any

from websockets.asyncio.client import connect
from websockets.exceptions import WebSocketException

LOGGER = logging.getLogger("opentrack-bridge")
WEBSOCKET_URL = "ws://127.0.0.1:8765"
UDP_ADDRESS = ("127.0.0.1", 4242)
ANGLE_MAPPING = ("pitch", "roll", "yaw")
STATUS_INTERVAL_SECONDS = 5.0
RECONNECT_MAX_SECONDS = 5.0


def _number(value: Any) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    result = float(value)
    return result if math.isfinite(result) else None


def pose_packet(message: Any) -> bytes | None:
    """Convert a valid driver pose into opentrack's six-double UDP payload."""
    if (
        not isinstance(message, dict)
        or message.get("type") != "pose"
        or message.get("tracking") is not True
    ):
        return None

    rpy = message.get("rpy")
    if not isinstance(rpy, dict):
        return None

    values = [_number(message.get(axis)) for axis in ("x", "y", "z")]
    angles = {
        axis: _number(rpy.get(axis))
        for axis in ("yaw", "pitch", "roll")
    }
    if any(value is None for value in values + list(angles.values())):
        return None

    x_m, y_m, z_m = values
    out_yaw, out_pitch, out_roll = (angles[axis] for axis in ANGLE_MAPPING)
    x, y, z = x_m * 100.0, y_m * 100.0, z_m * 100.0
    return struct.pack("<6d", x, y, z, out_yaw, out_pitch, out_roll)


class OpenTrackBridge:
    def __init__(self) -> None:
        self.websocket_connected = False
        self.packets_sent = 0
        self.last_packet_at: float | None = None
        self.last_error = "not connected"

    async def run(self) -> None:
        reporter = asyncio.create_task(self._report_status())
        try:
            await self._forward_poses()
        finally:
            reporter.cancel()
            await asyncio.gather(reporter, return_exceptions=True)

    async def _forward_poses(self) -> None:
        reconnect_delay = 0.5
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as udp_socket:
            while True:
                try:
                    async with connect(
                        WEBSOCKET_URL,
                        open_timeout=5,
                        ping_interval=20,
                        ping_timeout=20,
                        max_size=1024,
                    ) as websocket:
                        self.websocket_connected = True
                        self.last_error = ""
                        reconnect_delay = 0.5
                        await websocket.send(json.dumps({"cmd": "start"}))
                        async for raw_message in websocket:
                            try:
                                message = json.loads(raw_message)
                            except json.JSONDecodeError:
                                continue
                            packet = pose_packet(message)
                            if packet is not None:
                                udp_socket.sendto(packet, UDP_ADDRESS)
                                self.packets_sent += 1
                                self.last_packet_at = time.monotonic()
                except (OSError, TimeoutError, WebSocketException) as exc:
                    self.last_error = str(exc) or type(exc).__name__
                finally:
                    self.websocket_connected = False

                await asyncio.sleep(reconnect_delay)
                reconnect_delay = min(reconnect_delay * 2, RECONNECT_MAX_SECONDS)

    async def _report_status(self) -> None:
        while True:
            await asyncio.sleep(STATUS_INTERVAL_SECONDS)
            if self.last_packet_at is None:
                packet_age = "never"
            else:
                packet_age = f"{time.monotonic() - self.last_packet_at:.1f}s ago"
            LOGGER.info(
                "Status: websocket=%s packets_sent=%d last_packet=%s%s",
                "connected" if self.websocket_connected else "disconnected",
                self.packets_sent,
                packet_age,
                f" reconnect_error={self.last_error}" if self.last_error else "",
            )


def main() -> None:
    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s %(levelname)s %(message)s",
    )
    try:
        asyncio.run(OpenTrackBridge().run())
    except KeyboardInterrupt:
        LOGGER.info("opentrack bridge stopped")


if __name__ == "__main__":
    main()
