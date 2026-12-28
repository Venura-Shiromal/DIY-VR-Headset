# AprilTag Driver

Local, on-demand AprilTag camera driver. OpenCV, NumPy, and `pupil-apriltags` are isolated in this folder; the Three.js visualizer does not import or access them.

## Windows setup and run

From `apriltag-driver` in a VS Code terminal:

```powershell
py -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install -r requirements.txt
python driver.py
```

Add `--preview` to show the OpenCV detection window; press `q` in that window to stop tracking. The server itself starts without opening the webcam. It opens camera index 0 only after a connected client sends `{"cmd":"start"}`. Use `--host` and `--port` to override the default `127.0.0.1:8765`.

The intrinsics in `config.py` are approximate defaults for a 640x480 camera. Replace `camera_matrix` and `dist_coeffs` with a calibration for the actual camera. The five `TAG_OFFSETS` assume tag IDs 0–4 are mounted at cube-face centers, with each tag's local +Z normal pointing outward; each tag is 0.045 m and the center is 0.03125 m inward on its local Z axis. Detection quadrilaterals below 80 px² are discarded.

## WebSocket contract

The server accepts one visualizer client at a time:

- Client control: `{"cmd":"start"}` opens and starts the camera worker. `{"cmd":"stop"}` stops it, waits for `VideoCapture.release()`, and then reports idle.
- Server start: `{"type":"status","tracking":true}` is sent only after camera open succeeds.
- Server pose: `{"type":"pose","tracking":true,"x":0.0,"y":0.0,"z":0.5,"tags":[0,2],"count":2,"ts":1730000000.0}`. `x`, `y`, and `z` are cube-center camera coordinates in meters (OpenCV camera axes: +X right, +Y down, +Z forward). `tags` lists accepted tag IDs; `count` is the accepted detection count; `ts` is Unix time in seconds.
- Server stop: `{"type":"status","tracking":false}` is sent after the camera is released. An initialization/runtime failure also sends `tracking:false` and an `error` string.
- Client disconnect stops the worker and releases the camera. A second simultaneous client is rejected.

Frames are sent only when at least one configured tag passes area and pose checks. No-detection frames are not emitted.
