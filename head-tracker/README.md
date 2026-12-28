# Head Tracker

Manual-first Three.js visualizer with an optional, isolated AprilTag position driver. The browser project is native ES modules with no build step. It contains no camera capture or AprilTag dependencies; all camera/OpenCV code lives in the sibling `../apriltag-driver/` folder.

## Run on Windows or in VS Code

1. Use Python 3.10 or newer. From the `DIY VR Headset` workspace root, start the driver in one terminal:

   ```powershell
   cd apriltag-driver
   py -m venv .venv
   .\.venv\Scripts\Activate.ps1
   python -m pip install -r requirements.txt
   python driver.py
   ```

   `python driver.py --preview` opens the optional OpenCV preview (press `q` there to stop). The server binds to `ws://127.0.0.1:8765` and does not open the camera until tracking is started from the visualizer.

2. In a second terminal from the same workspace root, serve the visualizer:

   ```powershell
   cd head-tracker
   python -m http.server 8000
   ```

   Open <http://localhost:8000>. VS Code Live Server works too. Three.js is loaded from jsDelivr, so the visualizer needs internet access on first load.

## Controls and status

- **Start AprilTag Tracking** connects to the local driver and requests camera start. **Stop Tracking** waits for the driver to stop and release the camera.
- `Idle`, `Connecting`, `Tracking`, and `Error` appear in the status badge. Manual sliders, numeric fields, reset-pose, and the transform gizmo are locked while connecting/tracking. Orbiting the preview remains available.
- **Zero Local** uses the latest camera-space position as the local origin for subsequent position updates.
- Manual mode provides roll/pitch/yaw fields and position fields plus rotate/position gizmos. **CALIBRATE (ESP32 Hook)** is intentionally disabled.

## AprilTag WebSocket contract

The browser connects to `ws://127.0.0.1:8765`. Client control messages are JSON objects:

```json
{"cmd":"start"}
{"cmd":"stop"}
```

Server messages:

```json
{"type":"status","tracking":true}
{"type":"pose","tracking":true,"x":0.0,"y":0.0,"z":0.5,"tags":[0,2],"count":2,"ts":1730000000.0}
{"type":"status","tracking":false}
{"type":"status","tracking":false,"error":"Could not open camera index 0"}
```

Pose `x`, `y`, and `z` are fused cube-center coordinates in meters in OpenCV camera space (+X right, +Y down, +Z forward). The visualizer maps them to (+X, -Y, -Z), applies the configured scale and deadband, then adds the local origin selected by **Zero Local**. Poses are emitted only when one or more configured tags pass detection-area and PnP checks; `tags` gives accepted IDs, `count` is the accepted-tag count, and `ts` is Unix time in seconds. There is one control client at a time. Stop acknowledgement arrives only after `VideoCapture.release()`; disconnect also stops the worker and releases the camera.

The driver defaults assume tag IDs 0–4 occupy the centers of five cube faces and that each tag's local +Z normal points outward. `../apriltag-driver/config.py` has the tag offsets, 4.5 cm tag size, 6.25 cm cube side, camera index/resolution, area gate, WebSocket bind settings, and approximate camera intrinsics. Calibrate the actual webcam and update its camera matrix/distortion coefficients before relying on metric accuracy.

## Future ESP32-S3 orientation layer

`src/config.js` holds the future ESP32-S3 endpoint `ws://192.168.4.1/ws`, expected `RPY: <roll>,<pitch>,<yaw>, F: 000` format, and `CALIBRATE` command hook. The intended device baseline is the MPU-6500 6-axis quaternion pipeline (X forward, Y right, Z body-frame), with no magnetometer/AK8963. `F: 000` must be ignored by a future parser. This source is not connected yet: current AprilTag frames provide translation only, so they do not drive headset orientation. Manual mode, replay, and ESP32 source hooks are kept separate from the active AprilTag driver adapter in `src/math.js`.
