# Head Tracker

Manual-first Three.js visualizer with an optional, isolated AprilTag pose driver. The browser project is native ES modules with no build step. It contains no camera capture or AprilTag dependencies; all camera/OpenCV code lives in the sibling `../apriltag-driver/` folder.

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
- Manual mode provides roll/pitch/yaw fields and position fields plus rotate/position gizmos. The **Driver Rotation** toggle controls whether AprilTag rotation is applied; the live readouts show the mapped driver position, received rotation, and whether the scene is applying or ignoring it. **CALIBRATE (ESP32 Hook)** is intentionally disabled.

## AprilTag WebSocket contract

The browser connects to `ws://127.0.0.1:8765`. Client control messages are JSON objects:

```json
{"cmd":"start"}
{"cmd":"stop"}
```

Server messages:

```json
{"type":"status","tracking":true}
{"type":"pose","tracking":true,"x":0.0,"y":0.0,"z":0.5,"quat":[1.0,0.0,0.0,0.0],"rpy":{"roll":0.0,"pitch":0.0,"yaw":0.0},"tags":[0,2],"count":2,"ts":1730000000.0}
{"type":"status","tracking":false}
{"type":"status","tracking":false,"error":"Could not open camera index 0"}
```

Pose `x`, `y`, and `z` are fused cube-center coordinates in meters in OpenCV camera space (+X right, +Y down, +Z forward). The visualizer maps them to (+X, -Y, -Z), applies the configured scale and deadband, then adds the local origin selected by **Zero Local**. The driver emits `quat` as normalized `[w,x,y,z]` (`wxyz`) camera-from-cube rotation and `rpy` as the corresponding `ZYX` Euler representation in degrees. `src/config.js` declares `wxyz` as the expected wire order (the parser can also be configured for `xyzw`) and normalizes quaternions before use. The visualizer prefers a valid quaternion and falls back to finite RPY only when the quaternion is missing or invalid. Both forms use the same configured camera-to-scene coordinate conversion: the 180° X-axis basis quaternion `[w,x,y,z] = [0,1,0,0]`, equivalent to flipping camera Y and Z. The driver owns independent pitch/yaw inversions (`INVERT_PITCH` and `INVERT_YAW` in `apriltag-driver/config.py`) and reflects them consistently in quaternion and RPY; the visualizer adds no yaw or pitch sign correction. Rotation is applied by default and can be disabled or re-enabled live with **Driver Rotation**. Poses are emitted only when one or more configured tags pass detection-area and PnP checks; `tags` gives accepted IDs, `count` is the accepted detection count, and `ts` is Unix time in seconds. There is one control client at a time. Stop acknowledgement arrives only after `VideoCapture.release()`; disconnect also stops the worker and releases the camera.

The driver defaults assume tag IDs 0–4 occupy the centers of five cube faces and that each tag's local +Z normal points outward. `../apriltag-driver/config.py` defines each face's `R_tag_to_cube` and `t_tag_to_cube`: `R_tag_to_cube` maps vectors expressed in the tag frame into the cube frame, and `t_tag_to_cube` is the tag origin position expressed in cube coordinates. The driver composes `R_cam_from_cube = R_cam_from_tag @ R_tag_to_cube`; match each printed ID and in-plane tag orientation to those configured face transforms to avoid 90°/180° flips. `config.py` also has the tag size, cube side, camera index/resolution, area gate, WebSocket bind settings, and approximate camera intrinsics. Calibrate the actual webcam and update its camera matrix/distortion coefficients before relying on metric accuracy.

## Future ESP32-S3 orientation layer

`src/config.js` holds the future ESP32-S3 endpoint `ws://192.168.4.1/ws`, expected `RPY: <roll>,<pitch>,<yaw>, F: 000` format, and `CALIBRATE` command hook. The intended device baseline is the MPU-6500 6-axis quaternion pipeline (X forward, Y right, Z body-frame), with no magnetometer/AK8963. `F: 000` must be ignored by a future parser. The ESP32 source is not connected yet; its hook remains separate from the active AprilTag driver adapter in `src/math.js`.
