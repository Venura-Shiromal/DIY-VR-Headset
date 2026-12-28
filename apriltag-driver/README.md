# AprilTag Driver

Local, on-demand AprilTag camera driver. OpenCV, NumPy, and `pupil-apriltags` are isolated in this folder; the Three.js visualizer does not import or access them.

## Windows setup and run

Use Python 3.10 or newer. From `apriltag-driver` in a VS Code terminal:

```powershell
py -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install -r requirements.txt
python driver.py
```

Add `--preview` to show the OpenCV detection window; press `q` in that window to stop tracking. The server itself starts without opening the webcam. It opens camera index 0 only after a connected client sends `{"cmd":"start"}`. Use `--host` and `--port` to override the default `127.0.0.1:8765`.

Run the camera-free pose math checks with:

```powershell
python sanity_check.py
```

The intrinsics in `config.py` are approximate defaults for a 640x480 camera. Replace `camera_matrix` and `dist_coeffs` with a calibration for the actual camera. Detection quadrilaterals below 80 px² are discarded.

Roll, pitch, and yaw inversion are independent output settings in `config.py`: `INVERT_ROLL = False`, `INVERT_PITCH = True`, and `INVERT_YAW = True` by default. Override any flag for one driver run with `--invert-roll` / `--no-invert-roll`, `--invert-pitch` / `--no-invert-pitch`, or `--invert-yaw` / `--no-invert-yaw`. Selected Euler flips are applied once to the fused output rotation before deriving both quaternion and RPY; each flag changes only its named Euler angle.

## Physical cube and extrinsic convention

Run the interactive calibration against the physical cube before relying on its face layout:

```powershell
python calibrate_cube.py
```

Show two or more tagged faces together and press **S** to capture their relative poses. Rotate the cube and capture overlapping face pairs until all tagged faces are connected to the front reference; press **Q** to finish. During capture, the window and console show which faces are connected and which remain isolated, using the saved face-to-ID mapping as a live preview; IDs can still be remapped after capture. If the solve finds disconnected faces, it lists candidate face/ID pairs to capture next. Map each observed numeric ID to its physical face; leave an untagged face blank. For a five-tag cube, map `front`, `right`, `left`, `top`, and `bottom`, and leave `back` blank. The front reference is required, but a connected subset (including front alone) can be saved. The largest valid detection for each ID in a frame is solved with `SOLVEPNP_IPPE_SQUARE`; an iterative planar solve is also compared by reprojection error to avoid accepting a poor IPPE planar solution. The tool snaps each measured relative rotation to the nearest member of the 24 proper cube rotations, reports its unsnapped angular error, saves only mapped faces/IDs to `cube_calibration.json`, and asks before replacing the marked `TAG_OFFSETS` block in `config.py`.

Use `python calibrate_cube.py --dry-run` (or `--check`) after calibration to compare observed and expected relative rotations for every pair of calibrated faces simultaneously visible. It opens the camera but does not write files; a front-only calibration has no pair to compare. `--no-apply` saves the JSON without changing `config.py`.

The front tag's local right-handed frame defines the cube reference basis (`R_tag_to_cube = I` for front). Thus the absolute in-plane orientation of the front sticker establishes the cube's +X/+Y axes; pair observations determine every other face relative to it, including sticker quarter-turn corrections. Keep the front sticker's +X/+Y aligned with the intended cube +X/+Y axes if those physical axes matter to downstream orientation. Each tag's local +Z must point outward. For tags centered on 6.25 cm faces, `t_tag_to_cube` is `(0, 0, -HALF_CUBE_M)` in tag coordinates.

The matrix name follows the existing driver API: `R_tag_to_cube` maps cube-frame components into tag coordinates, so `v_tag = R_tag_to_cube @ v_cube` and `R_cam_from_cube = R_cam_from_tag @ R_tag_to_cube`. For a simultaneous pair, `Q_ab = R_cam_from_tag_a.T @ R_cam_from_tag_b = R_tag_a_to_cube @ R_tag_b_to_cube.T`; this is the direction used to solve the face graph. Translation is composed as `t_cam_cube = t_cam_tag + R_cam_from_tag @ t_tag_to_cube`. All saved/configured matrices are checked for `R.T @ R = I` and `det(R) = +1`.

The face extrinsics do not include an OpenCV-camera-to-Three.js basis transform. `driver.py` serializes camera-from-cube rotation as `[w,x,y,z]` and `ZYX` degree RPY, with any configured pitch/yaw inversion already reflected consistently in both. The consumer applies only the camera-to-scene coordinate basis in `head-tracker/src/config.js` (`basisQuaternionWxyz`) through `head-tracker/src/math.js` (`mapDriverRotation`); it does not apply additional yaw or pitch sign corrections. Do not bake that basis conversion into `TAG_OFFSETS`.

The current five-face calibration maps ID 1 to front, 2 to right, 3 to left, 0 to top, and 4 to bottom. The back face is untagged and omitted from both `TAG_OFFSETS` and `cube_calibration.json`. The supplied capture report measured 3.20° mean / 4.15° maximum snap error and 0° closure error on each of its four face pairs. The driver ignores IDs absent from `TAG_OFFSETS` and continues estimating from whichever calibrated faces are visible.

## WebSocket contract

The server accepts one visualizer client at a time:

- Client control: `{"cmd":"start"}` opens and starts the camera worker. `{"cmd":"stop"}` stops it, waits for `VideoCapture.release()`, and then reports idle.
- Server start: `{"type":"status","tracking":true}` is sent only after camera open succeeds.
- Server pose: `{"type":"pose","tracking":true,"x":0.0,"y":0.0,"z":0.5,"quat":[1.0,0.0,0.0,0.0],"rpy":{"roll":0.0,"pitch":0.0,"yaw":0.0},"tags":[0,1],"count":2,"ts":1730000000.0}`. `x`, `y`, and `z` are fused cube-center camera coordinates in meters (OpenCV camera axes: +X right, +Y down, +Z forward). `quat` is the fused camera-from-cube rotation as normalized `[w,x,y,z]`; quaternion signs are hemisphere-aligned against the largest-area tag before area-weighted averaging. `rpy` is derived from that fused rotation using `Rz(yaw) @ Ry(pitch) @ Rx(roll)` (`EULER_ORDER = "ZYX"`, degrees by default). `tags` lists accepted tag IDs; `count` is the accepted detection count; `ts` is Unix time in seconds.
- Server stop: `{"type":"status","tracking":false}` is sent after the camera is released. An initialization/runtime failure also sends `tracking:false` and an `error` string.
- Client disconnect stops the worker and releases the camera. A second simultaneous client is rejected.

Frames are sent only when at least one configured tag passes area and pose checks. Position is contour-area weighted; rotations are averaged as quaternions on SO(3), never as Euler angles. No-detection frames are not emitted.
