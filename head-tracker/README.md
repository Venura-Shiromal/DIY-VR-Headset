# Head Tracker

Manual-first 3D visualizer for a Cardboard-style headset. It uses native ES modules and Three.js; there is no build step.

## Run locally

From this directory, start Python's static server:

```bash
python -m http.server 8000
```

Open <http://localhost:8000> in a browser. VS Code Live Server works as well. The page loads Three.js and its controls from jsDelivr, so an internet connection is needed when loading the visualizer.

## Manual controls

- Drag the on-model gizmo to rotate or position the headset.
- Choose **Rotate** or **Position** to change the gizmo mode.
- Use the sliders or numeric fields; edits are mirrored across both controls.
- **Reset pose** restores the headset position and rotation. **Reset view** restores the viewing angle.
- Orbit the preview by dragging empty space and zoom with the scroll wheel.

Rotation is in degrees. Position values are scene units, with controls bounded to -1.5 through 1.5.

## Future orientation and transport hooks

`src/config.js` centralizes orientation axis mapping, signs, Euler order, deadband, offsets, and the planned WebSocket endpoint and timeout. `src/math.js` exports `createMappedEuler()` for mapping roll/pitch/yaw readings through those settings. These are configuration and math hooks only: this version does not open a socket, accept sensor readings, or send calibration commands.

The planned device baseline is an ESP32-S3 with an MPU-6500 6-axis quaternion pipeline, using X forward, Y right, and Z body-frame axes, without a magnetometer/AK8963. The planned transport is `ws://192.168.4.1/ws` with `RPY: <roll>,<pitch>,<yaw>, F: 000` messages and `CALIBRATE` support; `F: 000` is to be ignored by a future reader.
