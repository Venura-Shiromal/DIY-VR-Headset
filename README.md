# SteamVR Supported DIY VR Headset (Apriltag Head Tracker)

Custom OpenVR head-tracking setup that pairs a webcam + AprilTag HMD tracker with a lightweight C++ SteamVR driver (`driver_apriltag_tracker.dll`) alongside `driver_null`, keeping axis transforms, calibration, and smoothing in Python without routine DLL rebuilds.

## Architecture

- **Python Tracker & Bridge (`driver.py`, `config.py`, `pose_filter.py`)**
  - Detects AprilTags from the webcam feed and streams head poses over UDP to `127.0.0.1:9009`.
  - Applies per-axis inversion (`INVERT_X`, `INVERT_Y`, `INVERT_Z`), position scale multipliers (`SCALE_X`, `SCALE_Y`, `SCALE_Z`), and height/origin offsets (`OFFSET_Y`) before transmission.
  - Supports One-Euro pose filtering (`pose_filter.py`) to reduce high-frequency AprilTag jitter while keeping fast head turns responsive.
- **OpenVR Driver (`openvr/driver_main.cpp` -> `driver_apriltag_tracker.dll`)**
  - Registers the tracked HMD device alongside `driver_null`.
  - Intended to stay untouched during routine axis, scale, offset, and filter tuning.
- **Input**
  - Seated controller-friendly SteamVR play using a DualShock 4 or Xbox controller (no 6DoF motion wands required).

## Quick Start

1. **Configure transforms and smoothing**
   - Edit `config.py` for your webcam distance, `INVERT_*`, `SCALE_*`, `OFFSET_Y`, and One-Euro filter parameters.
2. **Start the Python tracker**
   - Run `driver.py` and kickstart it with `steamvr_starter.py`. Verify UDP packets are flowing to `127.0.0.1:9009`.
3. **Launch SteamVR**
   - Confirm both `driver_null` and `driver_apriltag_tracker` load cleanly in SteamVR / `vrserver.txt`.
4. **Launch supported titles**
   - Target lightweight seated games (e.g., *Subnautica* with `-vrmode openvr`).

## Tested Dead Ends (So You Don't Repeat Them)

- **Phone rear-camera + AprilTag fusion:** Coordinate-frame mismatches, frame-sync lag, and thermal load outweigh any smoothing gain.
- **Accelerometer-only phone rotation:** Since my phone is an old one it has no gyroscope and magnetometer, meaning yaw cannot be separated from linear acceleration and integrated orientation drifts rapidly.
- **Dual-IMU-per-hand without spatial separation:** Side-by-side IMUs share correlated drift; single-IMU + explicit yaw recenter (or gamepad fallback) is far simpler.
