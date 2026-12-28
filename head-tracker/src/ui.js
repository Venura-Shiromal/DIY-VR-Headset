import { CONFIG } from "./config.js";
import { clamp, toDegrees, toRadians } from "./math.js";

const rotationAxes = ["roll", "pitch", "yaw"];
const positionAxes = ["x", "y", "z"];

function axisInput(axisName) {
  return document.querySelectorAll(`[data-pose-axis="${axisName}"]`);
}

export function bindPoseUI({
  headset,
  setMode,
  setManualEnabled,
  setDriverRotationEnabled,
  resetView,
  driver,
}) {
  const inputs = document.querySelectorAll("[data-pose-axis]");
  const manualControls = [
    ...inputs,
    ...document.querySelectorAll("[data-transform-mode]"),
    document.querySelector("#reset-pose"),
  ];
  const statusBadge = document.querySelector("#tracking-status");
  const statusText = document.querySelector("#tracking-status-text");
  const trackingButton = document.querySelector("#tracking-toggle");
  const zeroButton = document.querySelector("#zero-local");
  const calibrateButton = document.querySelector("#calibrate-hook");
  const rotationToggle = document.querySelector("#driver-rotation-toggle");
  const driverPositionReadout = document.querySelector("#driver-position-readout");
  const driverRotationReadout = document.querySelector("#driver-rotation-readout");
  const driverRotationState = document.querySelector("#driver-rotation-state");
  let poseAvailable = false;
  let trackingActive = false;
  let latestDriverPosition = null;
  let latestDriverRotation = null;
  let rotationApplied = CONFIG.driver.applyDriverRotation;

  function updateDriverReadouts(position = null, rotation = latestDriverRotation) {
    if (position) {
      latestDriverPosition = position;
    }
    driverPositionReadout.textContent = latestDriverPosition
      ? `X ${latestDriverPosition.x.toFixed(2)} · Y ${latestDriverPosition.y.toFixed(2)} · Z ${latestDriverPosition.z.toFixed(2)}`
      : "X -- · Y -- · Z --";

    latestDriverRotation = rotation;
    if (rotation?.quat) {
      driverRotationReadout.textContent = `quat wxyz [${rotation.quat.map((value) => value.toFixed(3)).join(", ")}]`;
    } else if (rotation?.rpy) {
      const { roll, pitch, yaw } = rotation.rpy;
      driverRotationReadout.textContent =
        `rpy ZYX° [${roll.toFixed(1)}, ${pitch.toFixed(1)}, ${yaw.toFixed(1)}]`;
    } else {
      driverRotationReadout.textContent = "No valid quat / rpy";
    }

    const hasRotation = Boolean(rotation?.quat || rotation?.rpy);
    driverRotationState.textContent = !hasRotation
      ? "No rotation data"
      : rotationApplied
        ? `Applying ${rotation.quat ? "quat" : "rpy"}`
        : `Ignoring ${rotation.quat ? "quat" : "rpy"}`;
  }

  function syncFromModel() {
    for (const axis of rotationAxes) {
      const objectAxis = CONFIG.orientation.axisMapping[axis];
      const degrees = toDegrees(headset.rotation[objectAxis]);
      for (const input of axisInput(`rotation-${axis}`)) {
        input.value = String(Math.round(degrees));
      }
    }
    let positionChanged = false;
    for (const axis of positionAxes) {
      const value = clamp(headset.position[axis], CONFIG.position.min, CONFIG.position.max);
      if (value !== headset.position[axis]) {
        headset.position[axis] = value;
        positionChanged = true;
      }
      for (const input of axisInput(`position-${axis}`)) {
        input.value = input.type === "range" ? String(value) : value.toFixed(2);
      }
    }
    if (positionChanged) headset.updateMatrixWorld(true);
  }

  function applyInput(event) {
    const input = event.currentTarget;
    if (input.value.trim() === "") {
      syncFromModel();
      return;
    }
    const value = Number(input.value);
    if (!Number.isFinite(value)) {
      syncFromModel();
      return;
    }

    const [kind, axis] = input.dataset.poseAxis.split("-");
    const min = Number(input.min);
    const max = Number(input.max);
    const bounded = clamp(value, min, max);
    const precision = input.step.includes(".") ? input.step.split(".")[1].length : 0;
    const normalized = Number(bounded.toFixed(precision));

    if (kind === "rotation") {
      const objectAxis = CONFIG.orientation.axisMapping[axis];
      headset.rotation[objectAxis] = toRadians(normalized);
      headset.rotation.order = CONFIG.orientation.eulerOrder;
    } else {
      headset.position[axis] = normalized;
    }

    for (const pairedInput of axisInput(`${kind}-${axis}`)) {
      pairedInput.value = String(normalized);
    }
    headset.updateMatrixWorld(true);
    syncFromModel();
  }

  function setTrackingState({ state, tracking, error = "" }) {
    const locked = tracking || state === "connecting";
    setManualEnabled(!locked);
    for (const control of manualControls) control.disabled = locked;
    if (state === "connecting" && !tracking) poseAvailable = false;
    statusBadge.dataset.state = state;
    trackingActive = tracking;
    statusText.textContent = state[0].toUpperCase() + state.slice(1);
    statusBadge.title = error;
    trackingButton.textContent = locked ? "Stop Tracking" : "Start AprilTag Tracking";
    trackingButton.setAttribute("aria-label", trackingButton.textContent);
    zeroButton.disabled = !tracking || !poseAvailable;
  }

  rotationToggle.checked = rotationApplied;
  rotationToggle.addEventListener("change", () => {
    rotationApplied = rotationToggle.checked;
    setDriverRotationEnabled(rotationApplied);
    updateDriverReadouts(null);
  });

  for (const input of inputs) {
    input.addEventListener(input.type === "range" ? "input" : "change", applyInput);
  }

  for (const button of document.querySelectorAll("[data-transform-mode]")) {
    button.addEventListener("click", () => {
      const mode = button.dataset.transformMode;
      setMode(mode);
      for (const modeButton of document.querySelectorAll("[data-transform-mode]")) {
        const active = modeButton === button;
        modeButton.classList.toggle("is-active", active);
        modeButton.setAttribute("aria-pressed", String(active));
      }
    });
  }

  document.querySelector("#reset-pose").addEventListener("click", () => {
    headset.position.set(0, 0, 0);
    headset.rotation.set(0, 0, 0, CONFIG.orientation.eulerOrder);
    headset.updateMatrixWorld(true);
    syncFromModel();
  });

  document.querySelector("#reset-view").addEventListener("click", resetView);
  trackingButton.addEventListener("click", async () => {
    trackingButton.disabled = true;
    try {
      if (driver.state === "idle" || (driver.state === "error" && !trackingActive)) {
        await driver.startTracking();
      } else {
        await driver.stopTracking();
      }
    } catch (error) {
      setTrackingState({
        state: "error",
        tracking: driver.tracking,
        error: error instanceof Error ? error.message : String(error),
      });
    } finally {
      trackingButton.disabled = false;
    }
  });

  zeroButton.addEventListener("click", () => {
    if (!driver.zeroLocal()) {
      zeroButton.disabled = true;
    }
  });

  calibrateButton.disabled = true;
  calibrateButton.title = "Reserved for the future ESP32-S3 CALIBRATE command.";
  syncFromModel();
  setTrackingState({ state: "idle", tracking: false });
  updateDriverReadouts();

  return {
    syncFromModel,
    setTrackingState,
    updateDriverReadouts({ position, rotation, rotationApplied: isApplied }) {
      rotationApplied = isApplied;
      updateDriverReadouts(position, rotation);
    },
    setPoseAvailable(available) {
      poseAvailable = available;
      zeroButton.disabled = !available || !trackingActive;
    },
  };
}
