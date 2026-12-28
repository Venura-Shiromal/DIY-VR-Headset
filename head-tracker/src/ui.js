import { CONFIG } from "./config.js";
import { clamp, toDegrees, toRadians } from "./math.js";

const rotationAxes = ["x", "y", "z"];
const positionAxes = ["x", "y", "z"];

function axisInput(axisName) {
  return document.querySelectorAll(`[data-pose-axis="${axisName}"]`);
}

export function bindPoseUI({ headset, setMode, resetView }) {
  const inputs = document.querySelectorAll("[data-pose-axis]");

  function syncFromModel() {
    for (const axis of rotationAxes) {
      const degrees = toDegrees(headset.rotation[axis]);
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
      headset.rotation[axis] = toRadians(normalized);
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
  syncFromModel();

  return { syncFromModel };
}
