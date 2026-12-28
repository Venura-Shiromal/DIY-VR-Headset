import { bindPoseUI } from "./ui.js";
import { createVisualizer } from "./scene.js";
import { DriverSource, mapDriverRotation, POSE_SOURCE } from "./math.js";
import { CONFIG } from "./config.js";

const container = document.querySelector("#viewport");
const loadingMessage = document.querySelector("#loading-message");

let poseUI;
let applyDriverRotation = CONFIG.driver.applyDriverRotation;
const visualizer = createVisualizer(container, () => poseUI?.syncFromModel());
const driver = new DriverSource({
  onStatus: (status) => poseUI?.setTrackingState(status),
  onPose: (position, frame) => {
    const rotation = applyDriverRotation
      ? mapDriverRotation(driver.lastRotation, CONFIG.driver.rotationConvention, POSE_SOURCE)
      : null;
    visualizer.setTrackedPose(position, rotation);
    poseUI?.syncFromModel();
    poseUI?.setPoseAvailable(frame.count === undefined || Number(frame.count) > 0);
    poseUI?.updateDriverReadouts({
      position,
      rotation: driver.lastRotation,
      rotationApplied: applyDriverRotation && rotation !== null,
    });
  },
});
poseUI = bindPoseUI({
  headset: visualizer.headset,
  setMode: (mode) => visualizer.setMode(mode),
  setManualEnabled: (enabled) => visualizer.setManualEnabled(enabled),
  setDriverRotationEnabled: (enabled) => {
    applyDriverRotation = enabled;
    visualizer.setDriverRotationEnabled(enabled);
    poseUI?.syncFromModel();
  },
  resetView: () => visualizer.resetView(),
  driver,
});
loadingMessage.remove();
