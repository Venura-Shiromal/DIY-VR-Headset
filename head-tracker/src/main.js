import { bindPoseUI } from "./ui.js";
import { createVisualizer } from "./scene.js";
import { DriverSource } from "./math.js";

const container = document.querySelector("#viewport");
const loadingMessage = document.querySelector("#loading-message");

let poseUI;
const visualizer = createVisualizer(container, () => poseUI?.syncFromModel());
const driver = new DriverSource({
  onStatus: (status) => poseUI?.setTrackingState(status),
  onPose: (position, frame) => {
    visualizer.headset.position.set(position.x, position.y, position.z);
    visualizer.headset.updateMatrixWorld(true);
    poseUI?.syncFromModel();
    poseUI?.setPoseAvailable(frame.count === undefined || Number(frame.count) > 0);
  },
});
poseUI = bindPoseUI({
  headset: visualizer.headset,
  setMode: (mode) => visualizer.setMode(mode),
  setManualEnabled: (enabled) => visualizer.setManualEnabled(enabled),
  resetView: () => visualizer.resetView(),
  driver,
});
loadingMessage.remove();
