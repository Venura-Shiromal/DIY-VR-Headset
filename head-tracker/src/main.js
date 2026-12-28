import { bindPoseUI } from "./ui.js";
import { createVisualizer } from "./scene.js";

const container = document.querySelector("#viewport");
const loadingMessage = document.querySelector("#loading-message");

let poseUI;
const visualizer = createVisualizer(container, () => poseUI?.syncFromModel());
poseUI = bindPoseUI({
  headset: visualizer.headset,
  setMode: (mode) => visualizer.setMode(mode),
  resetView: () => visualizer.resetView(),
});
loadingMessage.remove();
