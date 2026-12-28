import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { TransformControls } from "three/addons/controls/TransformControls.js";
import { CONFIG } from "./config.js";
import { createHeadsetMesh } from "./headsetMesh.js";

export function createVisualizer(container, onPoseChange) {
  const scene = new THREE.Scene();
  scene.background = new THREE.Color(0x131a24);

  const viewCamera = new THREE.PerspectiveCamera(42, 1, 0.1, 100);
  viewCamera.position.set(2.35, 1.65, -3.4);

  const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: false });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFSoftShadowMap;
  renderer.outputColorSpace = THREE.SRGBColorSpace;
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  renderer.toneMappingExposure = 1.15;
  container.appendChild(renderer.domElement);

  scene.add(new THREE.HemisphereLight(0xb9d7e9, 0x1a202b, 2.2));

  const keyLight = new THREE.DirectionalLight(0xf5fbff, 3.4);
  keyLight.position.set(2.5, 4, 3.2);
  keyLight.castShadow = true;
  keyLight.shadow.mapSize.set(1024, 1024);
  scene.add(keyLight);

  const rimLight = new THREE.PointLight(0x42cbd7, 18, 8);
  rimLight.position.set(-2.2, 0.9, -1.8);
  scene.add(rimLight);

  const floor = new THREE.Mesh(
    new THREE.PlaneGeometry(200, 200),
    new THREE.ShadowMaterial({ color: 0x070b10, opacity: 0.28 }),
  );
  floor.rotation.x = -Math.PI / 2;
  floor.position.y = -0.8;
  floor.receiveShadow = true;
  scene.add(floor);

  const grid = new THREE.GridHelper(12, 24, 0x35485a, 0x293848);
  grid.position.y = -0.79;
  grid.material.transparent = true;
  grid.material.opacity = 0.38;
  scene.add(grid);

  const axes = new THREE.AxesHelper(0.72);
  axes.position.set(-1.15, -0.77, -0.7);
  scene.add(axes);

  const headset = createHeadsetMesh();
  headset.rotation.order = CONFIG.orientation.eulerOrder;
  scene.add(headset);

  const orbitControls = new OrbitControls(viewCamera, renderer.domElement);
  orbitControls.enableDamping = true;
  orbitControls.dampingFactor = 0.075;
  orbitControls.target.set(0, 0, 0);
  orbitControls.minDistance = 1.4;
  orbitControls.maxDistance = 8;

  const transformControls = new TransformControls(viewCamera, renderer.domElement);
  transformControls.setMode("rotate");
  transformControls.setSpace("local");
  transformControls.addEventListener("dragging-changed", (event) => {
    orbitControls.enabled = !event.value;
  });
  transformControls.addEventListener("objectChange", onPoseChange);
  scene.add(transformControls.getHelper());
  transformControls.attach(headset);
  let manualQuaternion = headset.quaternion.clone();
  let manualEnabled = true;
  let driverRotationEnabled = CONFIG.driver.applyDriverRotation;

  let width = 0;
  let height = 0;
  const resizeObserver = new ResizeObserver((entries) => {
    const { width: nextWidth, height: nextHeight } = entries[0].contentRect;
    if (!nextWidth || !nextHeight) return;
    width = nextWidth;
    height = nextHeight;
    renderer.setSize(width, height, false);
    viewCamera.aspect = width / height;
    viewCamera.updateProjectionMatrix();
  });
  resizeObserver.observe(container);

  let frameId = 0;
  function render() {
    frameId = requestAnimationFrame(render);
    orbitControls.update();
    renderer.render(scene, viewCamera);
  }
  render();

  return {
    headset,
    setMode(mode) {
      transformControls.setMode(mode);
      transformControls.setSpace(mode === "translate" ? "world" : "local");
    },
    setManualEnabled(enabled) {
      if (!enabled && manualEnabled) manualQuaternion.copy(headset.quaternion);
      manualEnabled = enabled;
      if (enabled) {
        transformControls.attach(headset);
      } else {
        transformControls.detach();
      }
      orbitControls.enabled = true;
    },
    setDriverRotationEnabled(enabled) {
      driverRotationEnabled = enabled;
      if (!enabled && !manualEnabled) headset.quaternion.copy(manualQuaternion);
      headset.updateMatrixWorld(true);
    },
    setTrackedPose(position, quaternion) {
      headset.position.set(position.x, position.y, position.z);
      if (driverRotationEnabled && quaternion) {
        headset.quaternion.copy(quaternion);
      } else if (!manualEnabled) {
        headset.quaternion.copy(manualQuaternion);
      }
      headset.updateMatrixWorld(true);
    },
    resetView() {
      viewCamera.position.set(2.35, 1.65, -3.4);
      orbitControls.target.set(0, 0, 0);
      orbitControls.update();
    },
    dispose() {
      cancelAnimationFrame(frameId);
      resizeObserver.disconnect();
      transformControls.dispose();
      orbitControls.dispose();
      renderer.dispose();
    },
  };
}
