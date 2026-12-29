import * as THREE from "three";

const DRIVER_URL = "ws://127.0.0.1:8765";
const POSITION_SCALE = 1.0;
const CAMERA_EULER_ORDER = "YXZ";
const ROLL_SIGN = 1;
const PITCH_SIGN = 1;
const YAW_SIGN = 1;
const POSE_STALE_MS = 1200;
const RECONNECT_BASE_MS = 500;
const RECONNECT_MAX_MS = 5000;
const DEAD_BAND_METERS = 0.003;

const stage = document.querySelector("#stage");
const statusBadge = document.querySelector("#status");
const statusText = document.querySelector("#status-text");
const poseReadout = document.querySelector("#pose-readout");
const recenterButton = document.querySelector("#recenter");
const fullscreenButton = document.querySelector("#fullscreen");

const scene = new THREE.Scene();
scene.background = new THREE.Color(0x080d16);
scene.fog = new THREE.Fog(0x080d16, 13, 30);

const cameraRig = new THREE.Group();
cameraRig.rotation.order = CAMERA_EULER_ORDER;
scene.add(cameraRig);

const camera = new THREE.PerspectiveCamera(76, 1, 0.05, 80);
camera.position.set(0, 0, 0);
cameraRig.add(camera);

const renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: "high-performance" });
renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
renderer.outputColorSpace = THREE.SRGBColorSpace;
renderer.toneMapping = THREE.ACESFilmicToneMapping;
renderer.toneMappingExposure = 1.15;
stage.appendChild(renderer.domElement);

scene.add(new THREE.HemisphereLight(0xb9dcf4, 0x18202d, 1.65));

const warmLight = new THREE.DirectionalLight(0xffc68a, 2.4);
warmLight.position.set(-4, 7, 3);
scene.add(warmLight);

const coolLight = new THREE.DirectionalLight(0x70bfff, 2.1);
coolLight.position.set(4, 4, -7);
scene.add(coolLight);

function addRoom() {
  const floor = new THREE.Mesh(
    new THREE.PlaneGeometry(18, 22),
    new THREE.MeshStandardMaterial({ color: 0x172334, roughness: 0.82, metalness: 0.08 }),
  );
  floor.rotation.x = -Math.PI / 2;
  floor.position.set(0, -1.65, -7);
  scene.add(floor);

  const grid = new THREE.GridHelper(18, 36, 0x5bc5d8, 0x35485d);
  grid.position.set(0, -1.63, -7);
  grid.material.transparent = true;
  grid.material.opacity = 0.48;
  scene.add(grid);

  const wallMaterial = new THREE.MeshStandardMaterial({
    color: 0x172232,
    roughness: 0.92,
    metalness: 0.02,
    side: THREE.DoubleSide,
  });
  const backWall = new THREE.Mesh(new THREE.PlaneGeometry(18, 8), wallMaterial);
  backWall.position.set(0, 2.35, -18);
  scene.add(backWall);

  for (const x of [-9, 9]) {
    const sideWall = new THREE.Mesh(new THREE.PlaneGeometry(22, 8), wallMaterial);
    sideWall.rotation.y = Math.PI / 2;
    sideWall.position.set(x, 2.35, -7);
    scene.add(sideWall);
  }

  const ceiling = new THREE.Mesh(
    new THREE.PlaneGeometry(18, 22),
    new THREE.MeshStandardMaterial({ color: 0x111a28, roughness: 1, side: THREE.DoubleSide }),
  );
  ceiling.rotation.x = Math.PI / 2;
  ceiling.position.set(0, 6.35, -7);
  scene.add(ceiling);

  const edgeMaterial = new THREE.MeshBasicMaterial({ color: 0x31798c });
  for (const x of [-8.9, 8.9]) {
    const edge = new THREE.Mesh(new THREE.BoxGeometry(0.035, 8, 0.035), edgeMaterial);
    edge.position.set(x, 2.35, -7);
    scene.add(edge);
  }
}

function addBox(position, size, color, emissive = 0x000000) {
  const mesh = new THREE.Mesh(
    new THREE.BoxGeometry(...size),
    new THREE.MeshStandardMaterial({ color, emissive, roughness: 0.52, metalness: 0.18 }),
  );
  mesh.position.set(...position);
  mesh.castShadow = true;
  mesh.receiveShadow = true;
  scene.add(mesh);
  return mesh;
}

function addRing(position, radius, color) {
  const ring = new THREE.Mesh(
    new THREE.TorusGeometry(radius, 0.035, 12, 56),
    new THREE.MeshStandardMaterial({
      color,
      emissive: color,
      emissiveIntensity: 0.28,
      metalness: 0.45,
      roughness: 0.3,
    }),
  );
  ring.position.set(...position);
  ring.rotation.y = Math.PI / 7;
  scene.add(ring);
}

function addRoomMarkers() {
  // A near-eye-level obstacle makes small lateral translations visibly change the view.
  addBox([-0.72, 0.05, -2.35], [0.95, 2.3, 0.75], 0xe8754f, 0x351109);
  addBox([1.7, -0.55, -4.8], [1.2, 1.2, 1.2], 0x54b8d1, 0x08232c);
  addBox([-3.5, 0.3, -9.5], [1.4, 2.6, 1.4], 0xe6b75f, 0x29200a);

  const sphereGeometry = new THREE.SphereGeometry(0.26, 24, 16);
  for (const [position, color] of [
    [[1.05, 0.8, -3.4], 0x50e3c2],
    [[-1.8, 1.35, -6.1], 0xf0a25d],
    [[3.5, 0.1, -11.2], 0x75a8ff],
  ]) {
    const sphere = new THREE.Mesh(
      sphereGeometry,
      new THREE.MeshStandardMaterial({
        color,
        emissive: color,
        emissiveIntensity: 0.22,
        roughness: 0.24,
        metalness: 0.22,
      }),
    );
    sphere.position.set(...position);
    scene.add(sphere);
  }

  addRing([0, 1.25, -6.2], 0.62, 0x57d8e8);
  addRing([2.6, 1.8, -12.5], 0.9, 0xf0a45f);

  const markerMaterial = new THREE.MeshBasicMaterial({ color: 0x76c9df });
  for (let i = 0; i < 5; i += 1) {
    const marker = new THREE.Mesh(new THREE.BoxGeometry(0.35, 0.35, 0.08), markerMaterial);
    marker.position.set(-2 + i, -0.9, -17.85);
    scene.add(marker);
  }
}

addRoom();
addRoomMarkers();

const targetPosition = new THREE.Vector3();
const targetEuler = new THREE.Euler(0, 0, 0, CAMERA_EULER_ORDER);
const clock = new THREE.Clock();

let socket = null;
let reconnectTimer = null;
let reconnectAttempt = 0;
let trackingActive = false;
let lastPoseAt = 0;
let lastValidPosition = null;
let lastValidRotation = null;
let positionOrigin = null;
let rotationOrigin = null;
let debugRpy = false;

function setStatus(state, label) {
  statusBadge.dataset.state = state;
  statusText.textContent = label;
}

function updateStatus(now = performance.now()) {
  if (!socket || socket.readyState !== WebSocket.OPEN) {
    setStatus("disconnected", "Disconnected");
  } else if (trackingActive && now - lastPoseAt <= POSE_STALE_MS) {
    setStatus("connected", "Connected");
  } else {
    setStatus("lost", "Tracking Lost");
  }
}

function mapPosition(pose) {
  const axes = { x: pose.x, y: -pose.y, z: -pose.z };
  for (const axis of ["x", "y", "z"]) {
    if (Math.abs(axes[axis]) <= DEAD_BAND_METERS) axes[axis] = 0;
    axes[axis] *= POSITION_SCALE;
  }
  return new THREE.Vector3(axes.x, axes.y, axes.z);
}

function mapRpy(rawRpy) {
  if (!rawRpy || typeof rawRpy !== "object") return null;
  const roll = Number(rawRpy.roll);
  const pitch = Number(rawRpy.pitch);
  const yaw = Number(rawRpy.yaw);
  if (![roll, pitch, yaw].every(Number.isFinite)) return null;

  const degreesToRadians = Math.PI / 180;
  // OpenCV (+X right, +Y down, +Z forward) to Three.js (+X right, +Y up, -Z forward).
  const euler = new THREE.Euler(
    roll * ROLL_SIGN * degreesToRadians,
    -pitch * PITCH_SIGN * degreesToRadians,
    -yaw * YAW_SIGN * degreesToRadians,
    CAMERA_EULER_ORDER,
  );
  return new THREE.Matrix4().makeRotationFromEuler(euler);
}

function shortestAngleStep(current, target, amount) {
  const difference = Math.atan2(Math.sin(target - current), Math.cos(target - current));
  return current + difference * amount;
}

function handlePose(message) {
  if (
    message.type !== "pose" ||
    message.tracking !== true ||
    !["x", "y", "z"].every((axis) => Number.isFinite(Number(message[axis])))
  ) {
    return;
  }

  const position = mapPosition({ x: Number(message.x), y: Number(message.y), z: Number(message.z) });
  const rotation = mapRpy(message.rpy);
  if (!rotation) return;

  lastValidPosition = position.clone();
  lastValidRotation = rotation.clone();
  lastPoseAt = performance.now();
  trackingActive = true;

  const relativePosition = positionOrigin
    ? position.clone().sub(positionOrigin)
    : position.clone();
  targetPosition.copy(relativePosition);
  const relativeRotation = rotationOrigin
    ? rotationOrigin.clone().invert().multiply(rotation)
    : rotation;
  targetEuler.setFromRotationMatrix(relativeRotation, CAMERA_EULER_ORDER);
  if (debugRpy) {
    console.debug("Head-tracker RPY", message.rpy, "applied Euler (degrees)", {
      x: THREE.MathUtils.radToDeg(targetEuler.x),
      y: THREE.MathUtils.radToDeg(targetEuler.y),
      z: THREE.MathUtils.radToDeg(targetEuler.z),
      order: CAMERA_EULER_ORDER,
    });
  }
  recenterButton.disabled = false;
  poseReadout.textContent = `XYZ  ${targetPosition.x.toFixed(2)} · ${targetPosition.y.toFixed(2)} · ${targetPosition.z.toFixed(2)} m`;
  updateStatus(lastPoseAt);
}

function scheduleReconnect() {
  if (reconnectTimer !== null) return;
  const delay = Math.min(RECONNECT_BASE_MS * 2 ** reconnectAttempt, RECONNECT_MAX_MS);
  reconnectAttempt += 1;
  reconnectTimer = window.setTimeout(() => {
    reconnectTimer = null;
    connect();
  }, delay);
}

function connect() {
  if (socket && (socket.readyState === WebSocket.CONNECTING || socket.readyState === WebSocket.OPEN)) return;
  let nextSocket;
  try {
    nextSocket = new WebSocket(DRIVER_URL);
  } catch (error) {
    console.warn("Could not connect to the head-tracker driver:", error);
    scheduleReconnect();
    return;
  }

  socket = nextSocket;
  nextSocket.addEventListener("open", () => {
    if (socket !== nextSocket) return;
    reconnectAttempt = 0;
    trackingActive = false;
    nextSocket.send(JSON.stringify({ cmd: "start" }));
    updateStatus();
  });

  nextSocket.addEventListener("message", (event) => {
    if (socket !== nextSocket) return;
    let message;
    try {
      message = JSON.parse(event.data);
    } catch (error) {
      console.warn("Ignoring malformed head-tracker message:", error);
      return;
    }

    if (!message || typeof message !== "object" || Array.isArray(message)) return;
    if (message.type === "status") {
      trackingActive = message.tracking === true;
      if (trackingActive) reconnectAttempt = 0;
      if (message.error) console.error("Driver status error:", message.error);
      updateStatus();
      return;
    }
    if (message.type === "error") {
      console.error("Driver error:", message.message);
      return;
    }
    handlePose(message);
  });

  nextSocket.addEventListener("error", () => {
    if (socket === nextSocket) updateStatus();
  });

  nextSocket.addEventListener("close", () => {
    if (socket !== nextSocket) return;
    socket = null;
    trackingActive = false;
    updateStatus();
    scheduleReconnect();
  });
}

function recenter() {
  if (!lastValidPosition || !lastValidRotation) return;
  positionOrigin = lastValidPosition.clone();
  rotationOrigin = lastValidRotation.clone();
  targetPosition.set(0, 0, 0);
  targetEuler.set(0, 0, 0, CAMERA_EULER_ORDER);
  poseReadout.textContent = "XYZ  0.00 · 0.00 · 0.00 m";
}

function toggleFullscreen() {
  if (document.fullscreenElement) {
    document.exitFullscreen().catch((error) => console.warn("Could not exit fullscreen:", error));
  } else {
    document.documentElement.requestFullscreen().catch((error) => console.warn("Could not enter fullscreen:", error));
  }
}

recenterButton.addEventListener("click", recenter);
fullscreenButton.addEventListener("click", toggleFullscreen);
window.addEventListener("keydown", (event) => {
  if (event.repeat || event.altKey || event.ctrlKey || event.metaKey) return;
  if (event.target instanceof HTMLElement && ["INPUT", "TEXTAREA"].includes(event.target.tagName)) {
    return;
  }

  switch (event.key.toLowerCase()) {
    case "r":
      recenter();
      break;
    case "h":
      document.body.classList.toggle("hud-hidden");
      break;
    case "f":
      toggleFullscreen();
      break;
    case "d":
      debugRpy = !debugRpy;
      console.info(`RPY debug ${debugRpy ? "enabled" : "disabled"}`);
      break;
    default:
      break;
  }
});

function resize() {
  const width = window.innerWidth;
  const height = window.innerHeight;
  renderer.setSize(width, height, false);
  camera.aspect = width / height;
  camera.updateProjectionMatrix();
}
window.addEventListener("resize", resize);
resize();

function render() {
  requestAnimationFrame(render);
  const delta = clock.getDelta();
  const smoothing = 1 - Math.exp(-delta * 14);
  cameraRig.position.lerp(targetPosition, smoothing);
  cameraRig.rotation.x = shortestAngleStep(cameraRig.rotation.x, targetEuler.x, smoothing);
  cameraRig.rotation.y = shortestAngleStep(cameraRig.rotation.y, targetEuler.y, smoothing);
  cameraRig.rotation.z = shortestAngleStep(cameraRig.rotation.z, targetEuler.z, smoothing);
  updateStatus();
  renderer.render(scene, camera);
}

connect();
render();