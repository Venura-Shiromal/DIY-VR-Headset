import * as THREE from "three";
import { CONFIG } from "./config.js";

export const POSE_SOURCE = "quat"; // Set to "rpy" for manual debug only.
export const VIEWER_SIGN = Object.freeze({ roll: 1, pitch: 1, yaw: 1 });

export function clamp(value, min, max) {
  return Math.min(max, Math.max(min, value));
}

export function toRadians(degrees) {
  return THREE.MathUtils.degToRad(degrees);
}

export function toDegrees(radians) {
  return THREE.MathUtils.radToDeg(radians);
}

export function createMappedEuler(readings, orientationConfig) {
  const mapped = { x: 0, y: 0, z: 0 };

  for (const sourceAxis of ["roll", "pitch", "yaw"]) {
    const targetAxis = orientationConfig.axisMapping[sourceAxis];
    if (!["x", "y", "z"].includes(targetAxis)) {
      throw new TypeError(`Invalid target axis for ${sourceAxis}: ${targetAxis}`);
    }

    const reading = Number(readings[sourceAxis]);
    if (!Number.isFinite(reading)) {
      throw new TypeError(`Invalid orientation reading for ${sourceAxis}`);
    }

    const corrected = reading - orientationConfig.offsetsDegrees[sourceAxis];
    const deadbanded = Math.abs(corrected) <= orientationConfig.deadbandDegrees ? 0 : corrected;
    mapped[targetAxis] = toRadians(deadbanded * orientationConfig.signs[sourceAxis]);
  }

  return new THREE.Euler(mapped.x, mapped.y, mapped.z, orientationConfig.eulerOrder);
}

export function mapDriverPosition(pose, frame = CONFIG.driver.frame, origin = null) {
  const position = {};
  for (const targetAxis of ["x", "y", "z"]) {
    const mapping = frame.axes[targetAxis];
    const reading = Number(pose[mapping.source]);
    const baseline = origin ? Number(origin[mapping.source]) : 0;
    if (!Number.isFinite(reading) || !Number.isFinite(baseline)) {
      throw new TypeError(`Invalid driver position on ${mapping.source}`);
    }
    let delta = reading - baseline;
    if (Math.abs(delta) <= frame.deadbandMeters) delta = 0;
    position[targetAxis] = delta * mapping.sign * frame.unitsPerMeter;
  }
  return position;
}

export function normalizeDriverQuaternion(quaternion, order = "wxyz") {
  if (!Array.isArray(quaternion) || quaternion.length !== 4) return null;
  const values = quaternion.map(Number);
  if (!values.every(Number.isFinite)) return null;

  let wxyz;
  if (order === "wxyz") {
    wxyz = values;
  } else if (order === "xyzw") {
    wxyz = [values[3], values[0], values[1], values[2]];
  } else {
    throw new TypeError(`Unsupported driver quaternion order: ${order}`);
  }

  const norm = Math.hypot(...wxyz);
  if (!Number.isFinite(norm) || norm < 1e-12) return null;
  return wxyz.map((value) => value / norm);
}

export function normalizeDriverRotation(
  message,
  convention = CONFIG.driver.rotationConvention,
  source = POSE_SOURCE,
) {
  if (source === "quat") {
    const quat = normalizeDriverQuaternion(message.quat, convention.quaternionOrder);
    return quat ? { quat, rpy: null } : null;
  }
  if (source === "rpy") {
    const rpy = message.rpy;
    if (
      !rpy ||
      !["roll", "pitch", "yaw"].every((axis) => Number.isFinite(Number(rpy[axis])))
    ) {
      return null;
    }
    return {
      quat: null,
      rpy: {
        roll: Number(rpy.roll) * VIEWER_SIGN.roll,
        pitch: Number(rpy.pitch) * VIEWER_SIGN.pitch,
        yaw: Number(rpy.yaw) * VIEWER_SIGN.yaw,
      },
    };
  }
  throw new TypeError(`Unsupported pose source: ${source}`);
}

function mapCameraQuaternion(source, convention) {
  const [basisW, basisX, basisY, basisZ] = convention.basisQuaternionWxyz;
  const basis = new THREE.Quaternion(basisX, basisY, basisZ, basisW).normalize();
  // Apply the camera-to-scene basis change once for the selected pose source.
  return basis.clone().multiply(source).multiply(basis.clone().invert()).normalize();
}

export function mapDriverRotation(
  rotation,
  convention = CONFIG.driver.rotationConvention,
  source = POSE_SOURCE,
) {
  if (!rotation) return null;

  if (source === "quat") {
    const quaternion = normalizeDriverQuaternion(rotation.quat, "wxyz");
    if (!quaternion) return null;
    const [w, x, y, z] = quaternion;
    return mapCameraQuaternion(new THREE.Quaternion(x, y, z, w), convention);
  }

  if (source === "rpy" && rotation.rpy) {
    const scale = convention.rpyDegrees ? Math.PI / 180 : 1;
    const euler = new THREE.Euler(
      rotation.rpy.roll * scale,
      rotation.rpy.pitch * scale,
      rotation.rpy.yaw * scale,
      convention.rpyOrder,
    );
    return mapCameraQuaternion(
      new THREE.Quaternion().setFromEuler(euler).normalize(),
      convention,
    );
  }
  if (source === "rpy") return null;
  throw new TypeError(`Unsupported pose source: ${source}`);
}

const SOURCE_HOOKS = Object.freeze({
  replay: "Replay source is not implemented yet.",
  esp32: "ESP32 source is not implemented yet.",
});

export function createSourceHook(name) {
  if (!(name in SOURCE_HOOKS)) throw new TypeError(`Unknown source hook: ${name}`);
  return Object.freeze({
    async startTracking() {
      throw new Error(SOURCE_HOOKS[name]);
    },
    async stopTracking() {},
  });
}

export class DriverSource {
  constructor({
    url = CONFIG.driver.websocketUrl,
    connectionTimeoutMs = CONFIG.driver.connectionTimeoutMs,
    stopTimeoutMs = CONFIG.driver.stopTimeoutMs,
    reconnectBaseMs = CONFIG.driver.reconnectBaseMs,
    reconnectMaxMs = CONFIG.driver.reconnectMaxMs,
    onStatus = () => {},
    onPose = () => {},
  } = {}) {
    this.url = url;
    this.connectionTimeoutMs = connectionTimeoutMs;
    this.stopTimeoutMs = stopTimeoutMs;
    this.reconnectBaseMs = reconnectBaseMs;
    this.reconnectMaxMs = reconnectMaxMs;
    this.onStatus = onStatus;
    this.onPose = onPose;
    this.state = "idle";
    this.socket = null;
    this.reconnectTimer = null;
    this.timeoutTimer = null;
    this.stopTimer = null;
    this.stopResolver = null;
    this.stopRejecter = null;
    this.shouldRun = false;
    this.tracking = false;
    this.reconnectAttempt = 0;
    this.lastPose = null;
    this.lastRotation = null;
    this.localOrigin = null;
  }

  async startTracking() {
    if (this.shouldRun) return;
    this.shouldRun = true;
    this.reconnectAttempt = 0;
    this.lastPose = null;
    this.lastRotation = null;
    this.localOrigin = null;
    this._setStatus("connecting", false);
    if (this.socket?.readyState === WebSocket.OPEN) {
      this._sendStart(this.socket);
      return;
    }
    this._connect();
  }

  async stopTracking() {
    if (!this.shouldRun && this.state === "idle") return;
    this.shouldRun = false;
    clearTimeout(this.reconnectTimer);
    clearTimeout(this.timeoutTimer);
    this.reconnectTimer = null;
    this.timeoutTimer = null;

    if (this.socket?.readyState === WebSocket.OPEN) {
      this._setStatus("connecting", true);
      this.stopPromise = new Promise((resolve, reject) => {
        this.stopResolver = resolve;
        this.stopRejecter = reject;
        this.stopTimer = setTimeout(() => {
          this._setStatus("error", true, "Timed out waiting for the driver's stop acknowledgement.");
          this._rejectStop(new Error("Timed out waiting for the driver's stop acknowledgement."));
        }, this.stopTimeoutMs);
      });
      try {
        this.socket.send(JSON.stringify({ cmd: "stop" }));
      } catch (error) {
        const message = error instanceof Error ? error.message : String(error);
        this._setStatus("error", true, message);
        this._rejectStop(error);
      }
      return this.stopPromise;
    }

    if (this.socket && this.socket.readyState !== WebSocket.CLOSED) {
      this.stopPromise = new Promise((resolve) => {
        this.stopResolver = resolve;
        this.socket.close();
      });
      return this.stopPromise;
    }

    this._finishStopped();
  }

  zeroLocal() {
    if (!this.lastPose) return false;
    this.localOrigin = { x: this.lastPose.x, y: this.lastPose.y, z: this.lastPose.z };
    this.onPose(mapDriverPosition(this.lastPose, CONFIG.driver.frame, this.localOrigin), this.lastPose);
    return true;
  }

  _connect() {
    if (!this.shouldRun) return;
    this._setStatus("connecting", false);

    let socket;
    try {
      socket = new WebSocket(this.url);
    } catch (error) {
      this._scheduleReconnect(error.message);
      return;
    }
    this.socket = socket;

    this.timeoutTimer = setTimeout(() => {
      if (this.state === "tracking" || !this.shouldRun) return;
      socket.close();
      this._scheduleReconnect("Timed out connecting to the AprilTag driver.");
    }, this.connectionTimeoutMs);

    socket.addEventListener("open", () => {
      if (!this.shouldRun) {
        socket.close();
        return;
      }
      this._sendStart(socket);
    });

    socket.addEventListener("message", (event) => this._handleMessage(event.data));
    socket.addEventListener("error", () => {
      if (this.shouldRun && this.state !== "tracking") {
        this._setStatus("connecting", false, "WebSocket connection error.");
      }
    });
    socket.addEventListener("close", () => {
      clearTimeout(this.timeoutTimer);
      this.timeoutTimer = null;
      if (!this.shouldRun) {
        if (this.state === "error") this._resolveStop();
        else this._finishStopped();
      } else {
        this._scheduleReconnect("Driver connection closed.");
      }
    });
  }

  _handleMessage(rawMessage) {
    let message;
    try {
      message = JSON.parse(rawMessage);
    } catch {
      this._setStatus("error", false, "Driver sent invalid JSON.");
      this.shouldRun = false;
      this.socket?.close();
      return;
    }
    if (!message || typeof message !== "object" || Array.isArray(message)) return;

    if (message.type === "status") {
      if (message.tracking === true) {
        clearTimeout(this.timeoutTimer);
        this.timeoutTimer = null;
        this.reconnectAttempt = 0;
        this._setStatus("tracking", true);
        return;
      }
      if (message.error) {
        this.shouldRun = false;
        this._setStatus("error", false, message.error);
        this.socket?.close();
        if (this.stopResolver) this._resolveStop();
        return;
      }
      if (!this.shouldRun) this._finishStopped();
      return;
    }

    if (
      message.type !== "pose" ||
      message.tracking !== true ||
      !["x", "y", "z"].every((axis) => Number.isFinite(Number(message[axis])))
    ) {
      return;
    }

    this.lastPose = { x: Number(message.x), y: Number(message.y), z: Number(message.z) };
    this.lastRotation = normalizeDriverRotation(message);
    this.onPose(
      mapDriverPosition(this.lastPose, CONFIG.driver.frame, this.localOrigin),
      message,
    );
  }

  _sendStart(socket) {
    clearTimeout(this.timeoutTimer);
    this.timeoutTimer = setTimeout(() => {
      if (this.state === "tracking" || !this.shouldRun) return;
      socket.close();
      this._scheduleReconnect("Timed out waiting for the driver to start.");
    }, this.connectionTimeoutMs);
    socket.send(JSON.stringify({ cmd: "start" }));
  }

  _scheduleReconnect(error = "") {
    if (!this.shouldRun || this.reconnectTimer) return;
    clearTimeout(this.timeoutTimer);
    this.timeoutTimer = null;
    if (error) this._setStatus("connecting", false, error);
    const delay = Math.min(
      this.reconnectBaseMs * 2 ** this.reconnectAttempt,
      this.reconnectMaxMs,
    );
    this.reconnectAttempt += 1;
    this.reconnectTimer = setTimeout(() => {
      this.reconnectTimer = null;
      this._connect();
    }, delay);
  }

  _setStatus(state, tracking, error = "") {
    this.state = state;
    this.tracking = tracking;
    this.onStatus({ state, tracking, error });
  }

  _finishStopped() {
    clearTimeout(this.stopTimer);
    this.stopTimer = null;
    this._setStatus("idle", false);
    this._resolveStop();
  }

  _resolveStop() {
    if (!this.stopResolver) return;
    const resolve = this.stopResolver;
    this.stopResolver = null;
    this.stopRejecter = null;
    clearTimeout(this.stopTimer);
    this.stopTimer = null;
    resolve();
  }

  _rejectStop(error) {
    if (!this.stopRejecter) return;
    const reject = this.stopRejecter;
    this.stopRejecter = null;
    this.stopResolver = null;
    clearTimeout(this.stopTimer);
    this.stopTimer = null;
    reject(error);
  }
}

export function createManualSource() {
  return Object.freeze({
    mode: "manual",
    async startTracking() {},
    async stopTracking() {},
  });
}
