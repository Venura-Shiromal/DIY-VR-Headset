export const CONFIG = Object.freeze({
  driver: Object.freeze({
    websocketUrl: "ws://127.0.0.1:8765",
    applyDriverRotation: true,
    connectionTimeoutMs: 5000,
    stopTimeoutMs: 5000,
    reconnectBaseMs: 500,
    reconnectMaxMs: 5000,
    rotationConvention: Object.freeze({
      quaternionOrder: "wxyz",
      rpyOrder: "ZYX",
      rpyDegrees: true,
      // Camera-to-scene coordinate conversion, not a local yaw/pitch correction.
      basisQuaternionWxyz: Object.freeze([0, 1, 0, 0]),
    }),
    frame: Object.freeze({
      axes: Object.freeze({
        x: Object.freeze({ source: "x", sign: 1 }),
        y: Object.freeze({ source: "y", sign: -1 }),
        z: Object.freeze({ source: "z", sign: -1 }),
      }),
      unitsPerMeter: 2,
      deadbandMeters: 0.003,
    }),
  }),
  orientation: Object.freeze({
    axisMapping: Object.freeze({
      roll: "x",
      pitch: "y",
      yaw: "z",
    }),
    signs: Object.freeze({
      roll: 1,
      pitch: 1,
      yaw: 1,
    }),
    eulerOrder: "YXZ",
    deadbandDegrees: 1,
    offsetsDegrees: Object.freeze({
      roll: 0,
      pitch: 0,
      yaw: 0,
    }),
  }),
  esp32: Object.freeze({
    websocketUrl: "ws://192.168.4.1/ws",
    messageFormat: "RPY: <roll>,<pitch>,<yaw>, F: 000",
    calibrateCommand: "CALIBRATE",
    note: "Future ESP32-S3 MPU-6500 6-axis quaternion orientation source; no live connection yet.",
  }),
  position: Object.freeze({
    min: -1.5,
    max: 1.5,
  }),
});
