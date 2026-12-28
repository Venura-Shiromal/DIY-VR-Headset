export const CONFIG = Object.freeze({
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
  transport: Object.freeze({
    websocketUrl: "ws://192.168.4.1/ws",
    timeoutMs: 5000,
  }),
  position: Object.freeze({
    min: -1.5,
    max: 1.5,
  }),
});
