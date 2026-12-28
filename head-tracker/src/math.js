import * as THREE from "three";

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
