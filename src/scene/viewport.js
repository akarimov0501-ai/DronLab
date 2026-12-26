import * as THREE from 'three';

/**
 * Vertical FOV that never lets the horizontal FOV drop below `minHorizontalDeg`.
 * On a portrait phone a fixed vertical FOV would crop the aircraft's wings.
 */
export function fitFov(baseDeg, minHorizontalDeg, aspect) {
  const half = THREE.MathUtils.degToRad(minHorizontalDeg / 2);
  const needed = THREE.MathUtils.radToDeg(2 * Math.atan(Math.tan(half) / aspect));
  return Math.min(86, Math.max(baseDeg, needed));
}

/** Sizes the camera and shifts its centre into the part of the screen not covered by UI. */
export function fitCamera(camera, w, h, { baseFov, minHorizontalFov, insets }) {
  camera.aspect = w / h;
  camera.fov = fitFov(baseFov, minHorizontalFov, camera.aspect);
  const dx = (insets.right - insets.left) / 2;
  const dy = (insets.bottom - insets.top) / 2;
  if (dx || dy) camera.setViewOffset(w, h, dx, dy, w, h);
  else camera.clearViewOffset();
  camera.updateProjectionMatrix();
}

/** Render settings for phones/tablets: fewer pixels and a lighter shadow map. */
export const renderQuality = (touch) => ({
  pixelRatio: Math.min(window.devicePixelRatio, touch ? 1.5 : 2),
  shadowMap: touch ? 2048 : 4096,
});
