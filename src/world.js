/**
 * Fixed geometry of the proving ground, shared by the 3D scene, the collision
 * boxes and the missions. Metres, +X east, -Z north, origin = helipad.
 */
export const HANGAR = { x: 22, z: -18, w: 16, d: 12, h: 7.5 };
export const TOWER = { x: 17, z: -10, w: 5, d: 5, h: 13 };

export const BUILDINGS = [
  { x: -29, z: -26, w: 8, d: 8, h: 14, wall: '#c9b79c' },
  { x: -30, z: 12, w: 9, d: 8, h: 10, wall: '#b7c0c6' },
  { x: 25, z: 16, w: 7, d: 11, h: 16, wall: '#bf8d6f' },
  { x: 0, z: -50, w: 16, d: 8, h: 24, wall: '#aab6c2' },
];

export const OBSTACLES = [HANGAR, TOWER, ...BUILDINGS].map(({ x, z, w, d, h }) => ({ type: 'box', x, z, w, d, h }));

export const RUNWAY = { x: -15, z: -20, w: 13, d: 260 };

export const GATES = [
  { x: 0, y: 4.5, z: -14, rotY: 0 },
  { x: 9, y: 6.0, z: -26, rotY: -0.45 },
  { x: 14, y: 5.0, z: -2, rotY: -1.5 },
  { x: 10, y: 4.0, z: 12, rotY: -2.4 },
  { x: -10, y: 5.5, z: 9, rotY: 2.3 },
  { x: -12, y: 4.5, z: -9, rotY: 0.65 },
];
