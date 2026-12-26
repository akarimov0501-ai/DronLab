import { BUILDINGS, GATES, TOWER } from '../world.js';

/**
 * Mission catalogue. Pure data: MissionRunner flies it, MissionScene draws it,
 * MissionUI words it (strings `mis_<id>` / `misd_<id>` in i18n.js).
 *
 * start: 'GROUND' (pilot presses takeoff) | 'AUTO' (takes off by itself) | 'AIR'
 * gold / silver: limit for three / two stars; finishing at all gives one
 * rank: what is measured. 'time' (default, seconds) | 'offset' (metres from the landing mark)
 * wind: [speed m/s, from-direction deg, turbulence 0..1]
 * payload: 0..1 of what the airframe can carry
 *
 * Step types are documented at STEP_TYPES in missionRunner.js.
 */

const deg = Math.PI / 180;
const HOME = { type: 'land', x: 0, z: 0, r: 3 };
const at = (x, y, z) => [x, y, z];

/** Viewpoint `dist` metres from a target on compass bearing `bearing` (0 = north), camera facing it. */
const shot = (target, bearing, dist, y, hold = 3) => ({
  type: 'photo',
  at: at(target.x + Math.sin(bearing * deg) * dist, y, target.z - Math.cos(bearing * deg) * dist),
  look: [target.x, target.z],
  r: 2.5,
  hold,
});

const HOUSE = BUILDINGS[2];
const lap = GATES.map((g, gate) => ({ type: 'gate', at: at(g.x, g.y, g.z), r: 2.1, gate }));

export const MISSIONS = [
  {
    id: 'first',
    craft: 'QUADCOPTER',
    start: 'GROUND',
    wind: [1, 45, 0.1],
    gold: 45,
    silver: 75,
    steps: [
      { type: 'climb', alt: 3 },
      { type: 'reach', at: at(0, 7, -22), r: 2.5 },
      { type: 'reach', at: at(-14, 8, -34), r: 2.5 },
      { type: 'hover', at: at(-14, 5, 2), r: 2.5, hold: 4 },
      HOME,
    ],
  },
  {
    id: 'inspect',
    craft: 'QUADCOPTER',
    start: 'AUTO',
    wind: [3, 45, 0.3],
    gold: 80,
    silver: 130,
    steps: [shot(HOUSE, 270, 11, 5), shot(HOUSE, 180, 13, 9), shot(HOUSE, 90, 11, 13), shot(HOUSE, 0, 13, 17), HOME],
  },
  {
    id: 'race',
    craft: 'FPV',
    start: 'AUTO',
    wind: [1.5, 45, 0.15],
    gold: 40,
    silver: 70,
    steps: [...lap, ...lap],
  },
  {
    id: 'film',
    craft: 'HEXA',
    start: 'AUTO',
    wind: [4, 90, 0.35],
    gold: 75,
    silver: 120,
    steps: [shot(TOWER, 225, 20, 8, 5), shot(TOWER, 180, 18, 14, 5), shot(TOWER, 315, 24, 18, 5), HOME],
  },
  {
    id: 'search',
    craft: 'HEXA',
    start: 'AUTO',
    wind: [3, 45, 0.3],
    payload: 0.4,
    gold: 150,
    silver: 220,
    steps: [
      {
        type: 'find',
        r: 13,
        maxAlt: 30,
        // One person somewhere in each box: random, but the total distance stays comparable
        areas: [
          { x: -105, z: 85, w: 80, d: 50 },
          { x: -120, z: 0, w: 80, d: 60 },
          { x: -105, z: -85, w: 80, d: 50 },
        ],
      },
      HOME,
    ],
  },
  {
    id: 'spray',
    craft: 'OCTO',
    start: 'AUTO',
    wind: [1.5, 45, 0.15],
    payload: 1,
    gold: 160,
    silver: 230,
    steps: [
      { type: 'cover', kind: 'spray', x: 72, z: 0, w: 32, d: 48, cell: 4, reach: 3.6, minAlt: 1, maxAlt: 6, share: 0.95, drain: true },
      HOME,
    ],
  },
  {
    id: 'recon',
    craft: 'FIXED_WING',
    start: 'AUTO',
    wind: [4, 45, 0.3],
    gold: 170,
    silver: 240,
    steps: [
      { type: 'orbit', x: 190, z: -170, r: 120, minAlt: 20, maxAlt: 90, hold: 12 },
      { type: 'orbit', x: 230, z: 170, r: 120, minAlt: 20, maxAlt: 90, hold: 12 },
      { type: 'orbit', x: -210, z: 120, r: 120, minAlt: 20, maxAlt: 90, hold: 12 },
    ],
  },
  {
    id: 'glide',
    craft: 'FIXED_WING',
    start: 'AIR',
    startAt: { x: -60, y: 32, z: 590 },
    mode: 'STABILIZE',
    engineOut: true,
    wind: [2, 45, 0.2],
    rank: 'offset',
    gold: 30,
    silver: 75,
    steps: [{ type: 'land', x: -15, z: -20, w: 40, d: 260, strict: true, mark: [-15, -30] }],
  },
  {
    id: 'map',
    craft: 'WING',
    start: 'AUTO',
    wind: [3, 45, 0.25],
    gold: 160,
    silver: 240,
    steps: [{ type: 'cover', kind: 'map', x: 150, z: -60, w: 200, d: 240, cell: 40, reach: 30, minAlt: 20, maxAlt: 70, share: 0.9 }],
  },
  {
    id: 'delivery',
    craft: 'VTOL',
    start: 'AUTO',
    wind: [4, 45, 0.3],
    payload: 1,
    gold: 185,
    silver: 250,
    steps: [
      // Clear of the trees; far enough that flying on the wing beats hovering all the way
      { type: 'land', x: 25, z: -400, r: 5, unload: true, pad: true },
      { type: 'climb', alt: 10 },
      { ...HOME, r: 5 },
    ],
  },
];

export const missionById = (id) => MISSIONS.find((m) => m.id === id);
export const starsFor = (mission, score) => (score <= mission.gold ? 3 : score <= mission.silver ? 2 : 1);
