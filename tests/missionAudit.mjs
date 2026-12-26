/**
 * Flies every mission headless through the same inputs a pilot has (sticks,
 * takeoff and land buttons) to prove that each one can be completed, and how fast.
 */
import { aircraftById } from '../src/aircraft.js';
import { OBSTACLES } from '../src/world.js';
import { MISSIONS, starsFor } from '../src/missions/missions.js';
import { MissionRunner } from '../src/missions/missionRunner.js';
import { placeForMission } from '../src/missions/startFlight.js';

const DT = 1 / 240;
const clamp = (v, lo = -1, hi = 1) => Math.max(lo, Math.min(hi, v));
const wrap = (a) => Math.atan2(Math.sin(a), Math.cos(a));
const rng = (s) => () => (s = (s * 16807) % 2147483647) / 2147483647;

// Way round buildings, per mission: points to pass before step n
const VIA = {
  inspect: { 1: [[12, 9, 30]], 2: [[38, 13, 30]], 3: [[38, 17, 2]], 4: [[12, 19, 0]] },
  film: { 1: [[8, 15, 12]], 2: [[2, 18, 0]] },
};

/** Multirotor pilot in HOVER mode. */
class RotorPilot {
  constructor(mission, speed) {
    Object.assign(this, { mission, speed, via: [], stepIndex: -1, landing: false });
  }

  sticks({ runner, aircraft, controller }) {
    const { step } = runner;
    if (runner.index !== this.stepIndex) {
      this.stepIndex = runner.index;
      this.via = [...(VIA[this.mission.id]?.[runner.index] ?? [])];
      this.landing = false;
      this.rows = null;
    }
    const pos = aircraft.position;
    let goal = step.target ? [step.target.x, step.target.y, step.target.z] : [pos.x, 4, pos.z];
    let brake = 0.6;
    let arrive = 0;
    if (step.type === 'climb') goal = [pos.x, step.alt + 1, pos.z];
    if (step.type === 'gate' || step.type === 'reach') arrive = 5;
    if (step.type === 'cover' || step.type === 'find') {
      this.rows ??= step.type === 'cover' ? lanes(step, 2 * step.reach * 0.55, 3.5) : [].concat(...step.areas.map((a) => lanes(a, 20, 22)));
      if (Math.hypot(pos.x - this.rows[0][0], pos.z - this.rows[0][2]) < 2 && this.rows.length > 1) this.rows.shift();
      goal = this.rows[0];
      arrive = 2.5;
    }
    if (this.via.length) {
      goal = this.via[0];
      if (Math.hypot(pos.x - goal[0], pos.z - goal[2]) < 2) this.via.shift();
      arrive = 2;
    }
    if (step.type === 'land' && !this.via.length) goal = [step.x, Math.hypot(pos.x - step.x, pos.z - step.z) > 8 ? 18 : 6, step.z];

    const dx = goal[0] - pos.x;
    const dz = goal[2] - pos.z;
    const dist = Math.hypot(dx, dz);
    if (step.type === 'land' && dist < 1.5 && aircraft.velocity.length() < 1 && !this.landing) {
      this.landing = true;
      controller.triggerLand();
    }
    if (this.landing) return { pitch: 0, roll: 0, yaw: 0, throttle: 0 };

    const { yaw } = aircraft.getEulerAngles();
    const v = Math.min(this.speed, arrive + dist * brake);
    const ex = (dist > 0.1 ? (dx / dist) * v : 0) - aircraft.velocity.x;
    const ez = (dist > 0.1 ? (dz / dist) * v : 0) - aircraft.velocity.z;
    const gain = 0.25;
    const heading = step.look ? Math.atan2(goal[0] - step.look[0], goal[2] - step.look[1]) : yaw;
    const turn = wrap(heading - yaw);
    return {
      pitch: clamp((-ex * Math.sin(yaw) - ez * Math.cos(yaw)) * gain),
      roll: clamp((ex * Math.cos(yaw) - ez * Math.sin(yaw)) * gain),
      yaw: Math.abs(turn) > 0.05 ? clamp(-turn) : 0,
      throttle: controller.autoTakeoff ? 0 : clamp((goal[1] - controller.targetAltitude) * 1.2),
    };
  }
}

/** Back-and-forth lanes along z over a box, starting on the side nearest to the field. */
function lanes({ x, z, w, d }, spacing, alt) {
  const n = Math.max(1, Math.ceil(w / spacing));
  const side = -Math.sign(x);
  return Array.from({ length: n }, (_, i) => {
    const lx = x + side * (w / 2 - ((i + 0.5) * w) / n);
    const a = z - d / 2 + 2;
    const b = z + d / 2 - 2;
    return i % 2 ? [[lx, alt, a], [lx, alt, b]] : [[lx, alt, b], [lx, alt, a]];
  }).flat();
}

/** Fixed-wing pilot in AUTO mode: banks toward the goal, nudges the held altitude. */
class WingPilot {
  constructor(alt) {
    this.alt = alt;
  }

  sticks({ runner, aircraft, controller }) {
    const { step } = runner;
    const pos = aircraft.position;
    if (controller.autoTakeoff || pos.y < 28) return { pitch: 0, roll: 0, yaw: 0, throttle: 0 };
    let goal = step.target;
    if (step.type === 'cover') {
      this.rows ??= lanes({ ...step, d: step.d + 100 }, 50, this.alt).map(([x, , z]) => ({ x, z }));
      // Every second lane first, so the turns are wide enough
      if (!this.sorted) {
        const pairs = Array.from({ length: this.rows.length / 2 }, (_, i) => this.rows.slice(2 * i, 2 * i + 2));
        const order = [0, 2, 1, 3].filter((i) => pairs[i]);
        this.rows = order.flatMap((k, i) => {
          const [p, q] = pairs[k].sort((a, b) => b.z - a.z);
          return i % 2 ? [q, p] : [p, q];
        });
        this.sorted = true;
      }
      if (this.rows.length && Math.hypot(pos.x - this.rows[0].x, pos.z - this.rows[0].z) < 30) this.rows.shift();
      goal = this.rows[0] ?? step.target; // lanes flown: pick up what was missed
    }
    const { yaw } = aircraft.getEulerAngles();
    let err = wrap(Math.atan2(pos.x - goal.x, pos.z - goal.z) - yaw);
    // Too close to turn onto: fly away first, then come back
    if (Math.hypot(pos.x - goal.x, pos.z - goal.z) < 90 && Math.abs(err) > 1) err = 0;
    return {
      pitch: clamp((controller.targetAltitude - this.alt) * 0.5),
      roll: clamp(-err * 1.6) || 0.09,
      yaw: 0,
      throttle: 0,
    };
  }
}

/** Dead-stick landing in FBW mode: line up, keep the speed, flare. */
class GlidePilot {
  sticks({ aircraft }) {
    const pos = aircraft.position;
    const { yaw } = aircraft.getEulerAngles();
    const alt = pos.y - aircraft.groundClearance;
    if (aircraft.isGrounded) return { pitch: 0, roll: 0, yaw: clamp(yaw * 2), throttle: 0 };
    const course = clamp((pos.x + 15) * 0.03, -0.45, 0.45);
    const { vMin, vCruise } = aircraft.spec;
    const speed = aircraft.sensors.airspeed;
    // Too high for the runway ahead: dive the surplus off
    const surplus = clamp((alt * 17 - (pos.z - 290)) / 120, 0, 1.2);
    const want = alt < 5 ? 0.07 : clamp((speed - (vMin + (0.4 + surplus) * (vCruise - vMin))) * 0.03, -0.18, 0.1);
    return { pitch: clamp(-want / 0.42), roll: clamp(-wrap(course - yaw) * 1.5), yaw: 0, throttle: 0 };
  }
}

/** Takes off, flies to the pad on the wing and presses Land close to it. */
class VtolPilot {
  constructor() {
    this.wing = new WingPilot(32);
  }

  sticks(ctx) {
    const { runner, aircraft, controller } = ctx;
    const { step } = runner;
    const still = { pitch: 0, roll: 0, yaw: 0, throttle: 0 };
    if (runner.index !== this.index) {
      this.index = runner.index;
      if (step.type === 'climb') controller.triggerTakeoff(0);
    }
    if (step.type !== 'land' || controller.autoLand) return still;
    const dist = Math.hypot(aircraft.position.x - step.x, aircraft.position.z - step.z);
    if (dist > 110) return this.wing.sticks(ctx);
    controller.triggerLand();
    return still;
  }
}

const pilotFor = (m) =>
  ({
    first: () => new RotorPilot(m, 5),
    inspect: () => new RotorPilot(m, 5),
    race: () => new RotorPilot(m, 11),
    film: () => new RotorPilot(m, 6),
    search: () => new RotorPilot(m, 11),
    spray: () => new RotorPilot(m, 6),
    recon: () => new WingPilot(50),
    glide: () => new GlidePilot(),
    map: () => new WingPilot(45),
    delivery: () => new VtolPilot(),
  })[m.id]();

const RUNS = Number(process.argv[3] ?? 3);
let failed = 0;
for (const mission of MISSIONS.filter((m) => !process.argv[2] || process.argv[2] === 'all' || m.id === process.argv[2])) {
  const times = [];
  const problems = [];
  for (let run = 0; run < RUNS; run++) {
    const craft = aircraftById(mission.craft);
    const aircraft = craft.createPhysics();
    const controller = craft.createController();
    aircraft.setObstacles(OBSTACLES);
    const [speed, dir, turbulence] = mission.wind;
    Object.assign(aircraft, { windSpeed: speed * (1 + run * 0.15), windDirDeg: dir + run * 20, turbulence });
    placeForMission(mission, aircraft, controller);
    const runner = new MissionRunner(mission, { random: rng(20261 + run * 977) });
    const pilot = pilotFor(mission);
    if (mission.start === 'GROUND') controller.triggerTakeoff(0);
    const log = [];
    for (let i = 0; i < 600 / DT && runner.state === 'RUNNING'; i++) {
      const input = pilot.sticks({ runner, aircraft, controller });
      aircraft.step(DT, controller.update(aircraft, input, DT));
      if (runner.update(aircraft, controller, DT)) log.push(runner.time.toFixed(0));
    }
    const p = aircraft.position;
    if (runner.state === 'DONE') times.push(runner.score);
    else problems.push(`${runner.state}/${runner.reason} step ${runner.index} t=${runner.time.toFixed(0)} at ${p.x.toFixed(0)},${p.y.toFixed(0)},${p.z.toFixed(0)} prog=${runner.step?.progress}`);
    if (process.env.LOG) console.log(mission.id, log.join(' '), 'energy', (aircraft.fuelLevel ?? aircraft.batterySoc).toFixed(2));
  }
  const ok = problems.length === 0;
  if (!ok) failed++;
  const worst = Math.max(...times);
  const unit = mission.rank === 'offset' ? 'm' : 's';
  console[ok ? 'log' : 'error'](
    `  [${ok ? 'PASS' : 'FAIL'}] ${mission.id} (${mission.craft}) -> ${times.length}/${RUNS} flown, ` +
      (times.length ? `${Math.min(...times).toFixed(0)}-${worst.toFixed(0)} ${unit}, ${starsFor(mission, worst)} stars (gold ${mission.gold} ${unit})` : '') +
      problems.map((p) => `\n         ${p}`).join('')
  );
}
console.log(`\n  MISSION AUDIT: ${failed ? `${failed} FAILED` : 'ALL FLYABLE'}`);
process.exit(failed ? 1 : 0);
