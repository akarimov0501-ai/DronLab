import * as THREE from 'three';

/**
 * Flies one mission: watches the aircraft, advances through the steps and keeps
 * the clock. No DOM and no meshes, so missions can be flown headless in tests.
 *
 * A step type has init(step, runner) and update(step, ctx) -> true when finished.
 * What the pilot sees comes from: step.progress 0..1, step.hint (key or null)
 * and step.target (Vector3 the guidance arrow points to, or null).
 */

const seg = new THREE.Vector3();
const rel = new THREE.Vector3();
/** Closest distance of the last bit of flight path to a point, so fast aircraft cannot skip a marker. */
function passDistance({ prev, pos }, target) {
  seg.copy(pos).sub(prev);
  const len2 = seg.lengthSq();
  const k = len2 > 0 ? THREE.MathUtils.clamp(rel.copy(target).sub(prev).dot(seg) / len2, 0, 1) : 0;
  return rel.copy(prev).addScaledVector(seg, k).distanceTo(target);
}

/** Collects `ok` time; leaving the conditions costs some of it instead of all. */
function hold(step, ok, dt) {
  step.held = Math.max(0, (step.held ?? 0) + (ok ? dt : -dt * 0.6));
  step.progress = Math.min(1, step.held / step.hold);
  return step.held >= step.hold;
}

const bandHint = (step, alt) => (alt > step.maxAlt ? 'hintTooHigh' : alt < step.minAlt ? 'hintTooLow' : null);
const pointTarget = (step) => (step.target = new THREE.Vector3(...step.at));
const passThrough = {
  init: pointTarget,
  update: (step, ctx) => passDistance(ctx, step.target) < step.r + ctx.margin,
};

export const STEP_TYPES = {
  /** alt: reach this height */
  climb: {
    update(step, { alt }) {
      step.progress = THREE.MathUtils.clamp(alt / step.alt, 0, 1);
      return alt >= step.alt - 0.15;
    },
  },

  /** at, r: fly through a sphere */
  reach: passThrough,

  /** at, r, gate: same, through one of the airfield's hoops */
  gate: passThrough,

  /** at, r, hold: stay there */
  hover: {
    init: pointTarget,
    update(step, { pos, speed, dt }) {
      const inside = pos.distanceTo(step.target) < step.r;
      step.hint = inside && speed > 1.5 ? 'hintSlow' : null;
      return hold(step, inside && speed <= 1.5, dt);
    },
  },

  /** at, r, look [x, z], hold: stay there with the nose on the subject */
  photo: {
    init: pointTarget,
    update(step, { pos, speed, yaw, dt }) {
      const inside = pos.distanceTo(step.target) < step.r;
      const bearing = Math.atan2(pos.x - step.look[0], pos.z - step.look[1]);
      const aimed = Math.cos(bearing - yaw) > 0.94; // within 20 deg
      step.hint = !inside ? null : !aimed ? 'hintAim' : speed > 1.5 ? 'hintSlow' : null;
      return hold(step, inside && aimed && speed <= 1.5, dt);
    },
  },

  /** x, z, r, minAlt, maxAlt, hold: stay inside a cylinder */
  orbit: {
    init: (step) => (step.target = new THREE.Vector3(step.x, (step.minAlt + step.maxAlt) / 2, step.z)),
    update(step, { pos, alt, dt }) {
      const inside = Math.hypot(pos.x - step.x, pos.z - step.z) < step.r;
      step.hint = inside ? bandHint(step, alt) : null;
      return hold(step, inside && !step.hint, dt);
    },
  },

  /**
   * x, z, w, d, cell: field split into cells; one counts once the aircraft passes within `reach`
   * inside the height band. share: part that has to be done. drain: the payload empties with it
   */
  cover: {
    init(step) {
      step.cols = Math.round(step.w / step.cell);
      step.rows = Math.round(step.d / step.cell);
      step.cells = new Uint8Array(step.cols * step.rows);
      step.done = 0;
      step.working = false;
      step.target = new THREE.Vector3(step.x, (step.minAlt + step.maxAlt) / 2, step.z);
    },
    update(step, { pos, alt, aircraft, payload }) {
      const { cols, rows, cell, cells } = step;
      const x0 = step.x - step.w / 2 + cell / 2;
      const z0 = step.z - step.d / 2 + cell / 2;
      const over = Math.abs(pos.x - step.x) < step.w / 2 && Math.abs(pos.z - step.z) < step.d / 2;
      step.hint = over ? bandHint(step, alt) : null;
      step.working = over && !step.hint;
      let nearest = Infinity;
      let added = 0;
      for (let i = 0; i < cells.length; i++) {
        if (cells[i]) continue;
        const cx = x0 + (i % cols) * cell;
        const cz = z0 + Math.floor(i / cols) * cell;
        const dist = Math.hypot(pos.x - cx, pos.z - cz);
        if (step.working && dist < step.reach) {
          cells[i] = 1;
          added++;
        } else if (dist < nearest) {
          nearest = dist;
          step.target.x = cx;
          step.target.z = cz;
        }
      }
      if (added) {
        step.done += added;
        if (step.drain) aircraft.setPayload(1.4 * payload * (1 - step.done / (cols * rows)), 0, 0);
      }
      step.progress = Math.min(1, step.done / (cols * rows * step.share));
      return step.progress >= 1;
    },
  },

  /** areas: one hidden person in each; r, maxAlt: how close the camera has to get */
  find: {
    init(step, { random }) {
      step.people = step.areas.map((a) => ({
        x: a.x + (random() - 0.5) * a.w,
        z: a.z + (random() - 0.5) * a.d,
        found: false,
      }));
      step.signal = 0;
      step.target = null;
    },
    update(step, { pos, alt }) {
      let nearest = Infinity;
      for (const p of step.people) {
        if (p.found) continue;
        const dist = Math.hypot(pos.x - p.x, pos.z - p.z);
        if (dist < step.r && alt < step.maxAlt) p.found = true;
        else nearest = Math.min(nearest, dist);
      }
      step.hint = nearest < step.r && alt >= step.maxAlt ? 'hintTooHigh' : null;
      const found = step.people.filter((p) => p.found).length;
      step.signal = nearest === Infinity ? 1 : THREE.MathUtils.clamp(1 - (nearest - step.r) / 130, 0, 1);
      step.progress = found / step.people.length;
      return found === step.people.length;
    },
  },

  /** x, z and r (circle) or w, d (box): stand still there. strict: anywhere else is a failure. mark [x, z]: ideal spot. unload: drops the payload */
  land: {
    init: (step) => (step.target = new THREE.Vector3(step.x, 0, step.z)),
    update(step, { pos, alt, speed, aircraft, dt, runner }) {
      const dx = Math.abs(pos.x - step.x);
      const dz = Math.abs(pos.z - step.z);
      const inside = step.r ? Math.hypot(dx, dz) < step.r : dx < step.w / 2 && dz < step.d / 2;
      const down = aircraft.isGrounded && alt < 0.5 && speed < 0.6;
      step.hint = down && !inside ? 'hintOffPad' : null;
      if (down && !inside && step.strict) runner.fail('missed');
      step.still = down && inside ? (step.still ?? 0) + dt : 0;
      if (step.still < 0.8) return false;
      if (step.mark) runner.offset = Math.hypot(pos.x - step.mark[0], pos.z - step.mark[1]);
      if (step.unload) aircraft.setPayload(0, 0, 0);
      return true;
    },
  },
};

export class MissionRunner {
  constructor(plan, { random = Math.random } = {}) {
    this.plan = plan;
    this.random = random;
    this.payload = plan.payload ?? 0;
    this.steps = plan.steps.map((s) => ({ ...s, progress: null, hint: null, target: null }));
    this.steps.forEach((s) => STEP_TYPES[s.type].init?.(s, this));
    this.index = 0;
    this.time = 0;
    this.flying = plan.start === 'AIR';
    this.state = 'RUNNING'; // 'RUNNING' | 'DONE' | 'FAILED'
    this.reason = null; // 'crash' | 'energy' | 'missed'
    this.prev = null;
  }

  get step() {
    return this.steps[this.index] ?? null;
  }

  /** Lower is better; compared with plan.gold / silver. */
  get score() {
    return this.plan.rank === 'offset' ? this.offset : this.time;
  }

  fail(reason) {
    if (this.state !== 'RUNNING') return;
    this.state = 'FAILED';
    this.reason = reason;
  }

  /** @returns {'STEP'|'DONE'|'FAILED'|null} what just happened */
  update(aircraft, controller, dt) {
    if (this.state !== 'RUNNING') return null;
    const pos = aircraft.position;
    this.prev ??= pos.clone();
    // The clock starts when the aircraft leaves the ground
    this.flying ||= !aircraft.isGrounded;
    if (this.flying) this.time += dt;
    if (this.plan.engineOut) aircraft.engineHealth = 0; // refuelling does not bring it back

    if (aircraft.crashed) this.fail('crash');
    else if ((aircraft.fuelLevel ?? aircraft.batterySoc) < 0.005) this.fail('energy');
    if (this.state === 'FAILED') return 'FAILED';

    const { step } = this;
    const finished = STEP_TYPES[step.type].update(step, {
      pos,
      prev: this.prev,
      alt: Math.max(0, pos.y - aircraft.groundClearance),
      speed: aircraft.velocity.length(),
      yaw: aircraft.getEulerAngles().yaw,
      margin: (aircraft.spec.wingspan ?? 0) / 2,
      payload: this.payload,
      runner: this,
      aircraft,
      dt,
    });
    this.prev.copy(pos);
    if (this.state === 'FAILED') return 'FAILED';

    // A quadplane's auto-landing goes to whatever pad comes next
    const pad = this.steps.slice(this.index).find((s) => s.type === 'land');
    if (controller.pad && pad) controller.pad.set(pad.x, 0, pad.z);

    if (!finished) return null;
    this.index++;
    if (this.step) return 'STEP';
    this.state = 'DONE';
    return 'DONE';
  }
}
