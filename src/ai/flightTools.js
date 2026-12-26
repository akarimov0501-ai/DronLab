/**
 * What the AI pilot is allowed to do with a multirotor. The model only picks a
 * tool; the flight itself is done by the flight controller, and every request is
 * checked here first. No DOM, so it can be flown headless in tests.
 *
 * World frame: x = metres east, z = metres south, heading 0 = north, 90 = east.
 */
export const LIMITS = { minAlt: 1.5, maxAlt: 80, range: 200, clearance: 2 };

const RAD = Math.PI / 180;
const round = (v, digits = 1) => Number(v.toFixed(digits));
const headingOf = (yaw) => (round(-yaw / RAD, 0) + 360) % 360;

const number = (description) => ({ type: 'NUMBER', description });
const tool = (name, description, properties = {}, required = []) => ({
  name,
  description,
  ...(Object.keys(properties).length && { parameters: { type: 'OBJECT', properties, required } }),
});

export const TOOL_DECLARATIONS = [
  tool('takeoff', 'Take off from the ground and climb straight up. Returns when hovering.', {
    altitude: number('Metres above ground, default 5'),
  }),
  tool(
    'fly_to',
    'Fly in a straight line to a point and hover there. Returns on arrival. Refused if a building is in the way.',
    {
      x: number('Metres east of the helipad (negative = west)'),
      z: number('Metres south of the helipad (negative = north)'),
      altitude: number('Metres above ground'),
      heading: number('Nose direction on the way and on arrival, degrees: 0 north, 90 east. Default: unchanged'),
    },
    ['x', 'z', 'altitude']
  ),
  tool('look', 'Point the camera and take a new photo without moving away.', {
    heading: number('Turn the nose to this heading in degrees. Default: unchanged'),
    tilt: number('Camera tilt in degrees: 0 = horizon, -90 = straight down. Default: unchanged'),
  }),
  tool(
    'measure_point',
    'Laser rangefinder: world position of whatever is at a point of the LATEST photo.',
    {
      y: number('Row, 0 (top) to 1000 (bottom)'),
      x: number('Column, 0 (left) to 1000 (right)'),
    },
    ['y', 'x']
  ),
  tool('land', 'Land straight down at the current position. Returns when on the ground.'),
];

class Refused extends Error {}

/** Finite number inside [min, max], or a refusal the model can read and correct. */
function need(name, value, min, max, fallback) {
  const v = value ?? fallback;
  if (typeof v !== 'number' || !Number.isFinite(v)) throw new Refused(`${name} must be a number`);
  if (v < min || v > max) throw new Refused(`${name} must be between ${min} and ${max}`);
  return v;
}

/** Does the segment a-b enter the box grown by `margin`? Seen from above. */
function crosses(a, b, box, margin) {
  let t0 = 0;
  let t1 = 1;
  for (const [from, to, centre, size] of [
    [a.x, b.x, box.x, box.w],
    [a.z, b.z, box.z, box.d],
  ]) {
    const lo = centre - size / 2 - margin - from;
    const hi = centre + size / 2 + margin - from;
    const d = to - from;
    if (Math.abs(d) < 1e-6) {
      if (lo > 0 || hi < 0) return false;
      continue;
    }
    t0 = Math.max(t0, Math.min(lo / d, hi / d));
    t1 = Math.min(t1, Math.max(lo / d, hi / d));
  }
  return t0 <= t1;
}

export class FlightTools {
  /**
   * @param aircraft DronePhysics
   * @param controller FlightController
   * @param camera {{photo(tilt): string, measure(u, v): {point, distance}|null}}
   * @param mission () => object|null, current objective for the model
   * @param sleep resolves after a moment of flying; rejects once the run is stopped
   */
  constructor({ aircraft, controller, camera, mission = () => null, sleep }) {
    Object.assign(this, { aircraft, controller, camera, mission, sleep });
    this.tilt = -20;
  }

  get altitude() {
    return Math.max(0, this.aircraft.position.y - this.aircraft.groundClearance);
  }

  state() {
    const { position, velocity, batterySoc, isGrounded, crashed } = this.aircraft;
    const mission = this.mission();
    return {
      x: round(position.x),
      z: round(position.z),
      altitude: round(this.altitude),
      heading: headingOf(this.aircraft.getEulerAngles().yaw),
      speed: round(velocity.length()),
      battery_percent: round(batterySoc * 100, 0),
      on_ground: isGrounded,
      ...(crashed && { crashed }),
      camera_tilt: this.tilt,
      ...(mission && { mission }),
    };
  }

  photo() {
    return this.camera.photo(this.tilt);
  }

  /** Runs one tool call. Refusals and failures are results for the model, not exceptions. */
  async run(name, args = {}) {
    try {
      const action = { takeoff: this.takeoff, fly_to: this.flyTo, look: this.look, measure_point: this.measure, land: this.land }[name];
      if (!action) throw new Refused(`unknown tool ${name}`);
      if (this.aircraft.crashed) throw new Refused('the drone has crashed; only the user can reset it');
      return { ok: true, ...(await action.call(this, args)), state: this.state() };
    } catch (e) {
      if (!(e instanceof Refused)) throw e;
      return { ok: false, error: e.message, state: this.state() };
    }
  }

  /** Waits for `done()`, at most `limit` seconds of simulated time. */
  async until(done, limit, what) {
    const { aircraft } = this;
    const start = aircraft.simTime;
    while (!done()) {
      await this.sleep();
      if (aircraft.crashed) throw new Refused('the drone crashed');
      if (aircraft.simTime - start > limit) throw new Refused(`${what} is taking too long; check the state (wind, weight, a failed motor or low battery?)`);
    }
  }

  flying() {
    if (this.aircraft.isGrounded) throw new Refused('on the ground: take off first');
  }

  /** Refuses a straight flight that would meet a building. */
  checkPath(to, altitude) {
    const { position: from, obstacles, spec } = this.aircraft;
    const low = Math.min(this.altitude, altitude);
    for (const box of obstacles) {
      const roof = box.h + LIMITS.clearance + spec.bodyRadius;
      const wide = spec.bodyRadius + LIMITS.clearance;
      // Already beside a wall: only going into it is wrong, moving away is fine
      const margin = crosses(from, from, box, wide) ? spec.bodyRadius + 0.5 : wide;
      if (low >= roof || !crosses(from, to, box, margin)) continue;
      const clear = Math.ceil(roof);
      throw new Refused(
        `a building (centre x ${box.x}, z ${box.z}, ${box.w} x ${box.d} m, ${box.h} m high) is in the way. ` +
          `Go round it, or climb to ${clear} m where you are, cross at ${clear} m or more, then descend`
      );
    }
  }

  async takeoff({ altitude }) {
    const { aircraft, controller } = this;
    const alt = need('altitude', altitude, 2, LIMITS.maxAlt, 5);
    if (!aircraft.isGrounded) throw new Refused('already flying: use fly_to to change altitude');
    controller.triggerTakeoff(this.altitude);
    controller.targetAltitude = alt;
    await this.until(() => Math.abs(this.altitude - alt) < 0.4 && Math.abs(aircraft.velocity.y) < 0.4, alt * 2 + 15, 'takeoff');
  }

  async flyTo({ x, z, altitude, heading }) {
    const to = { x: need('x', x, -LIMITS.range, LIMITS.range), z: need('z', z, -LIMITS.range, LIMITS.range) };
    const alt = need('altitude', altitude, LIMITS.minAlt, LIMITS.maxAlt);
    this.flying();
    this.checkPath(to, alt);
    await this.goTo(to, alt, heading);
  }

  async look({ heading, tilt }) {
    const newTilt = need('tilt', tilt, -90, 30, this.tilt);
    if (heading != null) {
      this.flying();
      const { x, z } = this.controller.activeWaypoint ?? this.aircraft.position;
      await this.goTo({ x, z }, this.controller.targetAltitude, heading);
    }
    this.tilt = newTilt;
  }

  async goTo({ x, z }, alt, heading) {
    const { aircraft, controller } = this;
    const yaw = aircraft.getEulerAngles().yaw;
    const goal = heading == null ? controller.goalYaw ?? yaw : -need('heading', heading, -360, 360) * RAD;
    const distance = () => Math.hypot(x - aircraft.position.x, z - aircraft.position.z);
    const turn = () => Math.abs(Math.sin((goal - aircraft.getEulerAngles().yaw) / 2));
    controller.goTo(x, z, alt, goal);
    await this.until(
      () => distance() < 1.2 && Math.abs(this.altitude - alt) < 0.5 && turn() < 0.04 && aircraft.velocity.length() < 0.8,
      distance() / 2 + Math.abs(this.altitude - alt) + 20,
      'the flight'
    );
  }

  measure({ y, x }) {
    const hit = this.camera.measure(need('x', x, 0, 1000) / 1000, need('y', y, 0, 1000) / 1000);
    if (!hit) throw new Refused('nothing there, that is sky');
    const { point, distance } = hit;
    return { point: { x: round(point.x), z: round(point.z), height: round(Math.max(0, point.y)) }, distance: round(distance) };
  }

  async land() {
    const { aircraft, controller } = this;
    this.flying();
    const { bodyRadius } = aircraft.spec;
    if (aircraft.obstacles.some((box) => crosses(aircraft.position, aircraft.position, box, bodyRadius + 0.5))) {
      throw new Refused('there is a building right below or beside: fly to open ground first');
    }
    controller.triggerLand();
    await this.until(() => aircraft.isGrounded && !controller.autoLand, this.altitude * 1.5 + 20, 'landing');
  }
}
