/**
 * Flies the AI pilot's tools headless in every multirotor, and runs the model
 * loop against scripted replies. The real model is not called here.
 */
import { AIRCRAFT, aircraftById } from '../src/aircraft.js';
import { BUILDINGS, OBSTACLES } from '../src/world.js';
import { FlightTools } from '../src/ai/flightTools.js';
import { GeminiPilot } from '../src/ai/geminiPilot.js';

const DT = 1 / 240;
const IDLE = { pitch: 0, roll: 0, yaw: 0, throttle: 0 };
let failed = 0;
function check(name, ok, detail = '') {
  if (!ok) failed++;
  console[ok ? 'log' : 'error'](`  [${ok ? 'PASS' : 'FAIL'}] ${name}${detail && ` -> ${detail}`}`);
}

function setup(id, { wind = [0, 0, 0], payload = 0 } = {}) {
  const craft = aircraftById(id);
  const aircraft = craft.createPhysics();
  const controller = craft.createController();
  aircraft.setObstacles(OBSTACLES);
  aircraft.setPayload(payload, 0, 0);
  Object.assign(aircraft, { windSpeed: wind[0], windDirDeg: wind[1], turbulence: wind[2] });
  const sim = { input: IDLE };
  const tools = new FlightTools({
    aircraft,
    controller,
    camera: { photo: () => 'JPEG', measure: () => null },
    sleep: async () => {
      for (let i = 0; i < 24; i++) aircraft.step(DT, controller.update(aircraft, sim.input, DT));
    },
  });
  return { aircraft, controller, tools, sim };
}

console.log('\n  AI PILOT AUDIT\n');

for (const { id } of AIRCRAFT.filter((a) => a.family === 'MULTI')) {
  for (const wind of [[0, 0, 0], [5, 45, 0.3]]) {
    const { aircraft, tools } = setup(id, { wind, payload: 0.5 });
    const log = [];
    const calls = [
      ['takeoff', { altitude: 6 }],
      ['fly_to', { x: 8, z: -14, altitude: 30, heading: 90 }],
      ['look', { heading: 200, tilt: -60 }],
      ['fly_to', { x: -60, z: 60, altitude: 20 }],
      ['fly_to', { x: 0, z: 0, altitude: 5, heading: 0 }],
      ['land', {}],
    ];
    for (const [name, args] of calls) {
      const r = await tools.run(name, args);
      if (!r.ok) log.push(`${name}: ${r.error}`);
      if (name === 'look' && Math.abs(r.state.heading - 200) > 6) log.push(`heading ${r.state.heading}`);
    }
    const off = Math.hypot(aircraft.position.x, aircraft.position.z);
    if (off > 2) log.push(`landed ${off.toFixed(1)} m off`);
    check(`${id}, wind ${wind[0]} m/s: take off, fly, look, land`, !log.length && aircraft.isGrounded, log.join('; ') || `${aircraft.simTime.toFixed(0)} s, ${off.toFixed(1)} m off the pad`);
  }
}

{
  const { aircraft, tools } = setup('QUADCOPTER');
  const refused = async (name, args) => !(await tools.run(name, args)).ok;
  check('refuses to fly from the ground', await refused('fly_to', { x: 5, z: 5, altitude: 5 }));
  await tools.run('takeoff', {});
  const before = aircraft.position.clone();
  const tower = BUILDINGS[3];
  check('refuses a path through a building', await refused('fly_to', { x: 0, z: -80, altitude: 10 }));
  check('refuses a point inside a building', await refused('fly_to', { x: tower.x, z: tower.z, altitude: 10 }));
  check('refuses bad numbers', (await refused('fly_to', { x: 'north', z: 0, altitude: 5 })) && (await refused('fly_to', { x: 0, z: 0, altitude: 500 })) && (await refused('fly_to', { x: NaN, z: 0, altitude: 5 })));
  check('refuses unknown tools', await refused('shoot', {}));
  check('did not move meanwhile', aircraft.position.distanceTo(before) < 0.3);
  await tools.run('fly_to', { x: 0, z: 0, altitude: 30 });
  const over = await tools.run('fly_to', { x: 0, z: -80, altitude: 30 });
  check('crosses above the building once high enough', over.ok && !aircraft.crashed, over.error);
  await tools.run('fly_to', { x: 0, z: -50, altitude: 30 });
  check('refuses to land on a roof', await refused('land', {}));
}

{
  const { aircraft, controller, tools, sim } = setup('QUADCOPTER');
  await tools.run('takeoff', {});
  controller.goTo(40, 40, 10, 0);
  await tools.sleep();
  sim.input = { ...IDLE, roll: 0.6 };
  await tools.sleep();
  check('a stick input takes over', controller.activeTest === null);
  sim.input = IDLE;
  controller.goTo(40, 40, 10, 0);
  for (let i = 0; i < 20; i++) await tools.sleep();
  controller.holdPosition(aircraft);
  for (let i = 0; i < 40; i++) await tools.sleep();
  check('stop leaves it hovering', aircraft.velocity.length() < 0.3 && !aircraft.isGrounded);
}

{
  const { aircraft, tools } = setup('QUADCOPTER');
  const call = (name, args, id) => ({ functionCall: { name, args, id }, thoughtSignature: 'sig' });
  const replies = [
    [{ text: 'Going up.' }, call('takeoff', { altitude: 5 }, 'a')],
    [call('fly_to', { x: 0, z: -80, altitude: 5 }, 'b'), call('land', {}, 'c')],
    [call('land', {}, 'd')],
    [{ text: 'Landed.' }],
  ];
  const sent = [];
  let busy = true;
  const pilot = new GeminiPilot({
    fetch: async (url, { body, headers }) => {
      if (busy) return (busy = false), { ok: false, status: 503, json: async () => ({ error: { message: 'overloaded' } }) };
      sent.push({ url, headers, body: JSON.parse(body) });
      return { ok: true, status: 200, json: async () => ({ candidates: [{ content: { role: 'model', parts: replies[sent.length - 1] } }] }) };
    },
  });
  const run = (extra) => pilot.run('Up and down', { key: 'K', tools, signal: new AbortController().signal, ...extra });
  const answer = await run();
  const last = sent.at(-1).body.contents;
  const responses = last[4].parts.filter((p) => p.functionResponse).map((p) => p.functionResponse);
  check('model loop: retries, runs tools, ends with words', answer === 'Landed.' && aircraft.isGrounded && sent.length === 4);
  check('every call gets its answer, calls after a failure are skipped', responses.map((r) => r.id).join() === 'b,c' && responses.every((r) => !r.response.ok) && /building/.test(responses[0].response.error));
  check('thought signatures go back unchanged', last[1].parts[1].thoughtSignature === 'sig');
  check('only the latest photos are sent', last.flatMap((c) => c.parts).filter((p) => p.inlineData).length === 3);
  check('the key is in the header, not in the URL', sent[0].headers['x-goog-api-key'] === 'K' && !sent[0].url.includes('K='));

  const kindOf = async (status, message) => {
    pilot.fetch = async () => ({ ok: false, status, json: async () => ({ error: { message } }) });
    return run().catch((e) => e.kind);
  };
  check('errors are told apart', (await kindOf(400, 'API key not valid')) === 'key' && (await kindOf(429, 'x')) === 'quota' && (await kindOf(404, 'x')) === 'model');
}

console.log(`\n  AI PILOT AUDIT: ${failed ? `${failed} FAILED` : 'ALL PASSED'}`);
process.exit(failed ? 1 : 0);
