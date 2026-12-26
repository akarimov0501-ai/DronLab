import { TOOL_DECLARATIONS } from './flightTools.js';

/**
 * Lets Gemini Robotics-ER fly: sends the user's order, a photo and the state,
 * runs the tools the model asks for and repeats until it answers in words.
 * The API key is the user's own and goes only to Google.
 */
export const MODEL = 'gemini-robotics-er-2-preview';
const URL = `https://generativelanguage.googleapis.com/v1beta/models/${MODEL}:generateContent`;

const MAX_ROUNDS = 40; // tool rounds per order
const KEEP_ORDERS = 4; // earlier orders the model remembers
const KEEP_PHOTOS = 3; // older photos are dropped from the request

const INSTRUCTIONS = `You are the pilot of a multirotor drone in a flight simulator. Carry out the user's order with the tools.

World frame: the origin is the helipad. x = metres east, z = metres SOUTH, so north is negative z. Heading: 0 north, 90 east, 180 south, 270 west. Altitude is above ground.
With heading h, "forward" is direction (x: sin h, z: -cos h) and "right" is (x: cos h, z: sin h).

- After each step you get the current state and a new photo from the camera: level, facing the drone's heading, 60 degrees vertical and 75 degrees horizontal field of view, tilt as in state.camera_tilt.
- To go to something you see, find it in the photo, call measure_point on it, then fly near that position. Never guess distances from the photo.
- To search, climb, look around with different headings and tilts, and move on.
- Keep at least 4 m from walls. If a tool refuses, read the reason and choose another way; do not repeat the same call.
- If the state has a mission, "task" is the current objective and "target" its position.
- Do only what was asked, then stop calling tools and answer. Do not land unless asked.
- Report only what you saw or did. If you did not find something or could not finish, say so.
- Answer in the language of the user's order, in one to three short plain sentences.`;

export class GeminiError extends Error {
  /** @param kind 'key' | 'quota' | 'model' | 'network' | 'other' */
  constructor(kind, message) {
    super(message);
    this.kind = kind;
  }
}

const pause = (ms, signal) =>
  new Promise((resolve, reject) => {
    signal.throwIfAborted();
    const timer = setTimeout(resolve, ms);
    signal.addEventListener('abort', () => (clearTimeout(timer), reject(signal.reason)), { once: true });
  });

function errorOf(status, message) {
  if (status === 401 || status === 403 || /api key/i.test(message)) return new GeminiError('key', message);
  if (status === 429) return new GeminiError('quota', message);
  if (status === 404) return new GeminiError('model', message);
  return new GeminiError('other', message);
}

export class GeminiPilot {
  constructor({ fetch = (...args) => globalThis.fetch(...args) } = {}) {
    this.fetch = fetch;
    this.orders = []; // finished orders, each a list of API contents
  }

  forget() {
    this.orders = [];
  }

  /**
   * @param onEvent ({type: 'photo'|'say'|'call'|'result', ...}) progress for the UI
   * @returns {Promise<string>} the model's final answer
   */
  async run(order, { key, tools, signal, onEvent = () => {} }) {
    const photoPart = () => {
      const data = tools.photo();
      onEvent({ type: 'photo', data });
      return { inlineData: { mimeType: 'image/jpeg', data } };
    };
    const turns = [
      { role: 'user', parts: [{ text: `${order}\n\nState: ${JSON.stringify(tools.state())}` }, photoPart()] },
    ];
    for (let round = 0; round < MAX_ROUNDS; round++) {
      const content = await this.ask(key, turns, signal);
      turns.push(content); // unchanged: it carries the model's thought signatures
      const text = content.parts.filter((p) => p.text && !p.thought).map((p) => p.text).join('').trim();
      const calls = content.parts.filter((p) => p.functionCall).map((p) => p.functionCall);
      if (!calls.length) {
        this.orders = [...this.orders, turns].slice(-KEEP_ORDERS);
        return text;
      }
      if (text) onEvent({ type: 'say', text });

      const parts = [];
      let failed = false;
      for (const { id, name, args } of calls) {
        signal.throwIfAborted();
        onEvent({ type: 'call', name, args });
        const response = failed ? { ok: false, error: 'skipped: the previous call failed' } : await tools.run(name, args);
        failed ||= !response.ok;
        onEvent({ type: 'result', name, response });
        parts.push({ functionResponse: { ...(id && { id }), name, response } });
      }
      turns.push({ role: 'user', parts: [...parts, photoPart()] });
    }
    throw new GeminiError('other', `no answer after ${MAX_ROUNDS} steps`);
  }

  async ask(key, turns, signal) {
    const body = JSON.stringify({
      systemInstruction: { parts: [{ text: INSTRUCTIONS }] },
      contents: withoutOldPhotos([...this.orders.flat(), ...turns]),
      tools: [{ functionDeclarations: TOOL_DECLARATIONS }],
    });
    for (let attempt = 0; ; attempt++) {
      let res;
      let data;
      try {
        res = await this.fetch(URL, {
          method: 'POST',
          headers: { 'Content-Type': 'application/json', 'x-goog-api-key': key },
          body,
          signal,
        });
        data = await res.json();
      } catch (e) {
        signal.throwIfAborted();
        throw new GeminiError('network', e.message);
      }
      if (res.ok) {
        const candidate = data.candidates?.[0];
        if (candidate?.content?.parts?.length) return candidate.content;
        throw new GeminiError('other', `empty answer (${data.promptFeedback?.blockReason ?? candidate?.finishReason ?? 'no reason given'})`);
      }
      if (res.status < 500 || attempt === 2) throw errorOf(res.status, data.error?.message ?? `HTTP ${res.status}`);
      await pause(1500 * 2 ** attempt, signal); // overloaded: try again
    }
  }
}

function withoutOldPhotos(contents) {
  let left = KEEP_PHOTOS;
  return [...contents]
    .reverse()
    .map((c) => ({ ...c, parts: c.parts.map((p) => (p.inlineData && left-- <= 0 ? { text: '[older photo removed]' } : p)) }))
    .reverse();
}
