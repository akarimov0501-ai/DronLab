import { GeminiPilot } from '../ai/geminiPilot.js';
import { t } from './i18n.js';

const KEY = 'dronlab_gemini_key';
const readKey = () => {
  try {
    return localStorage.getItem(KEY) ?? '';
  } catch {
    return '';
  }
};

const el = (tag, className, text = '') => Object.assign(document.createElement(tag), { className, textContent: text });

/** One line describing a tool call, e.g. "Uchmoqda: x 10, z -20, 8 m". */
function callText(name, a = {}) {
  const n = (v) => (typeof v === 'number' ? Math.round(v) : v);
  const parts = {
    takeoff: [a.altitude != null && `${n(a.altitude)} m`],
    fly_to: [`x ${n(a.x)}, z ${n(a.z)}`, `${n(a.altitude)} m`, a.heading != null && `${n(a.heading)}°`],
    look: [a.heading != null && `${n(a.heading)}°`, a.tilt != null && `↕ ${n(a.tilt)}°`],
  }[name]?.filter(Boolean);
  return t(`aiDo_${name}`) + (parts?.length ? `: ${parts.join(', ')}` : '');
}

/** Chat with the AI pilot: key form, orders, and what the model sees and does. */
export class AiPanel {
  /**
   * @param canFly () => boolean, is a multirotor active
   * @param createTools (sleep) => FlightTools for the active aircraft
   * @param onStop hover where the drone is
   * @param onSwitch change to an aircraft the AI can fly
   */
  constructor({ canFly, createTools, onStop, onSwitch }) {
    Object.assign(this, { canFly, createTools, onStop });
    const get = (id) => document.getElementById(id);
    this.keyForm = get('ai-key-form');
    this.keyInput = get('ai-key');
    this.chat = get('ai-chat');
    this.log = get('ai-log');
    this.view = get('ai-view');
    this.form = get('ai-form');
    this.input = get('ai-input');
    this.send = get('ai-send');
    this.examples = get('ai-examples');
    this.switchBox = get('ai-switch');
    this.pilot = new GeminiPilot();
    this.abort = null; // AbortController while an order is carried out
    this.editingKey = !readKey();

    this.keyForm.addEventListener('submit', (e) => {
      e.preventDefault();
      this.saveKey(this.keyInput.value.trim());
    });
    get('ai-key-change').addEventListener('click', () => {
      this.stop();
      this.editingKey = true;
      this.render();
      this.keyInput.focus();
    });
    this.form.addEventListener('submit', (e) => {
      e.preventDefault();
      if (this.abort) this.stop();
      else this.order(this.input.value.trim());
    });
    this.input.addEventListener('keydown', (e) => {
      if (e.key !== 'Enter' || e.shiftKey || e.isComposing) return;
      e.preventDefault();
      if (!this.abort) this.order(this.input.value.trim());
    });
    this.examples.addEventListener('click', (e) => {
      if (e.target.closest('button')) this.order(e.target.closest('button').textContent);
    });
    get('ai-switch-btn').addEventListener('click', onSwitch);
    this.render();
  }

  /** An empty key deletes the saved one. */
  saveKey(key) {
    try {
      if (key) localStorage.setItem(KEY, key);
      else localStorage.removeItem(KEY);
    } catch {
      // storage blocked: the key lasts until the page is closed
    }
    this.key = key;
    this.keyInput.value = '';
    this.editingKey = !key;
    this.render();
  }

  /** Redraws the fixed parts; called on language and aircraft changes too. */
  render() {
    const ready = this.canFly();
    this.keyForm.classList.toggle('hidden', !this.editingKey);
    this.chat.classList.toggle('hidden', this.editingKey);
    this.switchBox.classList.toggle('hidden', ready);
    this.form.classList.toggle('hidden', !ready);
    this.examples.classList.toggle('hidden', !ready || this.log.childElementCount > 0);
    this.examples.replaceChildren(...[1, 2, 3].map((i) => Object.assign(el('button', 'btn', t(`aiExample${i}`)), { type: 'button' })));
    this.input.placeholder = t('aiPlaceholder');
    this.input.setAttribute('aria-label', t('aiPlaceholder'));
    this.send.textContent = t(this.abort ? 'aiStop' : 'aiSend');
    this.send.classList.toggle('btn-warn', Boolean(this.abort));
  }

  add(kind, text) {
    const line = el('p', `ai-${kind}`, text);
    this.log.append(line);
    this.log.scrollTop = this.log.scrollHeight;
    return line;
  }

  /** The pilot, the Stop button or another command takes over: the drone stays where it is. */
  stop() {
    if (!this.abort) return;
    this.abort.abort();
    this.abort = null;
    this.onStop();
    this.add('note', t('aiStopped'));
    this.render();
  }

  async order(text) {
    if (!text || this.abort || !this.canFly()) return;
    const abort = (this.abort = new AbortController());
    const { signal } = abort;
    this.input.value = '';
    this.add('user', text);
    this.render();
    const sleep = () =>
      new Promise((resolve, reject) => setTimeout(() => (signal.aborted ? reject(signal.reason) : resolve()), 100));
    let step = null;
    try {
      const answer = await this.pilot.run(text, {
        key: this.key ?? readKey(),
        tools: this.createTools(sleep),
        signal,
        onEvent: ({ type, data, text: said, name, args, response }) => {
          if (type === 'photo') {
            this.view.src = `data:image/jpeg;base64,${data}`;
            this.view.classList.remove('hidden');
          }
          if (type === 'say') this.add('model', said);
          if (type === 'call') step = this.add('step', callText(name, args));
          if (type === 'result') {
            step.classList.add(response.ok ? 'done' : 'failed');
            if (!response.ok) step.title = response.error;
          }
        },
      });
      this.add('model', answer || t('aiNoWords'));
    } catch (e) {
      if (signal.aborted) return;
      this.onStop();
      this.add('error', `${t(`aiErr_${e.kind ?? 'other'}`)} ${e.message}`);
      if (!e.kind) console.error(e);
    } finally {
      if (this.abort === abort) this.abort = null;
      this.render();
    }
  }
}
