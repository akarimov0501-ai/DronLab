/**
 * Two on-screen thumb sticks (RC "Mode 2", the same mapping as the gamepad):
 *   left  = throttle (up/down) + yaw (left/right)
 *   right = pitch (up = forward) + roll (left/right)
 * Both spring back to centre, so releasing the screen releases the controls.
 */
const DEADZONE = 0.08;
// Softens the centre for fine corrections while keeping full deflection at the rim
const shape = (v) => (Math.abs(v) < DEADZONE ? 0 : v * (0.45 + 0.55 * Math.abs(v)));

export class TouchSticks {
  /** @param {(axes: {pitch?:number, roll?:number, yaw?:number, throttle?:number}) => void} onAxes */
  constructor(root, onAxes) {
    this.sticks = [
      this._bind(root.querySelector('[data-stick="left"]'), (x, y) => onAxes({ yaw: x, throttle: y })),
      this._bind(root.querySelector('[data-stick="right"]'), (x, y) => onAxes({ roll: x, pitch: y })),
    ];
    window.addEventListener('blur', () => this.release());
  }

  _bind(el, emit) {
    const knob = el.querySelector('.stick-knob');
    let pointer = null;

    const move = (e) => {
      const box = el.getBoundingClientRect();
      const reach = box.width * 0.36;
      let x = (e.clientX - box.left - box.width / 2) / reach;
      let y = (e.clientY - box.top - box.height / 2) / reach;
      const len = Math.hypot(x, y);
      if (len > 1) {
        x /= len;
        y /= len;
      }
      knob.style.transform = `translate(${x * reach}px, ${y * reach}px)`;
      emit(shape(x), shape(-y));
    };
    const release = () => {
      pointer = null;
      el.classList.remove('active');
      knob.style.transform = '';
      emit(0, 0);
    };

    el.addEventListener('pointerdown', (e) => {
      if (pointer !== null) return;
      e.preventDefault();
      pointer = e.pointerId;
      el.setPointerCapture(pointer);
      el.classList.add('active');
      move(e);
    });
    el.addEventListener('pointermove', (e) => e.pointerId === pointer && move(e));
    for (const type of ['pointerup', 'pointercancel', 'lostpointercapture']) {
      el.addEventListener(type, (e) => e.pointerId === pointer && release());
    }
    // iOS long-press would otherwise open the callout / magnifier
    el.addEventListener('contextmenu', (e) => e.preventDefault());
    return { release };
  }

  release() {
    this.sticks.forEach((s) => s.release());
  }
}
