/**
 * Keyboard & Gamepad Input Manager
 * Smoothly filters digital key presses into analog-like stick deflections [-1..1]
 */
export class InputManager {
  constructor(callbacks) {
    this.keys = new Set();
    this.callbacks = callbacks || {};

    this.state = {
      pitch: 0,    // +1 forward (W), -1 backward (S)
      roll: 0,     // +1 right (D), -1 left (A)
      yaw: 0,      // +1 right (E / ArrowRight), -1 left (Q / ArrowLeft)
      throttle: 0, // +1 up (Space / ArrowUp), -1 down (Shift / ArrowDown)
    };

    // Written by the on-screen thumb sticks, same ranges as `state`
    this.touch = { pitch: 0, roll: 0, yaw: 0, throttle: 0 };

    window.addEventListener('keydown', (e) => this._onKeyDown(e));
    window.addEventListener('keyup', (e) => this._onKeyUp(e));
    window.addEventListener('blur', () => this.keys.clear());
  }

  _onKeyDown(e) {
    if (e.target.matches?.('textarea, input[type="password"]')) return; // typing, not flying
    // Prevent page scroll on Space / Arrows
    if (['Space', 'ArrowUp', 'ArrowDown', 'ArrowLeft', 'ArrowRight'].includes(e.code)) {
      e.preventDefault();
    }

    if (!e.repeat) {
      if (e.code === 'Digit1') this.callbacks.onMode?.('HOVER');
      if (e.code === 'Digit2') this.callbacks.onMode?.('STABILIZE');
      if (e.code === 'Digit3') this.callbacks.onMode?.('ACRO');
      if (e.code === 'KeyC') this.callbacks.onCycleCamera?.();
      if (e.code === 'KeyR') this.callbacks.onReset?.();
      if (e.code === 'KeyT') this.callbacks.onTakeoff?.();
      if (e.code === 'KeyL') this.callbacks.onLand?.();
      if (e.code === 'KeyV') this.callbacks.onToggleVectors?.();
      if (e.code === 'KeyM') this.callbacks.onToggleAudio?.();
    }

    this.keys.add(e.code);
  }

  _onKeyUp(e) {
    this.keys.delete(e.code);
  }

  update(dt) {
    let rawPitch = 0;
    let rawRoll = 0;
    let rawYaw = 0;
    let rawThrottle = 0;

    if (this.keys.has('KeyW')) rawPitch += 1;
    if (this.keys.has('KeyS')) rawPitch -= 1;
    if (this.keys.has('KeyD')) rawRoll += 1;
    if (this.keys.has('KeyA')) rawRoll -= 1;

    if (this.keys.has('KeyE') || this.keys.has('ArrowRight')) rawYaw += 1;
    if (this.keys.has('KeyQ') || this.keys.has('ArrowLeft')) rawYaw -= 1;

    if (this.keys.has('Space') || this.keys.has('ArrowUp')) rawThrottle += 1;
    if (this.keys.has('ShiftLeft') || this.keys.has('ShiftRight') || this.keys.has('ArrowDown')) {
      rawThrottle -= 1;
    }

    // Optional Gamepad API support (Mode 2: Left stick throttle/yaw, Right stick pitch/roll)
    const pads = navigator.getGamepads ? navigator.getGamepads() : [];
    const pad = pads && pads[0];
    if (pad) {
      const deadzone = (v) => (Math.abs(v) < 0.08 ? 0 : v);
      const gpYaw = deadzone(pad.axes[0] || 0);
      const gpThr = deadzone(-(pad.axes[1] || 0));
      const gpRoll = deadzone(pad.axes[2] || 0);
      const gpPitch = deadzone(-(pad.axes[3] || 0));
      if (gpYaw) rawYaw = gpYaw;
      if (gpThr) rawThrottle = gpThr;
      if (gpRoll) rawRoll = gpRoll;
      if (gpPitch) rawPitch = gpPitch;
    }

    const { touch } = this;
    if (touch.pitch) rawPitch = touch.pitch;
    if (touch.roll) rawRoll = touch.roll;
    if (touch.yaw) rawYaw = touch.yaw;
    if (touch.throttle) rawThrottle = touch.throttle;

    // Exponential smoothing for responsive yet natural stick feel
    const smooth = 1 - Math.exp(-16 * dt);
    this.state.pitch += (rawPitch - this.state.pitch) * smooth;
    this.state.roll += (rawRoll - this.state.roll) * smooth;
    this.state.yaw += (rawYaw - this.state.yaw) * smooth;
    this.state.throttle += (rawThrottle - this.state.throttle) * smooth;

    return this.state;
  }
}
