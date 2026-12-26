/**
 * Procedural Web Audio Quadcopter Rotor Synthesizer
 * Generates realistic 4-motor brushless + propeller blade-pass harmonic sound
 * dynamically mapped to real motor angular velocities.
 */
export class DroneAudio {
  constructor() {
    this.ctx = null;
    this.enabled = false;
    this.masterGain = null;
    this.oscillators = [];
    this.gains = [];
    this.noiseGain = null;
  }

  toggle() {
    if (!this.ctx) {
      this._init();
    }
    this.enabled = !this.enabled;
    if (this.ctx.state === 'suspended' && this.enabled) {
      this.ctx.resume();
    }
    if (this.masterGain) {
      this.masterGain.gain.setTargetAtTime(this.enabled ? 0.16 : 0, this.ctx.currentTime, 0.05);
    }
    return this.enabled;
  }

  _init() {
    const AudioCtx = window.AudioContext || window.webkitAudioContext;
    this.ctx = new AudioCtx();
    this.masterGain = this.ctx.createGain();
    this.masterGain.gain.value = 0;

    // Low-pass filter to soften harsh harmonics
    const filter = this.ctx.createBiquadFilter();
    filter.type = 'lowpass';
    filter.frequency.value = 950;
    filter.connect(this.masterGain);
    this.masterGain.connect(this.ctx.destination);

    // 4 slightly detuned oscillators (one per brushless motor)
    for (let i = 0; i < 4; i++) {
      const osc = this.ctx.createOscillator();
      osc.type = 'sawtooth';
      osc.frequency.value = 90 + i * 3;
      const g = this.ctx.createGain();
      g.gain.value = 0;
      osc.connect(g);
      g.connect(filter);
      osc.start();
      this.oscillators.push(osc);
      this.gains.push(g);
    }

    // White noise for propeller air-wash
    const bufferSize = this.ctx.sampleRate * 1.5;
    const noiseBuffer = this.ctx.createBuffer(1, bufferSize, this.ctx.sampleRate);
    const data = noiseBuffer.getChannelData(0);
    for (let i = 0; i < bufferSize; i++) {
      data[i] = Math.random() * 2 - 1;
    }
    const noise = this.ctx.createBufferSource();
    noise.buffer = noiseBuffer;
    noise.loop = true;

    const band = this.ctx.createBiquadFilter();
    band.type = 'bandpass';
    band.frequency.value = 420;
    band.Q.value = 1.2;

    this.noiseGain = this.ctx.createGain();
    this.noiseGain.gain.value = 0;
    noise.connect(band);
    band.connect(this.noiseGain);
    this.noiseGain.connect(this.masterGain);
    noise.start();
  }

  update(motorOmega, maxOmega, isFixedWing = false, tone = 1) {
    if (!this.enabled || !this.ctx) return;
    const now = this.ctx.currentTime;
    let avgNorm = 0;

    for (let i = 0; i < 4; i++) {
      const norm = Math.max(0, Math.min(1.2, motorOmega[i] / maxOmega));
      avgNorm += norm * 0.25;
      // Deeper turboprop pusher-propeller hum vs higher-pitched quadcopter brushless motors
      const freq = tone * (isFixedWing ? 42 + norm * 105 + i * 1.4 : 55 + norm * 310 + i * 2.5);
      this.oscillators[i].frequency.setTargetAtTime(freq, now, 0.03);
      this.gains[i].gain.setTargetAtTime(norm > 0.03 ? 0.08 + norm * 0.16 : 0, now, 0.04);
    }

    if (this.noiseGain) {
      this.noiseGain.gain.setTargetAtTime(avgNorm > 0.03 ? avgNorm * 0.35 : 0, now, 0.05);
    }
  }
}
