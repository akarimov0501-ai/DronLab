import { t } from './i18n.js';

const RPM_COLORS = ['#38bdf8', '#ec4899', '#22c55e', '#f59e0b', '#a78bfa', '#f43f5e', '#2dd4bf', '#e2e8f0'];

/**
 * Real-Time Oscilloscope Telemetry Plotter & 50Hz CSV Blackbox Flight Recorder
 */
export class TelemetryChart {
  constructor(canvas) {
    this.canvas = canvas;
    this.ctx = canvas.getContext('2d');
    // Draw in CSS-sized units on a denser backing store so text stays sharp on phones
    this.width = canvas.width;
    this.height = canvas.height;
    const dpr = Math.min(3, window.devicePixelRatio || 1);
    canvas.width = Math.round(this.width * dpr);
    canvas.height = Math.round(this.height * dpr);
    this.ctx.scale(canvas.width / this.width, canvas.height / this.height);
    this.mode = 'ALT'; // 'ALT' | 'PID' | 'MOTORS' | 'POWER'
    this.maxSamples = 200; // 10 seconds at 20Hz

    this.buffers = {
      altTarget: [],
      altActual: [],
      rollTarget: [],
      rollActual: [],
      pitchActual: [],
      rpm: [], // one array per rotor
      voltage: [],
      current: [],
      throttle: [],
      airspeed: [],
    };

    // Blackbox CSV recording state
    this.recording = false;
    this.logRows = [];
    this.recStartTime = 0;
  }

  setMode(mode) {
    this.mode = mode;
  }

  /** Empties the traces, e.g. when another aircraft takes over. */
  clear() {
    Object.values(this.buffers).forEach((b) => (b.length = 0));
  }

  pushSample(sample) {
    const push = (arr, val) => {
      arr.push(val);
      if (arr.length > this.maxSamples) arr.shift();
    };

    push(this.buffers.altTarget, sample.altTarget);
    push(this.buffers.altActual, sample.altActual);
    push(this.buffers.rollTarget, sample.rollTarget);
    push(this.buffers.rollActual, sample.rollActual);
    push(this.buffers.pitchActual, sample.pitchActual);
    this.rpmNames = sample.rpmNames;
    sample.rpm.forEach((v, i) => push((this.buffers.rpm[i] ??= []), v));
    for (const key of ['voltage', 'current', 'throttle', 'airspeed']) {
      if (sample[key] !== null) push(this.buffers[key], sample[key]);
    }

    if (this.recording) {
      this.logRows.push(sample);
    }
  }

  toggleRecording(simTime) {
    if (!this.recording) {
      this.logRows = [];
      this.recStartTime = simTime;
      this.recording = true;
    } else {
      this.recording = false;
    }
    return this.recording;
  }

  exportCSV() {
    if (this.logRows.length === 0) return false;
    const header = [
      'time_s',
      'x_m',
      'y_alt_m',
      'z_m',
      'alt_target_m',
      'vx_ms',
      'vy_ms',
      'vz_ms',
      'pitch_deg',
      'roll_deg',
      'roll_target_deg',
      'yaw_deg',
      ...this.logRows[0].rpmNames.map((n) => `${n}_rpm`),
      'total_thrust_N',
      'voltage_V',
      'current_A',
      'throttle_pct',
      'airspeed_ms',
      'power_W',
      'wind_ms',
      'vrs_pct',
      'ground_effect_pct',
    ].join(',');

    const num = (v) => (v === null ? '' : v.toFixed(2)); // empty cell: not modelled for this type
    const lines = this.logRows.map((r) =>
      [
        (r.time - this.recStartTime).toFixed(3),
        r.x.toFixed(3),
        r.altActual.toFixed(3),
        r.z.toFixed(3),
        r.altTarget.toFixed(3),
        r.vx.toFixed(3),
        r.vy.toFixed(3),
        r.vz.toFixed(3),
        r.pitchActual.toFixed(2),
        r.rollActual.toFixed(2),
        r.rollTarget.toFixed(2),
        r.yawDeg.toFixed(2),
        ...r.rpm.map((v) => Math.round(v)),
        r.totalThrust.toFixed(2),
        num(r.voltage),
        num(r.current),
        num(r.throttle),
        num(r.airspeed),
        r.powerW.toFixed(1),
        r.windSpd.toFixed(2),
        (r.vrs * 100).toFixed(1),
        ((r.ge - 1) * 100).toFixed(1),
      ].join(',')
    );

    const blob = new Blob([header + '\n' + lines.join('\n')], { type: 'text/csv;charset=utf-8;' });
    const url = URL.createObjectURL(blob);
    const a = document.createElement('a');
    a.href = url;
    a.download = `drone_blackbox_${new Date().toISOString().slice(11, 19).replace(/:/g, '')}.csv`;
    a.click();
    URL.revokeObjectURL(url);
    return true;
  }

  /** @param spec airframe data, used for the axis ranges */
  render(spec) {
    const ctx = this.ctx;
    const w = this.width;
    const h = this.height;

    ctx.clearRect(0, 0, w, h);

    // Background & grid
    ctx.fillStyle = 'rgba(2, 6, 23, 0.72)';
    ctx.fillRect(0, 0, w, h);

    ctx.strokeStyle = 'rgba(148, 163, 184, 0.14)';
    ctx.lineWidth = 1;
    for (let i = 1; i < 4; i++) {
      const y = (h * i) / 4;
      ctx.beginPath();
      ctx.moveTo(0, y);
      ctx.lineTo(w, y);
      ctx.stroke();
    }
    for (let i = 1; i < 6; i++) {
      const x = (w * i) / 6;
      ctx.beginPath();
      ctx.moveTo(x, 0);
      ctx.lineTo(x, h);
      ctx.stroke();
    }

    const drawSeries = (data, minV, maxV, color, dashed = false) => {
      if (data.length < 2) return;
      ctx.save();
      ctx.strokeStyle = color;
      ctx.lineWidth = 1.7;
      if (dashed) ctx.setLineDash([4, 3]);
      ctx.beginPath();
      const stepX = w / (this.maxSamples - 1);
      const startIdx = this.maxSamples - data.length;
      for (let i = 0; i < data.length; i++) {
        const x = (startIdx + i) * stepX;
        const norm = (data[i] - minV) / (maxV - minV || 1);
        const y = h - 8 - Math.max(0, Math.min(1, norm)) * (h - 22);
        if (i === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      }
      ctx.stroke();
      ctx.restore();
    };

    const drawLegend = (items) => {
      ctx.font = '10px Consolas, monospace';
      let x = 8;
      items.forEach(([label, color]) => {
        ctx.fillStyle = color;
        ctx.fillText(label, x, 12);
        x += ctx.measureText(label).width + 10;
      });
    };

    if (this.mode === 'ALT') {
      const maxAlt = Math.max(10, ...this.buffers.altActual, ...this.buffers.altTarget) * 1.15;
      drawSeries(this.buffers.altTarget, 0, maxAlt, '#facc15', true);
      drawSeries(this.buffers.altActual, 0, maxAlt, '#38bdf8', false);
      drawLegend([
        [t('chTargetAlt'), '#facc15'],
        [t('chActualAlt'), '#38bdf8'],
        [`[0..${maxAlt.toFixed(0)}m]`, '#94a3b8'],
      ]);
    } else if (this.mode === 'PID') {
      drawSeries(this.buffers.rollTarget, -35, 35, '#facc15', true);
      drawSeries(this.buffers.rollActual, -35, 35, '#38bdf8', false);
      drawSeries(this.buffers.pitchActual, -35, 35, '#22c55e', false);
      drawLegend([
        [t('chTargetRoll'), '#facc15'],
        ['— Roll°', '#38bdf8'],
        ['— Pitch°', '#22c55e'],
        ['[±35°]', '#94a3b8'],
      ]);
    } else if (this.mode === 'MOTORS') {
      const maxOmega = Math.max(spec.maxOmegaNom ?? 0, spec.rotorMaxOmega ?? 0) * (60 / (2 * Math.PI));
      const top = Math.ceil((Math.max(maxOmega, spec.maxPropRPM ?? 0) * 1.05) / 500) * 500;
      this.buffers.rpm.forEach((data, i) => drawSeries(data, 0, top, RPM_COLORS[i]));
      drawLegend([
        ...this.buffers.rpm.map((_, i) => [this.rpmNames[i].toUpperCase(), RPM_COLORS[i]]),
        [`[0..${top / 1000}k RPM]`, '#94a3b8'],
      ]);
    } else if (this.mode === 'POWER' && spec.cells) {
      const [vMin, vMax] = [spec.cells * 3, spec.cells * 4.3];
      const aMax = Math.max(20, Math.ceil((Math.max(...this.buffers.current) * 1.25) / 20) * 20);
      drawSeries(this.buffers.voltage, vMin, vMax, '#facc15');
      drawSeries(this.buffers.current, 0, aMax, '#f97316');
      drawLegend([
        [t('chVolt', { min: vMin.toFixed(0), max: vMax.toFixed(0) }), '#facc15'],
        [t('chCurr', { max: aMax }), '#f97316'],
      ]);
    } else if (this.mode === 'POWER') {
      drawSeries(this.buffers.throttle, 0, 100, '#facc15');
      drawSeries(this.buffers.airspeed, 0, spec.vMax * 1.2, '#f97316');
      drawLegend([
        [t('chThr'), '#facc15'],
        [t('chAir', { max: (spec.vMax * 1.2).toFixed(0) }), '#f97316'],
      ]);
    }
  }
}
