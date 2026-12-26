import { t } from './i18n.js';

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
      m0: [],
      m1: [],
      m2: [],
      m3: [],
      voltage: [],
      current: [],
    };

    // Blackbox CSV recording state
    this.recording = false;
    this.logRows = [];
    this.recStartTime = 0;
  }

  setMode(mode) {
    this.mode = mode;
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
    push(this.buffers.m0, sample.rpm[0]);
    push(this.buffers.m1, sample.rpm[1]);
    push(this.buffers.m2, sample.rpm[2]);
    push(this.buffers.m3, sample.rpm[3]);
    push(this.buffers.voltage, sample.voltage);
    push(this.buffers.current, sample.current);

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
      'm1_rpm',
      'm2_rpm',
      'm3_rpm',
      'm4_rpm',
      'total_thrust_N',
      'voltage_V',
      'current_A',
      'power_W',
      'wind_ms',
      'vrs_pct',
      'ground_effect_pct',
    ].join(',');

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
        Math.round(r.rpm[0]),
        Math.round(r.rpm[1]),
        Math.round(r.rpm[2]),
        Math.round(r.rpm[3]),
        r.totalThrust.toFixed(2),
        r.voltage.toFixed(2),
        r.current.toFixed(2),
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

  render() {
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
      drawSeries(this.buffers.m0, 0, 11500, '#38bdf8');
      drawSeries(this.buffers.m2, 0, 11500, '#22c55e');
      drawSeries(this.buffers.m3, 0, 11500, '#f59e0b');
      drawSeries(this.buffers.m1, 0, 11500, '#ec4899');
      drawLegend([
        ['M1', '#38bdf8'],
        ['M3', '#22c55e'],
        ['M4', '#f59e0b'],
        ['M2', '#ec4899'],
        ['[0..11.5k RPM]', '#94a3b8'],
      ]);
    } else if (this.mode === 'POWER') {
      drawSeries(this.buffers.voltage, 12.0, 17.2, '#facc15');
      drawSeries(this.buffers.current, 0, 75, '#f97316');
      drawLegend([
        [t('chVolt'), '#facc15'],
        [t('chCurr'), '#f97316'],
      ]);
    }
  }
}
