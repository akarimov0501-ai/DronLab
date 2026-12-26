import { t } from './i18n.js';

/**
 * Propulsion Laboratory Characteristic Curve & Dynamometer Plotter
 * Draws live engineering curves (Thrust & Power, Efficiency & g/W, Temperature & Torque)
 * plus CSV Bench Report export.
 */
export class LabChart {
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
    this.mode = 'THRUST'; // 'THRUST' | 'EFF' | 'THERMAL'
    this.maxHistory = 180;
    this.history = [];
  }

  setMode(mode) {
    this.mode = mode;
  }

  pushLive(lab) {
    this.history.push({
      t: lab.simTime,
      throttle: lab.throttleCmd * 100,
      rpm: lab.rpm,
      thrustN: lab.thrustN,
      powerW: lab.engineType === 'BLDC' ? lab.elecPowerW : lab.shaftPowerW,
      eff: lab.efficiencyPct,
      gpw: lab.gramsPerWatt,
      tempC: lab.tempC,
      currentA: lab.currentA,
      torqueNm: lab.torqueNm,
    });
    if (this.history.length > this.maxHistory) this.history.shift();
  }

  exportSweepCSV(lab) {
    const rows = lab.sweepData.length > 1 ? lab.sweepData : this.history;
    if (rows.length === 0) return false;

    const header = [
      'throttle_pct',
      'rpm',
      'thrust_N',
      'torque_Nm',
      'power_W',
      'efficiency_pct',
      'grams_per_W_or_kg_kW',
      'temp_C',
    ].join(',');

    const lines = rows.map((r) =>
      [
        (r.throttlePct ?? r.throttle ?? 0).toFixed(1),
        Math.round(r.rpm || 0),
        (r.thrustN || 0).toFixed(3),
        (r.torqueNm || 0).toFixed(4),
        (r.inputPowerW ?? r.powerW ?? 0).toFixed(1),
        (r.efficiencyPct ?? r.eff ?? 0).toFixed(1),
        (r.gramsPerWatt ?? r.gpw ?? 0).toFixed(2),
        (r.tempC || 0).toFixed(1),
      ].join(',')
    );

    const blob = new Blob([header + '\n' + lines.join('\n')], { type: 'text/csv;charset=utf-8;' });
    const url = URL.createObjectURL(blob);
    const a = document.createElement('a');
    a.href = url;
    a.download = `engine_lab_${lab.engineType.toLowerCase()}_report.csv`;
    a.click();
    URL.revokeObjectURL(url);
    return true;
  }

  render(lab) {
    const ctx = this.ctx;
    const w = this.width;
    const h = this.height;
    ctx.clearRect(0, 0, w, h);

    ctx.fillStyle = 'rgba(2, 6, 23, 0.78)';
    ctx.fillRect(0, 0, w, h);

    // Grid
    ctx.strokeStyle = 'rgba(148, 163, 184, 0.14)';
    ctx.lineWidth = 1;
    for (let i = 1; i < 4; i++) {
      const y = (h * i) / 4;
      ctx.beginPath();
      ctx.moveTo(0, y);
      ctx.lineTo(w, y);
      ctx.stroke();
    }
    for (let i = 1; i < 5; i++) {
      const x = (w * i) / 5;
      ctx.beginPath();
      ctx.moveTo(x, 0);
      ctx.lineTo(x, h);
      ctx.stroke();
    }

    const useSweep = lab.sweepData.length >= 3;
    const data = useSweep ? lab.sweepData : this.history;
    const isBldc = lab.engineType === 'BLDC';

    const drawCurve = (getter, minV, maxV, color) => {
      if (data.length < 2) return;
      ctx.save();
      ctx.strokeStyle = color;
      ctx.lineWidth = 2;
      ctx.beginPath();
      for (let i = 0; i < data.length; i++) {
        const x = useSweep
          ? ((data[i].throttlePct ?? 0) / 100) * (w - 16) + 8
          : (i / Math.max(1, this.maxHistory - 1)) * (w - 16) + 8;
        const val = getter(data[i]);
        const norm = (val - minV) / (maxV - minV || 1);
        const y = h - 10 - Math.max(0, Math.min(1, norm)) * (h - 26);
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
        ctx.fillText(label, x, 13);
        x += ctx.measureText(label).width + 10;
      });
    };

    const xTag = useSweep ? t('lchXThrottle') : t('lchXTime');

    if (this.mode === 'THRUST') {
      const maxT = Math.max(isBldc ? 15 : 280, ...data.map((d) => d.thrustN || 0)) * 1.1;
      const maxP =
        Math.max(
          isBldc ? 450 : 35000,
          ...data.map((d) => d.inputPowerW ?? d.powerW ?? 0)
        ) * 1.1;
      drawCurve((d) => d.thrustN || 0, 0, maxT, '#22c55e');
      drawCurve((d) => d.inputPowerW ?? d.powerW ?? 0, 0, maxP, '#38bdf8');
      drawLegend([
        [t('lchLegThrust', { max: maxT.toFixed(0) }), '#22c55e'],
        [t('lchLegPower'), '#38bdf8'],
        [xTag, '#94a3b8'],
      ]);
    } else if (this.mode === 'EFF') {
      drawCurve((d) => d.efficiencyPct ?? d.eff ?? 0, 0, 100, '#facc15');
      const maxG = 15;
      drawCurve((d) => d.gramsPerWatt ?? d.gpw ?? 0, 0, maxG, '#22c55e');
      drawLegend([
        [t('lchLegEff'), '#facc15'],
        [isBldc ? '— g/W (0-15)' : '— kg/kW (0-15)', '#22c55e'],
        [xTag, '#94a3b8'],
      ]);
    } else {
      const maxTemp = isBldc ? 120 : 850;
      const maxTq = isBldc ? 0.6 : 160;
      drawCurve((d) => d.tempC || 0, 0, maxTemp, '#ef4444');
      drawCurve((d) => d.torqueNm || 0, 0, maxTq, '#f59e0b');
      drawLegend([
        [t('lchLegTemp', { max: maxTemp }), '#ef4444'],
        [t('lchLegTorque', { max: maxTq }), '#f59e0b'],
        [xTag, '#94a3b8'],
      ]);
    }
  }
}
