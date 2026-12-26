import { MISSIONS, starsFor } from '../missions/missions.js';
import { bestOf, saveResult } from '../missions/records.js';
import { CardDialog } from './cardDialog.js';
import { t } from './i18n.js';

// 24 x 24 stroke icons
const ICONS = {
  first: 'M4 20h16M12 16V4M7 9l5-5 5 5',
  inspect: 'M5 21V5l7-2v18M12 8l7 2v11M8 8v1M8 12v1M8 16v1M15.5 13v1M15.5 17v1M3 21h18',
  race: 'M5 21V4M5 5c5-3 8 3 14 0v8c-6 3-9-3-14 0',
  film: 'M3 7h11v10H3zM14 11l7-4v10l-7-4',
  search: 'M10.5 4a6.5 6.5 0 1 0 0 13 6.5 6.5 0 0 0 0-13M15.5 15.5L21 21M10.5 7.5v.01M8 13c.5-3 4.5-3 5 0',
  spray: 'M12 21V9M12 13c-5 0-7-3-7-6 5 0 7 2 7 6M12 11c0-4 2-7 7-7 0 4-2 7-7 7M7 21h10',
  recon: 'M2 12c5-8 15-8 20 0-5 8-15 8-20 0M12 9a3 3 0 1 0 0 6 3 3 0 0 0 0-6',
  glide: 'M3 6l18 9M3 20h18M14 16l7-1-3-6',
  map: 'M3 6l6-2 6 2 6-2v14l-6 2-6-2-6 2zM9 4v14M15 6v14',
  delivery: 'M4 8l8-4 8 4v9l-8 4-8-4zM4 8l8 4 8-4M12 12v9',
};

const icon = (id) => `<svg viewBox="0 0 24 24" class="mission-icon" aria-hidden="true"><path d="${ICONS[id]}"/></svg>`;
const stars = (n) => `<span class="stars" role="img" aria-label="${n}/3">${'<i class="on">★</i>'.repeat(n)}${'<i>★</i>'.repeat(3 - n)}</span>`;

const clock = (s) => `${Math.floor(s / 60)}:${(s % 60).toFixed(1).padStart(4, '0')}`;
const scoreText = (mission, score) => (mission.rank === 'offset' ? `${score.toFixed(1)} m` : clock(score));
const limitText = (mission, limit) => (mission.rank === 'offset' ? `${limit} m` : clock(limit).slice(0, -2));

/** Mission menu, the objective panel while flying and the result dialog. */
export class MissionUI {
  constructor({ onOpen, onStart, onLeave }) {
    const el = (id) => document.getElementById(id);
    this.hud = el('mission-hud');
    this.result = el('mission-result');
    this.name = el('mission-name');
    this.stepNo = el('mission-step');
    this.time = el('mission-time');
    this.goal = el('mission-goal');
    this.bar = el('mission-bar');
    this.guide = el('mission-guide');
    this.arrow = el('mission-arrow');
    this.range = el('mission-range');
    this.runner = null;

    this.menu = new CardDialog({
      dialog: el('mission-picker'),
      button: el('btn-mission'),
      attr: 'mission',
      onOpen,
      onPick: onStart,
    });
    this.leave = el('mission-exit');
    this.leave.addEventListener('click', onLeave);
    this.result.addEventListener('click', (e) => {
      const action = e.target.closest('[data-act]')?.dataset.act;
      if (action === 'retry') onStart(this.runner.plan.id);
      if (action === 'next') onStart(this.nextId());
      if (action === 'exit') onLeave();
    });
    new ResizeObserver(() => this.syncHeight()).observe(this.hud);
  }

  /** Banners and charts under the panel move down by its height. */
  syncHeight() {
    const h = this.hud.offsetHeight;
    document.documentElement.style.setProperty('--mission-h', `${h ? h + 8 : 0}px`);
  }

  nextId() {
    const i = MISSIONS.findIndex((m) => m.id === this.runner.plan.id);
    return MISSIONS[(i + 1) % MISSIONS.length].id;
  }

  /** Redraws everything in the current language. */
  render() {
    const current = this.runner?.plan.id;
    const total = MISSIONS.reduce((sum, m) => sum + (bestOf(m.id)?.stars ?? 0), 0);
    this.menu.dialog.setAttribute('aria-label', t('misTitle'));
    this.menu.dialog.innerHTML =
      `<div class="mission-head"><strong>${t('misTitle')}</strong><span>★ ${total} / ${MISSIONS.length * 3}</span></div>` +
      MISSIONS.map((m) => {
        const best = bestOf(m.id);
        return `<button class="craft-card mission-card${m.id === current ? ' active' : ''}" data-mission="${m.id}">
          ${icon(m.id)}
          <span class="craft-text">
            <strong>${t(`mis_${m.id}`)}</strong>
            <small>${t(`misd_${m.id}`)}</small>
            <span class="craft-facts">
              <span>${t(`name_${m.craft}`)}</span>
              <span>${t('misWind')} <b>${m.wind[0]} m/s</b></span>
              <span>★★★ <b>≤ ${limitText(m, m.gold)}</b></span>
            </span>
          </span>
          <span class="mission-best">${stars(best?.stars ?? 0)}<b>${best ? scoreText(m, best.score) : '—'}</b></span>
        </button>`;
      }).join('');
    this.leave.title = t('misLeave');
    this.leave.setAttribute('aria-label', t('misLeave'));
    if (!this.runner) return;
    this.name.textContent = t(`mis_${current}`);
    this.update();
    if (this.runner.state !== 'RUNNING') this.drawResult();
  }

  begin(runner) {
    this.runner = runner;
    this.record = false;
    this.hud.classList.remove('hidden');
    this.result.classList.add('hidden');
    document.body.classList.add('in-mission');
    this.render();
  }

  end() {
    this.runner = null;
    this.hud.classList.add('hidden');
    this.result.classList.add('hidden');
    document.body.classList.remove('in-mission');
    this.render();
  }

  finish() {
    const { plan: mission, state, score } = this.runner;
    if (state === 'DONE') this.record = saveResult(mission.id, score, starsFor(mission, score));
    this.render();
    this.result.classList.remove('hidden');
  }

  drawResult() {
    const { plan: mission, state, reason, score } = this.runner;
    const won = state === 'DONE';
    const best = bestOf(mission.id);
    const n = won ? starsFor(mission, score) : 0;
    const label = t(mission.rank === 'offset' ? 'misOffset' : 'misTime');
    const wish = won && n < 3 ? `<p>${t('misWish', { stars: '★'.repeat(n + 1), limit: limitText(mission, n === 2 ? mission.gold : mission.silver) })}</p>` : '';
    this.result.classList.toggle('failed', !won);
    this.result.innerHTML = `
      <small>${t(`mis_${mission.id}`)}</small>
      <h2>${t(won ? 'misDone' : 'misFailed')}</h2>
      ${won ? stars(n) : `<p>${t(`fail_${reason}`)}</p>`}
      <dl>
        ${won ? `<div><dt>${label}</dt><dd>${scoreText(mission, score)}</dd></div>` : ''}
        ${best ? `<div><dt>${t('misBest')}</dt><dd>${scoreText(mission, best.score)}</dd></div>` : ''}
      </dl>
      ${this.record ? `<p class="record">${t('misRecord')}</p>` : wish}
      <div class="mission-actions">
        ${won ? `<button class="btn btn-primary" data-act="next">${t('misNext')}</button>` : ''}
        <button class="btn${won ? '' : ' btn-primary'}" data-act="retry">${t('misRetry')}</button>
        <button class="btn" data-act="exit">${t('misExit')}</button>
      </div>`;
  }

  /**
   * Objective text, clock and guidance; called at HUD rate.
   * @param {{turn:number, dist:number, dy:number}|null} guide bearing to the target relative to the view (rad, + = right)
   */
  update(guide = null) {
    const { runner } = this;
    const { step, steps, index, plan: mission } = runner;
    this.time.textContent = clock(runner.time);
    this.stepNo.textContent = `${Math.min(index + 1, steps.length)}/${steps.length}`;
    this.hud.classList.toggle('warn', Boolean(step?.hint));
    if (!step) {
      this.goal.textContent = t('misDone');
    } else if (step.hint) {
      this.goal.textContent = t(step.hint, { min: step.minAlt, max: step.maxAlt });
    } else {
      const key = mission.engineOut ? 'glide' : step.unload ? 'unload' : step.kind ?? step.type;
      this.goal.textContent = t(`goal_${key}`, {
        alt: step.alt,
        min: step.minAlt,
        max: step.maxAlt,
        n: step.type === 'find' ? step.people.filter((p) => p.found).length : index + 1,
        of: step.type === 'find' ? step.people.length : steps.length,
      });
    }

    this.bar.parentElement.classList.toggle('hidden', step?.progress == null);
    if (step?.progress != null) this.bar.style.width = `${(step.progress * 100).toFixed(0)}%`;

    const signal = step?.type === 'find';
    this.guide.classList.toggle('hidden', !signal && !guide);
    this.arrow.classList.toggle('hidden', signal);
    if (signal) {
      const n = Math.round(step.signal * 5);
      this.range.textContent = `${t('misSignal')} ${'▮'.repeat(n)}${'▯'.repeat(5 - n)}`;
    } else if (guide) {
      this.arrow.style.transform = `rotate(${guide.turn.toFixed(2)}rad)`;
      const up = Math.abs(guide.dy) < 1.5 ? '' : ` ${guide.dy > 0 ? '▲' : '▼'} ${Math.abs(guide.dy).toFixed(0)} m`;
      this.range.textContent = `${guide.dist.toFixed(0)} m${up}`;
    }
  }
}
