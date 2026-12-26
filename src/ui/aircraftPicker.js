import { AIRCRAFT, aircraftFacts } from '../aircraft.js';
import { t } from './i18n.js';

// Top-view outlines in a 100 x 100 box, nose up
const WING_ICONS = {
  FIXED_WING: 'M50 14 L53 24 L53 44 L97 47 L97 52 L53 56 L52 74 L66 84 L65 88 L50 82 L35 88 L34 84 L48 74 L47 56 L3 52 L3 47 L47 44 L47 24 Z',
  WING: 'M50 26 L57 38 L96 66 L96 76 L60 62 L55 68 L45 68 L40 62 L4 76 L4 66 L43 38 Z',
  VTOL: 'M50 18 L54 28 L54 42 L97 44 L97 50 L74 53 L74 80 L79 82 L79 87 L21 87 L21 82 L26 80 L26 53 L3 50 L3 44 L46 42 L46 28 Z M29 53 L29 82 L71 82 L71 53 L54 54 L53 66 L47 66 L46 54 Z',
};

function icon({ id, family, spec }) {
  const rotors = spec.rotors ?? [];
  const reach = family === 'MULTI' ? spec.armLength + spec.propRadius : 1.5;
  const k = 47 / reach;
  const r = (spec.rotorRadius ?? spec.propRadius) * k;
  const dots = rotors.map((m) => {
    const x = (50 + m.x * k).toFixed(1);
    const y = (50 + m.z * k).toFixed(1);
    const arm = family === 'MULTI' ? `<path d="M50 50L${x} ${y}" class="arm"/>` : '';
    return `${arm}<circle cx="${x}" cy="${y}" r="${r.toFixed(1)}" class="rotor"/>`;
  });
  const body = family === 'MULTI'
    ? '<rect x="42" y="39" width="16" height="22" rx="5" class="body"/>'
    : `<path d="${WING_ICONS[id]}" class="body" fill-rule="evenodd"/>`;
  return `<svg viewBox="0 0 100 100" aria-hidden="true">${dots.join('')}${body}</svg>`;
}

/** Dialog with one card per aircraft; calls onPick(id). */
export class AircraftPicker {
  constructor({ dialog, button, onPick, onOpen }) {
    this.dialog = dialog;
    this.button = button;
    this.current = null;
    this.onOpen = onOpen;
    button.addEventListener('click', () => this.toggle());
    dialog.addEventListener('click', (e) => {
      const card = e.target.closest('[data-aircraft]');
      if (!card) return;
      this.toggle(false);
      onPick(card.dataset.aircraft);
    });
    document.addEventListener('pointerdown', (e) => {
      if (!dialog.contains(e.target) && !button.contains(e.target)) this.toggle(false);
    });
    document.addEventListener('keydown', (e) => e.key === 'Escape' && this.toggle(false));
  }

  toggle(open = this.dialog.classList.contains('hidden')) {
    this.dialog.classList.toggle('hidden', !open);
    this.button.setAttribute('aria-expanded', String(open));
    if (!open) return;
    this.onOpen?.();
    this.dialog.querySelector('.active')?.scrollIntoView({ block: 'nearest' });
  }

  /** Redraws names and numbers in the current language. */
  render(currentId = this.current) {
    this.current = currentId;
    this.dialog.setAttribute('aria-label', t('pickTitle'));
    this.dialog.innerHTML = AIRCRAFT.map((a) => {
      const f = aircraftFacts(a);
      const last = f.thrustRatio
        ? `<span>${t('factTwr')} <b>${f.thrustRatio.toFixed(1)}:1</b></span>`
        : `<span>${t('factCruise')} <b>${f.cruiseMs} m/s</b></span>`;
      return `<button class="craft-card${a.id === currentId ? ' active' : ''}" data-aircraft="${a.id}">
        ${icon(a)}
        <span class="craft-text">
          <strong>${t(`name_${a.id}`)}</strong>
          <small>${t(`about_${a.id}`)}</small>
          <span class="craft-facts">
            <span>${t('factMass')} <b>${f.massKg} kg</b></span>
            <span>${t('factSize')} <b>${f.sizeM.toFixed(f.sizeM < 1 ? 2 : 1)} m</b></span>
            <span>${t('factPayload')} <b>${f.payloadKg.toFixed(f.payloadKg < 1 ? 2 : 1)} kg</b></span>
            ${last}
          </span>
        </span>
      </button>`;
    }).join('');
  }
}
