/**
 * Compact (phone / tablet / small window) layout controller.
 * The panels are the same DOM as on desktop; here they become sheets, and at
 * most one is open at a time. `body[data-sheet]` drives all of it from CSS.
 */

// Keep in sync with the "COMPACT LAYOUT" media query in styles.css
export const COMPACT_QUERY = '(max-width: 900px), (max-height: 500px), (pointer: coarse)';
export const isTouch = () => window.matchMedia('(pointer: coarse)').matches;

export class MobileLayout {
  /** @param {(insets: {top:number, right:number, bottom:number, left:number}) => void} onInsets */
  constructor({ onInsets, onSheet }) {
    this.media = window.matchMedia(COMPACT_QUERY);
    this.onInsets = onInsets;
    this.onSheet = onSheet;
    this.toggles = [...document.querySelectorAll('[data-open-sheet]')];
    this.toggles.forEach((btn) =>
      btn.addEventListener('click', () => {
        const name = btn.dataset.openSheet;
        this.setSheet(document.body.dataset.sheet === name ? '' : name);
      })
    );
    this.media.addEventListener('change', () => this.setSheet(''));
    this.setSheet('');
  }

  get compact() {
    return this.media.matches;
  }

  setSheet(name) {
    document.body.dataset.sheet = name;
    this.toggles.forEach((btn) => {
      const open = btn.dataset.openSheet === name;
      btn.classList.toggle('active', open);
      btn.setAttribute('aria-expanded', String(open));
    });
    this.onSheet?.(name);
    this.refresh();
  }

  /** Reports how much of each screen edge is covered, so 3D views can centre in what is left. */
  refresh() {
    const insets = { top: 0, right: 0, bottom: 0, left: 0 };
    if (this.compact) {
      const W = window.innerWidth;
      const H = window.innerHeight;
      const portrait = H > W;
      const seen = (sel) => [...document.querySelectorAll(sel)].map((el) => el.getBoundingClientRect()).find((r) => r.width > 0);
      insets.top = seen('.hud-topbar')?.bottom ?? 0;
      insets.bottom = H - (seen('.mobile-dock')?.top ?? H);
      const panel = seen('.hud-panel');
      const chart = seen('.hud-scope');
      if (portrait) insets.top = seen('.mission-hud')?.bottom ?? insets.top;
      if (chart && portrait) insets.top = chart.bottom;
      if (panel && portrait) insets.bottom = H - panel.top;
      else if (panel && panel.left < W / 2) insets.left = panel.right;
      else if (panel) insets.right = W - panel.left;
      else if (portrait) insets.bottom = H - (seen('.touch-ui')?.top ?? H - insets.bottom);
    }
    this.onInsets(insets);
  }
}
