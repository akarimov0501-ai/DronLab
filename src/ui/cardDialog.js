/**
 * Dropdown dialog of cards opened by a top-bar button. A click on an element
 * with data-<attr> closes it and calls onPick(value). Only one is open at a time,
 * because a press anywhere outside closes it.
 */
export class CardDialog {
  constructor({ dialog, button, onPick, onOpen, attr }) {
    this.dialog = dialog;
    this.button = button;
    this.onOpen = onOpen;
    button.addEventListener('click', () => this.toggle());
    dialog.addEventListener('click', (e) => {
      const card = e.target.closest(`[data-${attr}]`);
      if (!card) return;
      this.toggle(false);
      onPick(card.dataset[attr]);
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
}
