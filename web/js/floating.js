// Small cards over the 3D view (?look=bench): the map and every plot. Each can be dragged by its title, and made as small as
// its title, where its number still shows. A double click on the title puts it back in the row at the top right.
import { $, clamp } from './dom.js';

const EDGE = 8;                  // pixels from the edge of the page, at least
const STEP = 16;                 // pixels, for an arrow key
const PARTS = {                  // what pointers.js can light up, and the card it is on
  SL: 'SL', ST: 'ST', target: 'SPEED', speed: 'SPEED', steer: 'STEERING', middle: 'TOP VIEW', track: 'TOP VIEW', planner: 'TOP VIEW', error: 'TOP VIEW',
};
const NAMES = { top: 'TOP VIEW', speed: 'SPEED', steer: 'STEERING' };     // as embed.js says them; the others by their own name
export const PHONE_PX = 600;
const nameOf = card => card.querySelector('h2').firstChild.textContent.trim();

export class Floating {
  constructor() {
    this.main = null;            // the card that this step is about: bigger, and the first in the row
    this.kept = {};              // card name -> {small, at: [left, top] or null, byPage}: a plot that comes back is where it was.
                                 // byPage: the step made it small, not the reader
    const side = document.querySelector('.side');
    side.prepend(document.querySelector('.top-view'));
    for (const card of side.querySelectorAll('.card')) this._equip(card);
    // the plots that the reader's code draws come and go
    new MutationObserver(records => {
      for (const { addedNodes } of records) for (const card of addedNodes) if (card.matches?.('.card')) this._equip(card);
    }).observe($('panels'), { childList: true });
    addEventListener('resize', () => {
      for (const card of document.querySelectorAll('.card.moved')) this._place(card, card.offsetLeft, card.offsetTop);
    });
  }

  /** part: as in embed.js. On a phone, the others show only their title, until a step without a main card. */
  setMain(part) {
    this.main = part && (NAMES[part] ?? part);
    $('app').classList.toggle('has-main', Boolean(part));
    for (const card of document.querySelectorAll('.card.floats')) this._size(card);
  }

  _size(card) {
    const main = nameOf(card) === this.main;
    card.classList.toggle('main', main);
    const keep = this.kept[nameOf(card)];
    if (main) this._shrink(card, false);
    else if (this.main && innerWidth < PHONE_PX) this._shrink(card, true, keep.byPage || !keep.small);
    else if (!this.main && keep.byPage) this._shrink(card, false);
  }

  /** A word of the post points at these parts: open their cards and give them an edge. */
  point(parts) {
    const names = new Set(parts.map(part => PARTS[part]));
    for (const card of document.querySelectorAll('.card.floats')) {
      const pointed = names.has(nameOf(card));
      card.classList.toggle('pointed', pointed);
      if (pointed) this._shrink(card, false);
    }
  }

  _equip(card) {
    if (card.classList.contains('floats') || card.classList.contains('track')) return;
    card.classList.add('floats');
    const title = card.querySelector('h2'), name = nameOf(card);
    const keep = this.kept[name] ??= { small: false, byPage: false, at: null };
    const button = Object.assign(document.createElement('button'), { type: 'button', className: 'shrink' });
    button.addEventListener('click', () => this._shrink(card, !keep.small));
    title.append(button);
    title.tabIndex = 0;
    title.title = 'Drag to move, double-click to put back';
    this._shrink(card, keep.small, keep.byPage);
    this._size(card);
    if (keep.at) this._place(card, ...keep.at);

    let from = null;
    title.addEventListener('pointerdown', event => {
      if (event.button || event.target.closest('button')) return;
      const box = card.getBoundingClientRect();
      from = [event.clientX - box.left, event.clientY - box.top];
      title.setPointerCapture(event.pointerId);
    });
    title.addEventListener('pointermove', event => { if (from) this._place(card, event.clientX - from[0], event.clientY - from[1]); });
    for (const type of ['pointerup', 'pointercancel']) title.addEventListener(type, () => { from = null; });
    title.addEventListener('dblclick', event => { if (!event.target.closest('button')) this._putBack(card); });
    title.addEventListener('keydown', event => {
      const [dx, dy] = { ArrowLeft: [-1, 0], ArrowRight: [1, 0], ArrowUp: [0, -1], ArrowDown: [0, 1] }[event.key] ?? [];
      if (dx === undefined || event.target !== title) return;
      event.preventDefault();
      event.stopPropagation();
      const box = card.getBoundingClientRect();
      this._place(card, box.left + dx * STEP, box.top + dy * STEP);
    });
  }

  _shrink(card, small, byPage = false) {
    Object.assign(this.kept[nameOf(card)], { small, byPage });
    card.classList.toggle('small', small);
    const button = card.querySelector('.shrink');
    button.textContent = small ? '+' : '–';
    button.setAttribute('aria-label', `${small ? 'Show' : 'Shrink'} ${nameOf(card)}`);
    button.setAttribute('aria-expanded', !small);
  }

  _place(card, left, top) {
    if (this.main && innerWidth < PHONE_PX) return;      // there, the card has its place under the car
    card.classList.add('moved');
    const at = [clamp(left, EDGE, Math.max(EDGE, innerWidth - card.offsetWidth - EDGE)), clamp(top, EDGE, Math.max(EDGE, innerHeight - card.offsetHeight - EDGE))];
    [card.style.left, card.style.top] = at.map(pixels => `${pixels}px`);
    this.kept[nameOf(card)].at = at;
  }

  _putBack(card) {
    card.classList.remove('moved');
    card.style.left = card.style.top = '';
    this.kept[nameOf(card)].at = null;
  }
}
