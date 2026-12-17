// The enlarged top view: the live picture, or the path editor. Drag to move, scroll or pinch to zoom.
import { $, clamp } from './dom.js';
import { drawTopView, fitCamera } from './topview.js';
import { onDrag } from './gestures.js';
import { hideToast } from './status.js';

const BORDER_M = 12;
const MIN_POINTS = 4;
const round = value => Math.round(value * 10) / 10;
const STEPS = { ArrowLeft: [-1, 0], ArrowRight: [1, 0], ArrowUp: [0, 1], ArrowDown: [0, -1] };

export class BigView {
  /** onSave(waypoints): called with a changed path when the reader is done */
  constructor(player, onSave) {
    this.player = player;
    this.onSave = onSave;
    this.camera = null;
    this.points = null;          // the waypoints while editing, else null
    this.path = null;            // the road through them, from Python
    this.selected = -1;
    this.undoList = [];
    this.pointer = null;         // where the mouse is, in meters

    const area = $('bigArea');
    onDrag(area, {
      move: (dx, dy) => { this.camera.x -= dx / this.camera.scale; this.camera.y += dy / this.camera.scale; this._place(); },
      zoom: (factor, x, y) => this.zoom(factor, x, y),
      tap: event => { if (this.points) this._addAt(this._toMeters(event.clientX, event.clientY)); },
    });
    area.addEventListener('pointermove', event => { this.pointer = this._toMeters(event.clientX, event.clientY); });
    area.addEventListener('pointerleave', () => { this.pointer = null; });
    new ResizeObserver(() => { if (this.open) this._fit(); }).observe(area);

    $('enlarge').addEventListener('click', () => this.show());
    $('closeBig').addEventListener('click', () => this.close(true));
    $('cancelEdit').addEventListener('click', () => this.close(false));
    $('undoPoint').addEventListener('click', () => this._undo());
    $('removePoint').addEventListener('click', () => this._remove());
    $('addPoint').addEventListener('click', () => this._addAfter(this.selected));
    $('bigView').addEventListener('keydown', event => {
      if (event.key === 'Escape') this.close(false);
    });
  }

  get open() { return !$('bigView').hidden; }
  get editing() { return Boolean(this.points); }

  /** Show the live view, or the editor when there are waypoints to edit. */
  show(waypoints = null) {
    hideToast();                 // it would cover part of the path
    this.cameFrom = document.activeElement;
    this.points = waypoints && waypoints.map(point => [...point]);
    this.original = JSON.stringify(this.points);
    this.path = waypoints && this.player.world.path;
    this.selected = -1;
    this.undoList = [];
    $('bigView').classList.toggle('editing', this.editing);
    $('bigTitle').textContent = this.editing ? 'TOP VIEW // EDIT PATH' : 'TOP VIEW // LIVE';
    $('bigText').className = '';
    $('bigText').textContent = '';
    $('closeBig').textContent = this.editing ? 'Done' : 'Close';
    $('bigView').hidden = false;
    // on narrow screens it covers the page, so nothing behind it should take focus
    this.covered = getComputedStyle($('bigView')).position === 'fixed' ? [...$('stage').parentElement.children].filter(part => part !== $('stage')) : [];
    for (const part of this.covered) part.inert = true;
    this._showHandles();
    this._fit();
    if (this.editing) this._preview();
    $('closeBig').focus();
  }

  close(keep) {
    if (!this.open) return;
    const { points } = this;
    $('bigView').hidden = true;
    for (const part of this.covered) part.inert = false;
    this.points = null;
    this.cameFrom?.focus();
    if (points) this.onSave(keep && JSON.stringify(points) !== this.original ? points : null);
  }

  /** Call once per frame. */
  draw() {
    if (!this.open || !this.camera) return;
    drawTopView($('bigCanvas'), this.player, this.camera, this.path && this.editing ? this.path : null);
    if (this.editing) return;
    const { state } = this.player;
    const at = this.pointer && `pointer ${this.pointer.map(value => value.toFixed(1)).join(', ')}`;
    const car = state && `car ${state.x.toFixed(1)}, ${state.y.toFixed(1)}, heading ${(state.heading_deg % 360 + 360) % 360 | 0}°`;
    const text = [car, at].filter(Boolean).join(' · ');
    $('bigText').setAttribute('aria-live', 'off');
    if ($('bigText').textContent !== text) $('bigText').textContent = text;
  }

  /** x, y: the point on the page that stays in place; the middle when left out. */
  zoom(factor, x, y) {
    const box = $('bigArea').getBoundingClientRect();
    const before = this._toMeters(x ?? box.left + box.width / 2, y ?? box.top + box.height / 2);
    this.camera.scale = clamp(this.camera.scale * factor, 0.5, 80);
    const after = this._toMeters(x ?? box.left + box.width / 2, y ?? box.top + box.height / 2);
    this.camera.x += before[0] - after[0];
    this.camera.y += before[1] - after[1];
    this._place();
  }

  _fit() {
    const { world } = this.player;
    const { clientWidth: width, clientHeight: height } = $('bigArea');
    if (!world || !width) return;
    this.camera = fitCamera([...(this.points ?? []), ...world.path], width, height, BORDER_M);
    this._place();
  }

  _toMeters(x, y) {
    const box = $('bigArea').getBoundingClientRect();
    return [
      this.camera.x + (x - box.left - box.width / 2) / this.camera.scale,
      this.camera.y - (y - box.top - box.height / 2) / this.camera.scale,
    ];
  }

  // ---- editing

  /** Ask Python for the road through the points. While it answers, only the latest points matter. */
  async _preview() {
    this.previewAgain = Boolean(this.previewing);
    if (this.previewing) return;
    this.previewing = true;
    const { points } = this;
    const reply = await this.player.previewPath(points);
    this.previewing = false;
    if (reply && this.points === points) {
      this.path = reply.path;
      const { tightest_turn: turn, car_turn: limit } = reply;
      const tooTight = turn !== null && turn < limit;
      const text = tooTight
        ? `Too tight: this turn is ${turn.toFixed(1)} m and the car needs ${limit.toFixed(1)} m.`
        : 'Drag points. Click the path to add one.'
          + (turn === null ? '' : ` Tightest turn ${turn.toFixed(1)} m (car limit ${limit.toFixed(1)} m).`);
      $('bigText').setAttribute('aria-live', 'polite');
      $('bigText').className = tooTight ? 'warn' : '';
      if ($('bigText').textContent !== text) $('bigText').textContent = text;
    }
    if (this.previewAgain && this.points) this._preview();
  }

  _remember() { this.undoList.push(JSON.stringify(this.points)); }

  _changed() {
    this._place();
    this._preview();
  }

  _undo() {
    this.points.splice(0, Infinity, ...JSON.parse(this.undoList.pop()));
    this.selected = -1;
    this._showHandles();
    this._preview();
  }

  _remove() {
    if (this.selected < 0 || this.points.length <= MIN_POINTS) return;
    this._remember();
    this.points.splice(this.selected, 1);
    this.selected = Math.min(this.selected, this.points.length - 1);
    this._showHandles();
    this._focus();
    this._preview();
  }

  /** Where each waypoint is along the path: the path goes through all of them in order. */
  _places() {
    const places = [];
    this.path.forEach(([x, y], i) => {
      const next = this.points[places.length];
      if (next && Math.hypot(x - next[0], y - next[1]) < 0.06) places.push(i);
    });
    return places;
  }

  /** Add a point where the reader clicked the path. */
  _addAt([x, y]) {
    let nearest = 0, best = Infinity;
    this.path.forEach((point, i) => {
      const distance = Math.hypot(point[0] - x, point[1] - y);
      if (distance < best) [best, nearest] = [distance, i];
    });
    if (best > Math.max(5, 14 / this.camera.scale)) return;
    this._insert(this._places().filter(place => place <= nearest).length, this.path[nearest]);
  }

  /** Add a point halfway to the next one, for use without a pointer. */
  _addAfter(index) {
    const places = this._places();
    const from = places[index], to = places[index + 1] ?? this.path.length;
    if (from !== undefined) this._insert(index + 1, this.path[Math.round((from + to) / 2) % this.path.length]);
  }

  _insert(index, [x, y]) {
    this._remember();
    this.points.splice(index, 0, [round(x), round(y)]);
    this.selected = index;
    this._showHandles();
    this._focus();
    this._preview();
  }

  _focus() { $('handles').children[this.selected]?.focus(); }

  _showHandles() {
    $('handles').replaceChildren(...(this.points ?? []).map((_, i) => this._handle(i)));
    this._place();
  }

  _handle(i) {
    const button = Object.assign(document.createElement('button'), { type: 'button' });
    button.addEventListener('focus', () => { this.selected = i; this._place(); });
    button.addEventListener('pointerdown', event => {
      event.stopPropagation();
      button.focus();
      button.setPointerCapture(event.pointerId);
      const before = JSON.stringify(this.points);
      const move = ({ clientX, clientY }) => {
        const box = $('bigArea').getBoundingClientRect();
        const at = this._toMeters(clamp(clientX, box.left, box.right), clamp(clientY, box.top, box.bottom));
        this.points[i] = at.map(round);
        this._changed();
      };
      const end = () => {
        button.removeEventListener('pointermove', move);
        if (before !== JSON.stringify(this.points)) this.undoList.push(before);
        this._place();
      };
      button.addEventListener('pointermove', move);
      button.addEventListener('lostpointercapture', end, { once: true });
    });
    button.addEventListener('keydown', event => {
      const step = STEPS[event.key];
      if (step) {
        this._remember();
        this.points[i] = [round(this.points[i][0] + step[0]), round(this.points[i][1] + step[1])];
        this._changed();
      } else if (event.key === 'Delete' || event.key === 'Backspace') {
        this._remove();
      } else return;
      event.preventDefault();
      event.stopPropagation();
    });
    return button;
  }

  /** Put the handles and buttons where they belong now. */
  _place() {
    if (!this.camera || !this.points) return;
    const { clientWidth: width, clientHeight: height } = $('bigArea');
    [...$('handles').children].forEach((handle, i) => {
      const [x, y] = this.points[i];
      handle.style.left = `${width / 2 + (x - this.camera.x) * this.camera.scale}px`;
      handle.style.top = `${height / 2 - (y - this.camera.y) * this.camera.scale}px`;
      handle.classList.toggle('selected', i === this.selected);
      handle.setAttribute('aria-label', `Point ${i + 1} of ${this.points.length}, x ${x}, y ${y}${i ? '' : ', start'}`);
    });
    $('undoPoint').disabled = !this.undoList.length;
    $('addPoint').disabled = this.selected < 0;
    $('removePoint').disabled = this.selected < 0 || this.points.length <= MIN_POINTS;
  }
}
