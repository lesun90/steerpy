// The enlarged top view: the live picture, or the track editor (path and obstacles). Drag to move, scroll or pinch to zoom.
import { $, clamp } from './dom.js';
import { drawTopView, fitCamera } from './topview.js';
import { onDrag } from './gestures.js';
import { hideToast } from './status.js';

const BORDER_M = 12;
const MIN_POINTS = 4;
const round = value => Math.round(value * 10) / 10;
const STEPS = { ArrowLeft: [-1, 0], ArrowRight: [1, 0], ArrowUp: [0, 1], ArrowDown: [0, -1] };
const NEW_OBSTACLE = [2, 1.2];   // length and width in meters, about the size of the sandbox's obstacles
const TURN_DEG = 15;
const SIZE_M = [0.2, 50];        // the smallest and largest length or width of an obstacle
const GRIP_PX = 20;              // the resize grip stays at least this far from the middle of a small obstacle
const SIZE_STEP_M = 0.5;         // the arrow keys on the grip
const RADIANS = Math.PI / 180;
const HINT = 'Drag points and obstacles. Click the path to add a point.';
const CURSORS = ['ew-resize', 'nesw-resize', 'ns-resize', 'nwse-resize'];
/** Heading in degrees, from -180 up to 180. */
const heading = degrees => ((Math.round(degrees) + 180) % 360 + 360) % 360 - 180;

export class BigView {
  /** onSave(changes): called when the reader is done, with { waypoints, obstacles } for those that changed, or null */
  constructor(player, onSave) {
    this.player = player;
    this.onSave = onSave;
    this.camera = null;
    this.points = null;          // the waypoints while editing, else null
    this.obstacles = null;       // [x, y, length, width, heading_deg] while editing, else null
    this.path = null;            // the road through them, from Python
    this.selected = -1;          // a point
    this.picked = -1;            // an obstacle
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
    new ResizeObserver(() => { if (this.open) this._resized(); }).observe(area);

    $('enlarge').addEventListener('click', () => this.show());
    $('closeBig').addEventListener('click', () => this.close(true));
    $('cancelEdit').addEventListener('click', () => this.close(false));
    $('undoPoint').addEventListener('click', () => this._undo());
    $('removePoint').addEventListener('click', () => this._remove());
    $('addPoint').addEventListener('click', () => this._addAfter(this.selected));
    $('addObstacle').addEventListener('click', () => this._addObstacle());
    $('turnObstacle').addEventListener('click', () => this._turn(TURN_DEG));
    this._grip($('resizeObstacle'));
    $('bigView').addEventListener('keydown', event => {
      if (event.key === 'Escape') this.close(false);
    });
  }

  get open() { return !$('bigView').hidden; }
  get editing() { return Boolean(this.points); }

  /**
   * Show the live view, or the editor when there are waypoints to edit.
   * obstacles: [x, y, length, width, heading_deg] each.
   */
  show(waypoints = null, obstacles = []) {
    hideToast();                 // it would cover part of the path
    this.cameFrom = document.activeElement;
    this.points = waypoints && waypoints.map(point => [...point]);
    this.obstacles = waypoints && obstacles.map(row => [...row]);
    this.original = this._text();
    this.path = waypoints && this.player.world.path;
    this.selected = -1;
    this.picked = -1;
    this.undoList = [];
    $('bigView').classList.toggle('editing', this.editing);
    $('bigTitle').textContent = this.editing ? 'TOP VIEW // EDIT TRACK' : 'TOP VIEW // LIVE';
    $('bigText').className = '';
    $('bigText').textContent = this.editing ? HINT : '';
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
    const { points: waypoints, obstacles } = this;
    const before = JSON.parse(this.original);
    $('bigView').hidden = true;
    for (const part of this.covered) part.inert = false;
    this.points = this.obstacles = null;
    this.cameFrom?.focus();
    if (!waypoints) return;
    const changes = {};
    if (JSON.stringify(waypoints) !== JSON.stringify(before.points)) changes.waypoints = waypoints;
    if (JSON.stringify(obstacles) !== JSON.stringify(before.obstacles)) changes.obstacles = obstacles;
    this.onSave(keep && Object.keys(changes).length ? changes : null);
  }

  /** Call once per frame. */
  draw() {
    if (!this.open || !this.camera) return;
    drawTopView($('bigCanvas'), this.player, this.camera,
      this.path && this.editing ? { path: this.path, obstacles: this.obstacles, picked: this.picked } : null);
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
    this.fitted = { width, height, page: [innerWidth, innerHeight].join() };
    this._place();
  }

  /**
   * A hint with more or fewer lines changes the height of the map while the reader drags a point. Then
   * everything stays where it is on the screen. Only a new size of the page fits the track again.
   */
  _resized() {
    const { clientWidth: width, clientHeight: height } = $('bigArea');
    if (!this.editing || !this.camera || this.fitted.page !== [innerWidth, innerHeight].join()) {
      this._fit();
      return;
    }
    // the camera is the middle of the map, and the top left corner is what stays
    this.camera.x += (width - this.fitted.width) / 2 / this.camera.scale;
    this.camera.y -= (height - this.fitted.height) / 2 / this.camera.scale;
    Object.assign(this.fitted, { width, height });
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
        : HINT + (turn === null ? '' : ` Tightest turn ${turn.toFixed(1)} m (car limit ${limit.toFixed(1)} m).`);
      $('bigText').setAttribute('aria-live', 'polite');
      $('bigText').className = tooTight ? 'warn' : '';
      if ($('bigText').textContent !== text) $('bigText').textContent = text;
    }
    if (this.previewAgain && this.points) this._preview();
  }

  _text() { return JSON.stringify({ points: this.points, obstacles: this.obstacles }); }

  _remember() { this.undoList.push(this._text()); }

  _changed() {
    this._place();
    this._preview();
  }

  _undo() {
    const { points, obstacles } = JSON.parse(this.undoList.pop());
    this.points.splice(0, Infinity, ...points);
    this.obstacles.splice(0, Infinity, ...obstacles);
    this.selected = this.picked = -1;
    this._showHandles();
    this._preview();
  }

  /** Remove the chosen point or obstacle. */
  _remove() {
    if (this.picked >= 0) {
      this._remember();
      this.obstacles.splice(this.picked, 1);
      this.picked = Math.min(this.picked, this.obstacles.length - 1);
      this._showHandles();
      this._focus();
      return;
    }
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
    if (best > Math.max(5, 14 / this.camera.scale)) {
      this.selected = this.picked = -1;      // a click on the empty ground lets go of the chosen one
      this._place();
      return;
    }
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
    this.picked = -1;
    this._showHandles();
    this._focus();
    this._preview();
  }

  /** A new obstacle in the middle of the view. */
  _addObstacle() {
    this._remember();
    this.obstacles.push([round(this.camera.x), round(this.camera.y), ...NEW_OBSTACLE, 0]);
    this.picked = this.obstacles.length - 1;
    this.selected = -1;
    this._showHandles();
    this._focus();
  }

  _turn(degrees) {
    const obstacle = this.obstacles[this.picked];
    if (!obstacle) return;
    this._remember();
    obstacle[4] = heading(obstacle[4] + degrees);
    this._place();
  }

  /** The corner grip of the chosen obstacle: dragging it, or its arrow keys, change the length and width. */
  _grip(button) {
    const resize = (length, width) => {
      const obstacle = this.obstacles[this.picked];
      obstacle[2] = round(clamp(length, ...SIZE_M));
      obstacle[3] = round(clamp(width, ...SIZE_M));
      this._place();
    };
    button.addEventListener('pointerdown', event => {
      event.stopPropagation();
      button.focus();
      button.setPointerCapture(event.pointerId);
      const before = this._text();
      const [, , length, width, degrees] = this.obstacles[this.picked];
      const start = this._toMeters(event.clientX, event.clientY);
      const [cos, sin] = [Math.cos(degrees * RADIANS), Math.sin(degrees * RADIANS)];
      // from where it was grabbed, so that a grip pushed out of a small obstacle does not jump
      const move = ({ clientX, clientY }) => {
        const box = $('bigArea').getBoundingClientRect();
        const [x, y] = this._toMeters(clamp(clientX, box.left, box.right), clamp(clientY, box.top, box.bottom));
        const [dx, dy] = [x - start[0], y - start[1]];
        resize(length + 2 * (dx * cos + dy * sin), width + 2 * (dy * cos - dx * sin));
      };
      const end = () => {
        button.removeEventListener('pointermove', move);
        if (before !== this._text()) this.undoList.push(before);
        this._place();
      };
      button.addEventListener('pointermove', move);
      button.addEventListener('lostpointercapture', end, { once: true });
    });
    button.addEventListener('keydown', event => {
      const step = STEPS[event.key];
      const obstacle = this.obstacles?.[this.picked];
      if (step && obstacle) {
        this._remember();
        resize(obstacle[2] + step[0] * SIZE_STEP_M, obstacle[3] + step[1] * SIZE_STEP_M);
      } else if (obstacle && event.key.toLowerCase() === 'r') {
        this._turn(event.shiftKey ? -TURN_DEG : TURN_DEG);
      } else if (event.key === 'Delete' || event.key === 'Backspace') {
        this._remove();
      } else return;
      event.preventDefault();
      event.stopPropagation();
    });
  }

  _focus() {
    if (this.picked >= 0) $('obstacleHandles').children[this.picked]?.focus();
    else $('handles').children[this.selected]?.focus();
  }

  _showHandles() {
    $('handles').replaceChildren(...(this.points ?? []).map((_, i) => this._handle(i, false)));
    $('obstacleHandles').replaceChildren(...(this.obstacles ?? []).map((_, i) => this._handle(i, true)));
    this._place();
  }

  /** The button that moves point i, or obstacle i. */
  _handle(i, isObstacle) {
    const button = Object.assign(document.createElement('button'), { type: 'button' });
    const list = () => (isObstacle ? this.obstacles : this.points);
    const moveTo = (x, y) => {
      list()[i].splice(0, 2, round(x), round(y));
      if (isObstacle) this._place();
      else this._changed();
    };
    button.addEventListener('focus', () => {
      [this.selected, this.picked] = isObstacle ? [-1, i] : [i, -1];
      this._place();
    });
    button.addEventListener('pointerdown', event => {
      event.stopPropagation();
      button.focus();
      button.setPointerCapture(event.pointerId);
      const before = this._text();
      const move = ({ clientX, clientY }) => {
        const box = $('bigArea').getBoundingClientRect();
        moveTo(...this._toMeters(clamp(clientX, box.left, box.right), clamp(clientY, box.top, box.bottom)));
      };
      const end = () => {
        button.removeEventListener('pointermove', move);
        if (before !== this._text()) this.undoList.push(before);
        this._place();
      };
      button.addEventListener('pointermove', move);
      button.addEventListener('lostpointercapture', end, { once: true });
    });
    button.addEventListener('keydown', event => {
      const step = STEPS[event.key];
      if (step) {
        this._remember();
        const [x, y] = list()[i];
        moveTo(x + step[0], y + step[1]);
      } else if (isObstacle && event.key.toLowerCase() === 'r') {
        this._turn(event.shiftKey ? -TURN_DEG : TURN_DEG);
      } else if (event.key === 'Delete' || event.key === 'Backspace') {
        this._remove();
      } else return;
      event.preventDefault();
      event.stopPropagation();
    });
    return button;
  }

  /** The resize grip at the corner of the chosen obstacle, front left; out from the middle when the obstacle is small. */
  _placeGrip(put) {
    const grip = $('resizeObstacle');
    const obstacle = this.obstacles[this.picked];
    grip.hidden = !obstacle;
    if (!obstacle) return;
    const [x, y, length, width, degrees] = obstacle;
    const [cos, sin] = [Math.cos(degrees * RADIANS), Math.sin(degrees * RADIANS)];
    const corner = [length / 2 * cos - width / 2 * sin, length / 2 * sin + width / 2 * cos];
    const away = Math.hypot(...corner);
    const stretch = Math.max(1, GRIP_PX / this.camera.scale / away);
    put(grip, x + corner[0] * stretch, y + corner[1] * stretch);
    const screenDeg = Math.atan2(corner[1], corner[0]) / RADIANS;      // y is up on the screen too
    grip.style.cursor = CURSORS[Math.round(((screenDeg % 180) + 180) % 180 / 45) % 4];
    grip.setAttribute('aria-label', `Size of obstacle ${this.picked + 1}: ${length} by ${width} m. `
      + 'Left and right arrows change the length, up and down the width. R turns it.');
  }

  /** Put the handles and buttons where they belong now. */
  _place() {
    if (!this.camera || !this.points) return;
    const { clientWidth: width, clientHeight: height } = $('bigArea');
    const put = (handle, x, y) => {
      handle.style.left = `${width / 2 + (x - this.camera.x) * this.camera.scale}px`;
      handle.style.top = `${height / 2 - (y - this.camera.y) * this.camera.scale}px`;
    };
    [...$('handles').children].forEach((handle, i) => {
      const [x, y] = this.points[i];
      put(handle, x, y);
      handle.classList.toggle('selected', i === this.selected);
      handle.setAttribute('aria-label', `Point ${i + 1} of ${this.points.length}, x ${x}, y ${y}${i ? '' : ', start'}`);
    });
    [...$('obstacleHandles').children].forEach((handle, i) => {
      const [x, y, length, breadth, degrees] = this.obstacles[i];
      put(handle, x, y);
      handle.classList.toggle('selected', i === this.picked);
      handle.setAttribute('aria-label',
        `Obstacle ${i + 1} of ${this.obstacles.length}, x ${x}, y ${y}, ${length} by ${breadth} m, heading ${degrees}°. R turns it.`);
    });
    this._placeGrip(put);
    $('undoPoint').disabled = !this.undoList.length;
    $('addPoint').disabled = this.selected < 0;
    $('removePoint').disabled = this.picked < 0 && (this.selected < 0 || this.points.length <= MIN_POINTS);
    $('turnObstacle').disabled = this.picked < 0;
  }
}
