// The enlarged top view: the live picture, or the track editor (path, obstacles, crosswalks and movers). Drag to move, scroll or pinch to zoom.
import { $, clamp } from './dom.js';
import { drawTopView, fitCamera } from './topview.js';
import { onDrag } from './gestures.js';
import { hideToast } from './status.js';

const BORDER_M = 12;
const MIN_POINTS = 4;
const round = value => Math.round(value * 10) / 10;
const STEPS = { ArrowLeft: [-1, 0], ArrowRight: [1, 0], ArrowUp: [0, 1], ArrowDown: [0, -1] };
const NEW_OBSTACLE = [2, 1.2];   // length and width in meters, about the size of the sandbox's obstacles
const CROSSWALK_WIDTH_M = 4;     // a new crosswalk, along the road; its length is across the road, the road's width
const TURN_DEG = 15;
const SIZE_M = [0.2, 50];        // the smallest and largest length or width of an obstacle or crosswalk
const GRIP_PX = 20;              // the resize grip stays at least this far from the middle of a small obstacle
const CROSSWALK_HANDLE_PX = 22;  // a crosswalk's handle, out from its middle, where a waypoint often is
const SIZE_STEP_M = 0.5;         // the arrow keys on the grip
const RADIANS = Math.PI / 180;
const HINT = 'Drag points, obstacles and crosswalks. Click the path to add a point.';
const MOVER_STEP_M = 10;         // a new moving obstacle's route, and a point added at the end of one
const SPEED_LIMITS = [0, 30];    // m/s, for the speed field
const CURSORS = ['ew-resize', 'nesw-resize', 'ns-resize', 'nwse-resize'];
const NONE = [null, -1];
const HANDLES = { points: 'handles', obstacles: 'obstacleHandles', crosswalks: 'crosswalkHandles' };
const NAMES = { obstacles: 'Obstacle', crosswalks: 'Crosswalk' };
/** Heading in degrees, from -180 up to 180. */
const heading = degrees => ((Math.round(degrees) + 180) % 360 + 360) % 360 - 180;

export class BigView {
  /** onSave(changes): called when the reader is done, with { waypoints, obstacles, crosswalks, moving_obstacles } for those that changed, or null */
  constructor(player, onSave) {
    this.player = player;
    this.onSave = onSave;
    this.camera = null;
    this.points = null;          // the waypoints while editing, else null
    this.obstacles = null;       // [x, y, length, width, heading_deg] while editing, else null
    this.crosswalks = null;      // the same, length across the road
    this.movers = null;          // moving obstacles as world_config.py has them, route [[x, y, speed], ...]
    this.path = null;            // the road through them, from Python
    this.selected = -1;          // a point
    this.picked = NONE;          // an obstacle or a crosswalk: ['obstacles' or 'crosswalks', index]
    this.mover = [-1, -1];       // a moving obstacle, and the point of its route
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
    $('addCrosswalk').addEventListener('click', () => this._addCrosswalk());
    $('turnObstacle').addEventListener('click', () => this._turn(TURN_DEG));
    $('addCar').addEventListener('click', () => this._addMover('car'));
    $('addPedestrian').addEventListener('click', () => this._addMover('pedestrian'));
    $('moverSpeed').addEventListener('change', () => this._setSpeed(Number($('moverSpeed').value)));
    this._grip($('resizeObstacle'));
    $('bigView').addEventListener('keydown', event => {
      if (event.key === 'Escape') this.close(false);
    });
  }

  get open() { return !$('bigView').hidden; }
  get editing() { return Boolean(this.points); }

  /**
   * Show the live view, or the editor when there are waypoints to edit.
   * obstacles, crosswalks: [x, y, length, width, heading_deg] each. movers: as world.moving_obstacles has them.
   */
  show(waypoints = null, obstacles = [], movers = [], crosswalks = []) {
    hideToast();                 // it would cover part of the path
    this.cameFrom = document.activeElement;
    this.points = waypoints && waypoints.map(point => [...point]);
    this.obstacles = waypoints && obstacles.map(row => [...row]);
    this.crosswalks = waypoints && crosswalks.map(row => [...row]);
    this.movers = waypoints && movers.map(mover => ({ ...mover, route: mover.route.map(point => [...point]) }));
    this.original = this._text();
    this.path = waypoints && this.player.world.path;
    this.selected = -1;
    this.picked = NONE;
    this.mover = [-1, -1];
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
    const { points: waypoints, obstacles, crosswalks, movers } = this;
    const before = JSON.parse(this.original);
    $('bigView').hidden = true;
    for (const part of this.covered) part.inert = false;
    this.points = this.obstacles = this.crosswalks = this.movers = null;
    this.cameFrom?.focus();
    if (!waypoints) return;
    const changes = {};
    if (JSON.stringify(waypoints) !== JSON.stringify(before.points)) changes.waypoints = waypoints;
    if (JSON.stringify(obstacles) !== JSON.stringify(before.obstacles)) changes.obstacles = obstacles;
    if (JSON.stringify(crosswalks) !== JSON.stringify(before.crosswalks)) changes.crosswalks = crosswalks;
    if (JSON.stringify(movers) !== JSON.stringify(before.movers)) changes.moving_obstacles = movers;
    this.onSave(keep && Object.keys(changes).length ? changes : null);
  }

  /** Call once per frame. */
  draw() {
    if (!this.open || !this.camera) return;
    drawTopView($('bigCanvas'), this.player, this.camera,
      this.path && this.editing
        ? { path: this.path, obstacles: this.obstacles, crosswalks: this.crosswalks, picked: this.picked, movers: this.movers, moverPicked: this.mover[0] }
        : null);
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

  _text() { return JSON.stringify({ points: this.points, obstacles: this.obstacles, crosswalks: this.crosswalks, movers: this.movers }); }

  /** The chosen obstacle or crosswalk, [x, y, length, width, heading_deg], or undefined. */
  _rectangle() { return this[this.picked[0]]?.[this.picked[1]]; }

  _remember() { this.undoList.push(this._text()); }

  _changed() {
    this._place();
    this._preview();
  }

  _undo() {
    const { points, obstacles, crosswalks, movers } = JSON.parse(this.undoList.pop());
    this.points.splice(0, Infinity, ...points);
    this.obstacles.splice(0, Infinity, ...obstacles);
    this.crosswalks.splice(0, Infinity, ...crosswalks);
    this.movers.splice(0, Infinity, ...movers);
    this.selected = -1;
    this.picked = NONE;
    this.mover = [-1, -1];
    this._showHandles();
    this._preview();
  }

  /** Remove the chosen point, obstacle or crosswalk. For a moving obstacle: a point of its route, or all of it when its route has no point to spare. */
  _remove() {
    const [m, k] = this.mover;
    if (m >= 0) {
      this._remember();
      const { route } = this.movers[m];
      if (route.length > 2) {
        route.splice(k, 1);
        this.mover = [m, Math.min(k, route.length - 1)];
      } else {
        this.movers.splice(m, 1);
        this.mover = this.movers.length ? [Math.min(m, this.movers.length - 1), 0] : [-1, -1];
      }
      this._showHandles();
      this._focus();
      return;
    }
    if (this._rectangle()) {
      this._remember();
      const [name, i] = this.picked, list = this[name];
      list.splice(i, 1);
      this.picked = list.length ? [name, Math.min(i, list.length - 1)] : NONE;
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
      this.selected = -1;                    // a click on the empty ground lets go of the chosen one
      this.picked = NONE;
      this.mover = [-1, -1];
      this._place();
      return;
    }
    this._insert(this._places().filter(place => place <= nearest).length, this.path[nearest]);
  }

  /** Add a point halfway to the next one, for use without a pointer. A moving obstacle's last point gets one further on. */
  _addAfter(index) {
    const [m, k] = this.mover;
    if (m >= 0) {
      const { route, loop } = this.movers[m];
      const [x, y, speed] = route[k], next = route[k + 1] ?? (loop ? route[0] : null);
      let ahead;
      if (next) ahead = [(x + next[0]) / 2, (y + next[1]) / 2];
      else {
        // the last point of a route that does not loop: on, the way the route was going
        const [px, py] = route[k - 1], length = Math.hypot(x - px, y - py) || 1;
        ahead = [x + (x - px) / length * MOVER_STEP_M, y + (y - py) / length * MOVER_STEP_M];
      }
      this._remember();
      route.splice(k + 1, 0, [round(ahead[0]), round(ahead[1]), speed]);
      this.mover = [m, k + 1];
      this._showHandles();
      this._focus();
      return;
    }
    const places = this._places();
    const from = places[index], to = places[index + 1] ?? this.path.length;
    if (from !== undefined) this._insert(index + 1, this.path[Math.round((from + to) / 2) % this.path.length]);
  }

  _insert(index, [x, y]) {
    this._remember();
    this.points.splice(index, 0, [round(x), round(y)]);
    this.selected = index;
    this.picked = NONE;
    this.mover = [-1, -1];
    this._showHandles();
    this._focus();
    this._preview();
  }

  /** A new obstacle in the middle of the view. */
  _addObstacle() {
    this._remember();
    this.obstacles.push([round(this.camera.x), round(this.camera.y), ...NEW_OBSTACLE, 0]);
    this._chooseLast('obstacles');
  }

  /** A new crosswalk across the road, at the point of the path nearest the middle of the view. */
  _addCrosswalk() {
    const { camera, path } = this;
    let nearest = 0, best = Infinity;
    path.forEach(([x, y], i) => {
      const distance = Math.hypot(x - camera.x, y - camera.y);
      if (distance < best) [best, nearest] = [distance, i];
    });
    const [x, y] = path[nearest];
    const [ax, ay] = path[Math.max(0, nearest - 1)], [bx, by] = path[Math.min(path.length - 1, nearest + 1)];
    // its length goes across the road, so it faces a quarter turn from the road
    const across = heading(Math.atan2(by - ay, bx - ax) / RADIANS + 90);
    this._remember();
    this.crosswalks.push([round(x), round(y), round(this.player.world.width), CROSSWALK_WIDTH_M, across]);
    this._chooseLast('crosswalks');
  }

  /** Choose the last one of this list, which was just added. */
  _chooseLast(name) {
    this.picked = [name, this[name].length - 1];
    this.selected = -1;
    this.mover = [-1, -1];
    this._showHandles();
    this._focus();
  }

  /** A new car or pedestrian in the middle of the view, going right, with the size and speed Python gives that kind. */
  _addMover(kind) {
    const { length, width, speed } = this.player.world.mover_kinds[kind];
    const [x, y] = [round(this.camera.x), round(this.camera.y)];
    const half = kind === 'car' ? MOVER_STEP_M : MOVER_STEP_M / 2;
    this._remember();
    this.movers.push({
      kind, speed, length, width, start_s: 0, trigger_m: null, loop: false,
      route: [[round(x - half), y, speed], [round(x + half), y, speed]],
    });
    this.mover = [this.movers.length - 1, 0];
    this.selected = -1;
    this.picked = NONE;
    this._showHandles();
    this._focus();
  }

  /** The speed at the chosen point of a moving obstacle's route. */
  _setSpeed(speed) {
    const [m, k] = this.mover;
    if (m < 0 || !Number.isFinite(speed)) return this._place();
    this._remember();
    this.movers[m].route[k][2] = round(clamp(speed, ...SPEED_LIMITS));
    this._place();
  }

  _turn(degrees) {
    const rectangle = this._rectangle();
    if (!rectangle) return;
    this._remember();
    rectangle[4] = heading(rectangle[4] + degrees);
    this._place();
  }

  /** The corner grip of the chosen obstacle or crosswalk: dragging it, or its arrow keys, change the length and width. */
  _grip(button) {
    const resize = (length, width) => {
      const rectangle = this._rectangle();
      rectangle[2] = round(clamp(length, ...SIZE_M));
      rectangle[3] = round(clamp(width, ...SIZE_M));
      this._place();
    };
    button.addEventListener('pointerdown', event => {
      event.stopPropagation();
      button.focus();
      button.setPointerCapture(event.pointerId);
      const before = this._text();
      const [, , length, width, degrees] = this._rectangle();
      const start = this._toMeters(event.clientX, event.clientY);
      const [cos, sin] = [Math.cos(degrees * RADIANS), Math.sin(degrees * RADIANS)];
      // from where it was grabbed, so that a grip pushed out of a small one does not jump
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
      const rectangle = this._rectangle();
      if (step && rectangle) {
        this._remember();
        resize(rectangle[2] + step[0] * SIZE_STEP_M, rectangle[3] + step[1] * SIZE_STEP_M);
      } else if (rectangle && event.key.toLowerCase() === 'r') {
        this._turn(event.shiftKey ? -TURN_DEG : TURN_DEG);
      } else if (event.key === 'Delete' || event.key === 'Backspace') {
        this._remove();
      } else return;
      event.preventDefault();
      event.stopPropagation();
    });
  }

  _focus() {
    const [m, k] = this.mover;
    if (m >= 0) this._moverHandles().find(handle => handle.dataset.at === `${m} ${k}`)?.focus();
    else if (this._rectangle()) $(HANDLES[this.picked[0]]).children[this.picked[1]]?.focus();
    else $('handles').children[this.selected]?.focus();
  }

  _showHandles() {
    for (const [name, id] of Object.entries(HANDLES)) $(id).replaceChildren(...(this[name] ?? []).map((_, i) => this._handle(i, name)));
    $('moverHandles').replaceChildren(...(this.movers ?? []).flatMap((mover, m) => mover.route.map((_, k) => this._moverHandle(m, k))));
    this._place();
  }

  _moverHandles() { return [...$('moverHandles').children]; }

  /** The button that moves point k of moving obstacle m's route. The first point is where it starts. */
  _moverHandle(m, k) {
    const button = Object.assign(document.createElement('button'), { type: 'button' });
    button.dataset.at = `${m} ${k}`;
    const moveTo = (x, y) => {
      this.movers[m].route[k].splice(0, 2, round(x), round(y));
      this._place();
    };
    button.addEventListener('focus', () => {
      this.mover = [m, k];
      this.selected = -1;
      this.picked = NONE;
      this._place();
    });
    this._draggable(button, moveTo, () => this.movers[m].route[k]);
    button.addEventListener('keydown', event => {
      const step = STEPS[event.key];
      if (step) {
        this._remember();
        const [x, y] = this.movers[m].route[k];
        moveTo(x + step[0], y + step[1]);
      } else if (event.key === 'Delete' || event.key === 'Backspace') {
        this._remove();
      } else return;
      event.preventDefault();
      event.stopPropagation();
    });
    return button;
  }

  /**
   * Dragging the button moves what it holds as far as the pointer moves: moveTo(x, y) in meters, from where it
   * is, from() = [x, y]. So a handle that sits out from its middle does not jump. One drag is one step to undo.
   */
  _draggable(button, moveTo, from) {
    button.addEventListener('pointerdown', event => {
      event.stopPropagation();
      button.focus();
      button.setPointerCapture(event.pointerId);
      const before = this._text();
      const start = this._toMeters(event.clientX, event.clientY), [x0, y0] = from();
      const move = ({ clientX, clientY }) => {
        const box = $('bigArea').getBoundingClientRect();
        const [x, y] = this._toMeters(clamp(clientX, box.left, box.right), clamp(clientY, box.top, box.bottom));
        moveTo(x0 + x - start[0], y0 + y - start[1]);
      };
      const end = () => {
        button.removeEventListener('pointermove', move);
        if (before !== this._text()) this.undoList.push(before);
        this._place();
      };
      button.addEventListener('pointermove', move);
      button.addEventListener('lostpointercapture', end, { once: true });
    });
  }

  /** The button that moves item i of this list: 'points', 'obstacles' or 'crosswalks'. */
  _handle(i, name) {
    const button = Object.assign(document.createElement('button'), { type: 'button' });
    const isPoint = name === 'points';
    const list = () => this[name];
    const moveTo = (x, y) => {
      list()[i].splice(0, 2, round(x), round(y));
      if (isPoint) this._changed();
      else this._place();
    };
    button.addEventListener('focus', () => {
      this.selected = isPoint ? i : -1;
      this.picked = isPoint ? NONE : [name, i];
      this.mover = [-1, -1];
      this._place();
    });
    this._draggable(button, moveTo, () => list()[i]);
    button.addEventListener('keydown', event => {
      const step = STEPS[event.key];
      if (step) {
        this._remember();
        const [x, y] = list()[i];
        moveTo(x + step[0], y + step[1]);
      } else if (!isPoint && event.key.toLowerCase() === 'r') {
        this._turn(event.shiftKey ? -TURN_DEG : TURN_DEG);
      } else if (event.key === 'Delete' || event.key === 'Backspace') {
        this._remove();
      } else return;
      event.preventDefault();
      event.stopPropagation();
    });
    return button;
  }

  /** The resize grip at the corner of the chosen obstacle or crosswalk, front left; out from the middle when it is small. */
  _placeGrip(put) {
    const grip = $('resizeObstacle');
    const rectangle = this._rectangle();
    grip.hidden = !rectangle;
    if (!rectangle) return;
    const [x, y, length, width, degrees] = rectangle;
    const [cos, sin] = [Math.cos(degrees * RADIANS), Math.sin(degrees * RADIANS)];
    const corner = [length / 2 * cos - width / 2 * sin, length / 2 * sin + width / 2 * cos];
    const away = Math.hypot(...corner);
    const stretch = Math.max(1, GRIP_PX / this.camera.scale / away);
    put(grip, x + corner[0] * stretch, y + corner[1] * stretch);
    const screenDeg = Math.atan2(corner[1], corner[0]) / RADIANS;      // y is up on the screen too
    grip.style.cursor = CURSORS[Math.round(((screenDeg % 180) + 180) % 180 / 45) % 4];
    grip.setAttribute('aria-label', `Size of ${NAMES[this.picked[0]].toLowerCase()} ${this.picked[1] + 1}: ${length} by ${width} m. `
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
    for (const name of ['obstacles', 'crosswalks']) {
      [...$(HANDLES[name]).children].forEach((handle, i) => {
        const [x, y, length, breadth, degrees] = this[name][i];
        if (name === 'obstacles') put(handle, x, y);
        else {
          // back along its length, away from the resize grip
          const away = -Math.max(length / 4, CROSSWALK_HANDLE_PX / this.camera.scale);
          put(handle, x + away * Math.cos(degrees * RADIANS), y + away * Math.sin(degrees * RADIANS));
        }
        handle.classList.toggle('selected', this.picked[0] === name && this.picked[1] === i);
        handle.setAttribute('aria-label',
          `${NAMES[name]} ${i + 1} of ${this[name].length}, x ${x}, y ${y}, ${length} by ${breadth} m, heading ${degrees}°. R turns it.`);
      });
    }
    const [m, k] = this.mover;
    for (const handle of this._moverHandles()) {
      const [i, j] = handle.dataset.at.split(' ').map(Number);
      const mover = this.movers[i], [x, y, speed] = mover.route[j];
      put(handle, x, y);
      handle.classList.toggle('selected', i === m && j === k);
      handle.classList.toggle('start', j === 0);
      handle.setAttribute('aria-label', `Moving ${mover.kind} ${i + 1}, ${j ? `route point ${j + 1}` : 'start'}`
        + ` of ${mover.route.length}, x ${x}, y ${y}, ${speed} m/s`);
    }
    this._placeGrip(put);
    $('moverSpeedBox').hidden = m < 0;
    if (m >= 0 && document.activeElement !== $('moverSpeed')) $('moverSpeed').value = this.movers[m].route[k][2];
    $('undoPoint').disabled = !this.undoList.length;
    $('addPoint').disabled = this.selected < 0 && m < 0;
    const rectangle = Boolean(this._rectangle());
    $('removePoint').disabled = !rectangle && m < 0 && (this.selected < 0 || this.points.length <= MIN_POINTS);
    $('turnObstacle').disabled = !rectangle;
  }
}
