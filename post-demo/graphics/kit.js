// What the interactive graphics share: a canvas that fits its place, sliders, buttons, dragging, and a line that says
// what the picture shows. A graphic is a module with a default export (host, options) => void; host is the element with
// data-graphic, options its other data attributes. See assets/js/steps.js for where they are shown.

export const COLORS = {
  ink: '#2a2b29', soft: '#625e4f', faint: '#b8b19c', rule: '#2a2b2926', paper: '#f0ebdd', road: '#ddd3ba',
  orange: '#e36b24', orangeText: '#a3420c', bad: '#a32014', good: '#4e7a2f', blue: '#2f6f9f', purple: '#6d4c8f',
};
const FONT = '"IBM Plex Mono", ui-monospace, monospace';

export const clamp = (value, low, high) => Math.max(low, Math.min(high, value));
export const range = count => Array.from({ length: count }, (_, i) => i);

/** Random numbers that are the same on every visit, so that a text can speak about them. */
export function dice(seed) {
  let state = seed;
  return () => {
    state = (state * 1664525 + 1013904223) % 4294967296;
    return state / 4294967296;
  };
}

export class Graphic {
  /** label: what the picture is, for a screen reader. draw(pen): called whenever something changed. */
  constructor(host, { label, draw }) {
    this.host = host;
    this._draw = draw;
    this._step = null;
    host.classList.add('graphic');
    this.canvas = document.createElement('canvas');
    this.canvas.setAttribute('role', 'img');
    this.canvas.setAttribute('aria-label', label);
    this.area = document.createElement('div');
    this.area.className = 'graphic-area';
    this.area.append(this.canvas);
    this.said = document.createElement('p');
    this.said.className = 'graphic-says';
    this.said.setAttribute('role', 'status');
    this.controls = document.createElement('div');
    this.controls.className = 'graphic-controls';
    host.replaceChildren(this.area, this.said, this.controls);
    new ResizeObserver(() => this.redraw()).observe(this.area);
  }

  /** Returns an object whose value is the slider's. */
  slider(name, { min, max, step, value, unit = '' }, onChange = () => {}) {
    const label = document.createElement('label');
    const input = Object.assign(document.createElement('input'), { type: 'range', min, max, step, value });
    input.value = value;
    const shown = document.createElement('output');
    const state = { value };
    const show = () => { shown.textContent = `${state.value}${unit && ' ' + unit}`; };
    input.addEventListener('input', () => {
      state.value = Number(input.value);
      show();
      onChange(state.value);
      this.redraw();
    });
    state.set = next => {
      input.value = next;
      state.value = Number(input.value);
      show();
    };
    const title = document.createElement('span');
    title.textContent = name;
    label.append(title, input, shown);
    this.controls.append(label);
    show();
    return state;
  }

  button(text, onClick) {
    const button = Object.assign(document.createElement('button'), { type: 'button', className: 'btn', textContent: text });
    button.addEventListener('click', () => { onClick(); this.redraw(); });
    this.controls.append(button);
    return button;
  }

  /** One sentence about what the picture shows now. */
  say(text) {
    if (this.said.textContent !== text) this.said.textContent = text;
  }

  redraw() {
    if (this._asked) return;
    this._asked = true;
    requestAnimationFrame(() => { this._asked = false; this._paint(); });
  }

  /** step(seconds): called for every frame until it returns false. */
  animate(step) {
    const running = this._step !== null;
    this._step = step;
    if (running) return;
    let last = null;
    const frame = now => {
      const seconds = last === null ? 0 : Math.min(0.05, (now - last) / 1000);
      last = now;
      // hidden, such as on another step: wait
      const seen = this.canvas.clientWidth > 0;
      if (seen && this._step && this._step(seconds) === false) this._step = null;
      if (seen) this._paint();
      if (this._step) requestAnimationFrame(frame);
    };
    requestAnimationFrame(frame);
  }

  stop() { this._step = null; }

  /** grab(x, y) returns what is there or null; move(what, x, y) moves it. Pixels in the canvas. */
  onDrag(grab, move) {
    let held = null;
    const at = event => {
      const box = this.canvas.getBoundingClientRect();
      return [event.clientX - box.left, event.clientY - box.top];
    };
    this.canvas.addEventListener('pointerdown', event => {
      held = grab(...at(event));
      if (held === null) return;
      this.canvas.setPointerCapture(event.pointerId);
      move(held, ...at(event));
      this.redraw();
    });
    this.canvas.addEventListener('pointermove', event => {
      if (held === null) {
        this.canvas.style.cursor = event.pointerType === 'mouse' && grab(...at(event)) !== null ? 'grab' : '';
        return;
      }
      move(held, ...at(event));
      this.redraw();
    });
    for (const type of ['pointerup', 'pointercancel']) this.canvas.addEventListener(type, () => { held = null; });
    this.canvas.style.touchAction = 'pan-y';
  }

  _paint() {
    const { clientWidth: width, clientHeight: height } = this.area;
    if (!width || !height) return;
    const ratio = window.devicePixelRatio || 1;
    if (this.canvas.width !== Math.round(width * ratio) || this.canvas.height !== Math.round(height * ratio)) {
      this.canvas.width = Math.round(width * ratio);
      this.canvas.height = Math.round(height * ratio);
    }
    const ctx = this.canvas.getContext('2d');
    ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
    ctx.clearRect(0, 0, width, height);
    ctx.lineCap = ctx.lineJoin = 'round';
    this._draw(new Pen(ctx, width, height));
  }
}

/** Short words for the few shapes that the graphics are made of. Pixels. */
export class Pen {
  constructor(ctx, width, height) { Object.assign(this, { ctx, width, height }); }

  line(points, color = COLORS.ink, width = 2, dash = []) {
    const { ctx } = this;
    ctx.beginPath();
    for (const [x, y] of points) ctx.lineTo(x, y);
    ctx.strokeStyle = color;
    ctx.lineWidth = width;
    ctx.setLineDash(dash);
    ctx.stroke();
    ctx.setLineDash([]);
  }

  area(points, color) {
    const { ctx } = this;
    ctx.beginPath();
    for (const [x, y] of points) ctx.lineTo(x, y);
    ctx.closePath();
    ctx.fillStyle = color;
    ctx.fill();
  }

  dot(x, y, radius, color, edge = null) {
    const { ctx } = this;
    ctx.beginPath();
    ctx.arc(x, y, radius, 0, 2 * Math.PI);
    ctx.fillStyle = color;
    ctx.fill();
    if (edge) {
      ctx.strokeStyle = edge;
      ctx.lineWidth = 1.5;
      ctx.stroke();
    }
  }

  /** A rectangle around its middle, turned by angle (radians, on the screen). */
  box(x, y, length, width, color, angle = 0, edge = null) {
    const { ctx } = this;
    ctx.save();
    ctx.translate(x, y);
    ctx.rotate(angle);
    ctx.beginPath();
    ctx.roundRect(-length / 2, -width / 2, length, width, Math.min(5, width / 4));
    ctx.fillStyle = color;
    ctx.fill();
    if (edge) {
      ctx.strokeStyle = edge;
      ctx.lineWidth = 1.5;
      ctx.stroke();
    }
    ctx.restore();
  }

  car(x, y, length, angle = 0) {
    this.box(x, y, length, length * 0.44, COLORS.orange, angle, COLORS.ink);
    const reach = length * 0.16;
    this.box(x + Math.cos(angle) * reach, y + Math.sin(angle) * reach, length * 0.16, length * 0.34, '#203a4a', angle);
  }

  arrow(from, to, color = COLORS.ink, width = 2.5) {
    const angle = Math.atan2(to[1] - from[1], to[0] - from[0]);
    if (Math.hypot(to[0] - from[0], to[1] - from[1]) < 3) return;
    this.line([from, to], color, width);
    const side = turn => [to[0] - 9 * Math.cos(angle + turn), to[1] - 9 * Math.sin(angle + turn)];
    this.line([side(0.5), to, side(-0.5)], color, width);
  }

  text(text, x, y, { color = COLORS.ink, size = 13, align = 'left', bold = false } = {}) {
    const { ctx } = this;
    ctx.font = `${bold ? '600 ' : ''}${size}px ${FONT}`;
    ctx.textAlign = align;
    ctx.textBaseline = 'middle';
    ctx.fillStyle = color;
    ctx.fillText(text, x, y);
  }
}
