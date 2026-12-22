// Plots that the reader's code draws into with drawLine(..., panel="SL"): points that are not (x, y) on
// the ground, such as (s, l) or (t, s). A panel shows while code draws into it, under the other plots.
// Its axes fit what is drawn, at round numbers, and stay put while that changes a little. The pointer
// shows the numbers under it.
import { $, clamp, fitCanvas } from './dom.js';
import { drawNote, pointers } from './pointers.js';

const LEFT = 30, RIGHT = 8, TOP = 7;       // room around the lines, pixels, as in the plots
const AXIS = 16;                           // for the numbers across, when the panel is tall enough
const PIXELS_PER_WIDTH = 12;               // a width of 0.1, as in the top view, is about 1 pixel
const TICK_PX = [22, 48];                  // up and across: room for each number, at least
const MARGIN = 0.04;                       // of an axis, on either side of what is drawn
const SHRINK = 0.6;                        // an axis shrinks once what is drawn needs less than this share of it
const cards = new Map();                   // name -> its section on the page

/** state.panels: {name: {axes: [across, up] or null, lines: [{points, width, color}]}}. */
export function drawPanels(state) {
  const panels = state.panels ?? {};
  for (const [name, card] of cards) {
    if (!panels[name]?.lines.length) {
      card.remove();
      cards.delete(name);
    }
  }
  for (const [name, panel] of Object.entries(panels)) {
    if (!panel.lines.length) continue;
    const card = cards.get(name) ?? addCard(name);
    showAxes(card, panel.axes);
    draw(card, panel.lines, panel.axes ?? ['x', 'y']);
  }
}

function addCard(name) {
  const card = document.createElement('section');
  card.className = 'card plot panel';
  card.dataset.panel = name;
  const title = document.createElement('h2');
  title.append(name, ' ');
  const unit = document.createElement('span');
  unit.className = 'unit';
  title.append(unit);
  const canvas = document.createElement('canvas');
  canvas.setAttribute('role', 'img');
  canvas.setAttribute('aria-label', `${name}: the lines that the code draws into this panel`);
  card.append(title, canvas);
  canvas.addEventListener('pointermove', event => { card.pointer = [event.offsetX, event.offsetY]; });
  canvas.addEventListener('pointerleave', () => { card.pointer = null; });
  $('panels').append(card);
  cards.set(name, card);
  return card;
}

function showAxes(card, axes) {
  const text = axes ? `${axes[0]} across, ${axes[1]} up` : '';
  const unit = card.querySelector('.unit');
  if (unit.textContent !== text) unit.textContent = text;
}

function draw(card, lines, axes) {
  const canvas = card.querySelector('canvas');
  const area = fitCanvas(canvas);
  if (!area) return;
  const { ctx, width, height } = area;
  const bottom = height - (height > 90 ? AXIS : 4);
  const right = width - RIGHT;
  const most = [(right - LEFT) / TICK_PX[1], (bottom - TOP) / TICK_PX[0]].map(count => clamp(Math.floor(count), 2, 10));
  card.ranges = [0, 1].map(i => steady(card.ranges?.[i], extent(lines, i), most[i]));
  const [[x0, x1, xStep], [y0, y1, yStep]] = card.ranges;
  const toX = x => LEFT + (x - x0) / (x1 - x0) * (right - LEFT);
  const toY = y => TOP + (y1 - y) / (y1 - y0) * (bottom - TOP);
  ctx.font = '12px "IBM Plex Mono", monospace';

  // a line at each round number; zero a little darker
  ctx.lineWidth = 1;
  ctx.fillStyle = '#4b4a43';
  ctx.textAlign = 'right';
  ctx.textBaseline = 'middle';
  for (const tick of ticks(y0, y1, yStep)) {
    ctx.strokeStyle = tick === 0 ? '#2a2b2966' : '#2a2b292e';
    stroke(ctx, [[LEFT, toY(tick)], [right, toY(tick)]]);
    ctx.fillText(label(tick), LEFT - 5, toY(tick));
  }
  const showsAcross = bottom === height - AXIS;
  ctx.textBaseline = 'alphabetic';
  ctx.textAlign = 'center';
  let lastText = -Infinity;
  for (const tick of ticks(x0, x1, xStep)) {
    ctx.strokeStyle = tick === 0 ? '#2a2b2966' : '#2a2b2917';
    stroke(ctx, [[toX(tick), TOP], [toX(tick), bottom]]);
    const text = label(tick), half = ctx.measureText(text).width / 2;
    const at = clamp(toX(tick), LEFT + half, width - half - 1);
    if (!showsAcross || at - half < lastText + 8) continue;
    ctx.fillText(text, at, height - 3);
    lastText = at + half;
  }

  ctx.save();
  ctx.beginPath();
  ctx.rect(LEFT, 0, right - LEFT, bottom + 1);
  ctx.clip();
  ctx.lineJoin = ctx.lineCap = 'round';
  for (const line of lines) {
    ctx.strokeStyle = line.color;
    ctx.lineWidth = Math.max(1, line.width * PIXELS_PER_WIDTH);
    stroke(ctx, line.points.map(([x, y]) => [toX(x), toY(y)]));
  }
  ctx.restore();
  for (const note of pointers.notes) if (note.on === card.dataset.panel) drawNote(ctx, note, toX(note.at[0]), toY(note.at[1]), width, bottom);
  if (card.pointer) drawPointer(ctx, card.pointer, axes, { width, right, bottom, x0, x1, y0, y1 });
}

/** A cross at the pointer, and the numbers there, as in the speed and steering plots. */
function drawPointer(ctx, [px, py], axes, { width, right, bottom, x0, x1, y0, y1 }) {
  if (px < LEFT || px > right || py < TOP || py > bottom) return;
  const x = x0 + (px - LEFT) / (right - LEFT) * (x1 - x0);
  const y = y1 - (py - TOP) / (bottom - TOP) * (y1 - y0);
  const text = `${axes[0]} ${x.toFixed(1)}, ${axes[1]} ${y.toFixed(2)}`;
  const textWidth = ctx.measureText(text).width + 10;
  const left = px + 6 + textWidth < width - 2 ? px + 6 : px - 6 - textWidth;
  const top = py - 25 > 0 ? py - 25 : py + 6;
  ctx.strokeStyle = ctx.fillStyle = '#2a2b29';
  ctx.lineWidth = 1;
  ctx.setLineDash([3, 3]);
  stroke(ctx, [[px, TOP], [px, bottom]]);
  stroke(ctx, [[LEFT, py], [right, py]]);
  ctx.setLineDash([]);
  ctx.fillRect(left, top, textWidth, 19);
  ctx.fillStyle = '#f0ebdd';
  ctx.textAlign = 'left';
  ctx.textBaseline = 'middle';
  ctx.fillText(text, left + 5, top + 10);
}

/** The lowest and highest value of one coordinate, or null when there are none. */
function extent(lines, i) {
  let low = Infinity, high = -Infinity;
  for (const line of lines) {
    for (const point of line.points) {
      low = Math.min(low, point[i]);
      high = Math.max(high, point[i]);
    }
  }
  return low <= high ? [low, high] : null;
}

/**
 * [low, high, step]: the axis before, while it still holds what is drawn and is not much too large;
 * else a new one, a little larger than what is drawn, with a number every step: at least two of
 * them, and at most about `most`.
 */
function steady(before, wanted, most) {
  if (!wanted) return before ?? [-1, 1, 1];
  let [low, high] = wanted;
  if (before && low >= before[0] && high <= before[1] && high - low >= SHRINK * (before[1] - before[0])) return before;
  if (high - low < 1e-6) [low, high] = [low - 1, high + 1];
  const margin = (high - low) * MARGIN;
  [low, high] = [low - margin, high + margin];
  let step = niceStep((high - low) / most);
  while (ticks(low, high, step).length < 2) step = niceStep(step / 2.6);
  return [low, high, step];
}

/** 1, 2 or 5 times a power of ten, at least this much. */
function niceStep(raw) {
  const power = 10 ** Math.floor(Math.log10(raw));
  return [1, 2, 5, 10].find(nice => nice * power >= raw * 0.999) * power;
}

function ticks(low, high, step) {
  const list = [];
  for (let at = Math.ceil(low / step - 1e-9) * step; at <= high + step * 1e-9; at += step) list.push(Math.abs(at) < step * 1e-9 ? 0 : at);
  return list;
}

const label = value => String(Number(value.toPrecision(6)));

function stroke(ctx, points) {
  ctx.beginPath();
  for (const [x, y] of points) ctx.lineTo(x, y);
  ctx.stroke();
}
