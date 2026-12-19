// Plots that the reader's code draws into with drawLine(..., panel="SL"): points that are not (x, y) on
// the ground, such as (s, l) or (t, s). A panel shows while code draws into it, under the other plots.
import { $, fitCanvas } from './dom.js';

const LEFT = 30, RIGHT = 8, TOP = 7;       // room around the lines, pixels, as in the plots
const AXIS = 16;                           // for the numbers across, when the panel is tall enough
const PIXELS_PER_WIDTH = 12;               // a width of 0.1, as in the top view, is about 1 pixel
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
    draw(card.querySelector('canvas'), panel.lines);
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
  $('panels').append(card);
  cards.set(name, card);
  return card;
}

function showAxes(card, axes) {
  const text = axes ? `${axes[0]} across, ${axes[1]} up` : '';
  const unit = card.querySelector('.unit');
  if (unit.textContent !== text) unit.textContent = text;
}

function draw(canvas, lines) {
  const area = fitCanvas(canvas);
  if (!area) return;
  const { ctx, width, height } = area;
  const bottom = height - (height > 90 ? AXIS : 4);
  const right = width - RIGHT;
  const [x0, x1] = range(lines, 0), [y0, y1] = range(lines, 1);
  const toX = x => LEFT + (x - x0) / (x1 - x0) * (right - LEFT);
  const toY = y => TOP + (y1 - y) / (y1 - y0) * (bottom - TOP);
  ctx.font = '12px "IBM Plex Mono", monospace';

  ctx.fillStyle = '#4b4a43';
  ctx.strokeStyle = '#2a2b292e';
  ctx.lineWidth = 1;
  ctx.textAlign = 'right';
  ctx.textBaseline = 'middle';
  for (const tick of [y0, (y0 + y1) / 2, y1]) {
    stroke(ctx, [[LEFT, toY(tick)], [right, toY(tick)]]);
    ctx.fillText(label(tick), LEFT - 5, toY(tick));
  }
  if (bottom === height - AXIS) {
    ctx.textBaseline = 'alphabetic';
    ctx.textAlign = 'left';
    ctx.fillText(label(x0), LEFT, height - 3);
    ctx.textAlign = 'right';
    ctx.fillText(label(x1), right, height - 3);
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
}

/** The lowest and highest value of one coordinate, rounded out to whole numbers, never empty. */
function range(lines, i) {
  let low = Infinity, high = -Infinity;
  for (const line of lines) {
    for (const point of line.points) {
      low = Math.min(low, point[i]);
      high = Math.max(high, point[i]);
    }
  }
  low = Math.floor(low);
  high = Math.ceil(high);
  return high > low ? [low, high] : [low - 1, high + 1];
}

const label = value => String(Number(value.toFixed(1)));

function stroke(ctx, points) {
  ctx.beginPath();
  for (const [x, y] of points) ctx.lineTo(x, y);
  ctx.stroke();
}
