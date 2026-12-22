// The speed and steering plots: the last 20 seconds, the same seconds of the run before, and a readout under the pointer.
import { $, clamp, fitCanvas } from './dom.js';
import { DT, HISTORY_S } from './player.js';
import { drawNote, lit, pointers } from './pointers.js';

const LEFT = 30, RIGHT = 8, TOP = 7;       // room around the curve, pixels
const AXIS = 16;                           // for the time axis, when the plot is tall enough
const TOPS = [4, 8, 12, 16, 20, 30, 40, 60, 80, 120];
const pointer = {};                        // canvas id -> x of the pointer over it
const scales = {};                         // canvas id -> {toTime, toValue} at the last drawing

export function initPlots() {
  for (const id of ['speedPlot', 'steerPlot']) {
    $(id).addEventListener('pointermove', event => { pointer[id] = event.offsetX; });
    $(id).addEventListener('pointerleave', () => { delete pointer[id]; });
    let drawing = false;
    $(id).addEventListener('pointerdown', event => {
      drawing = sketchPoint(id, event);
      if (drawing) $(id).setPointerCapture(event.pointerId);
    });
    $(id).addEventListener('pointermove', event => { if (drawing) sketchPoint(id, event); });
    for (const type of ['pointerup', 'pointercancel']) {
      $(id).addEventListener(type, () => {
        const { sketch } = pointers;
        if (drawing && sketch?.points.length > 1 && sketch.points.at(-1)[0] > sketch.seconds * 0.8) sketch.done();
        drawing = false;
      });
    }
  }
}

/** One more point of the line that the reader draws. Going back rubs out what was drawn after it. */
function sketchPoint(id, { offsetX, offsetY }) {
  const { sketch } = pointers;
  if (!sketch?.open || sketch.on !== id || !scales[id]) return false;
  const time = clamp(scales[id].toTime(offsetX), 0, sketch.seconds);
  while (sketch.points.length && sketch.points.at(-1)[0] >= time) sketch.points.pop();
  sketch.points.push([time, scales[id].toValue(offsetY)]);
  return true;
}

export function drawPlots({ state, limits, history, before }) {
  if (!state) return;
  const target = state.target_speed;
  $('speedValue').textContent = state.speed.toFixed(2) + (target === null ? '' : ` / ${target.toFixed(1)}`);
  $('targetKey').hidden = target === null;
  $('steerValue').textContent = state.steer_angle_deg.toFixed(1) + '°';

  const span = pointers.span ?? HISTORY_S;
  const start = Math.max(0, (history.at(-1)?.[0] ?? 0) - span);
  const earlier = (before ?? []).slice(Math.floor(start / DT), Math.round((start + span) / DT));
  for (const key of document.querySelectorAll('.plot .before')) key.hidden = !earlier.length;

  const speeds = history.flatMap(([, speed, , wanted]) => [speed, wanted ?? 0]).concat(earlier.map(row => row[1]));
  const top = nextAbove(Math.max(3.9, pointers.sketch?.top ?? 0, ...speeds));
  const bottom = Math.min(0, ...speeds) < -0.2 ? -nextAbove(-Math.min(...speeds)) : 0;
  draw('speedPlot', { history, earlier, start, span }, 1, bottom, top, 3);

  const turn = Math.max(-limits.min_steering_angle_deg, limits.max_steering_angle_deg, 1);
  draw('steerPlot', { history, earlier, start, span }, 2, -turn, turn);
}

const nextAbove = value => TOPS.find(top => top >= value) ?? Math.ceil(value);

/** column: what to plot from each row of [time, speed, steer, target]. dashed: a column to show as a dashed line. */
function draw(id, { history: all, earlier, start, span }, column, low, high, dashed) {
  const canvas = fitCanvas($(id));
  const history = all.filter(row => row[0] >= start);
  if (!canvas) return;
  const { ctx, width, height } = canvas;
  const bottom = height - (height > 90 ? AXIS : 4);
  const right = width - RIGHT;
  const toX = time => LEFT + (time - start) / span * (right - LEFT);
  const toY = value => TOP + (high - clamp(value, low, high)) / (high - low) * (bottom - TOP);
  scales[id] = {
    toTime: x => start + (x - LEFT) / (right - LEFT) * span,
    toValue: y => clamp(high - (y - TOP) / (bottom - TOP) * (high - low), low, high),
  };
  ctx.font = '12px "IBM Plex Mono", monospace';

  ctx.fillStyle = '#4b4a43';
  ctx.strokeStyle = '#2a2b292e';
  ctx.lineWidth = 1;
  ctx.textAlign = 'right';
  ctx.textBaseline = 'middle';
  for (const tick of [low, low < 0 ? 0 : high / 2, high]) {
    line(ctx, [[LEFT, toY(tick)], [right, toY(tick)]]);
    ctx.fillText(Number(tick.toFixed(1)), LEFT - 5, toY(tick));
  }
  if (bottom === height - AXIS) {
    ctx.textBaseline = 'alphabetic';
    ctx.textAlign = 'left';
    ctx.fillText(`${Math.round(start)} s`, LEFT, height - 3);
    ctx.textAlign = 'right';
    ctx.fillText(`${Math.round(start + span)} s`, right, height - 3);
  }

  ctx.lineJoin = 'round';
  [ctx.strokeStyle, ctx.lineWidth] = lit('before', '#8f8b7b', 1.5);
  line(ctx, earlier.map(row => [toX(row[0]), toY(row[column])]));
  if (dashed) {
    ctx.setLineDash([5, 4]);
    [ctx.strokeStyle, ctx.lineWidth] = lit('target', '#2a2b29', 1.5);
    line(ctx, history.filter(row => row[dashed] !== null).map(row => [toX(row[0]), toY(row[dashed])]));
    ctx.setLineDash([]);
  }
  [ctx.strokeStyle, ctx.lineWidth] = lit(id === 'speedPlot' ? 'speed' : 'steer', '#c2500f', 2);
  line(ctx, history.map(row => [toX(row[0]), toY(row[column])]));
  if (pointers.sketch?.on === id) drawSketch(ctx, pointers.sketch, toX, toY);
  for (const note of pointers.notes) {
    if (note.on === id && note.time >= start && history.at(-1)?.[0] >= note.time) drawNote(ctx, note, toX(note.time), toY(note.value), width, bottom);
  }

  if (pointer[id] === undefined || !history.length) return;
  const time = start + (pointer[id] - LEFT) / (right - LEFT) * span;
  const row = history[Math.round((time - history[0][0]) / DT)];
  if (!row) return;
  const text = `${row[column].toFixed(2)} at ${row[0].toFixed(1)} s`;
  const textWidth = ctx.measureText(text).width + 10;
  const x = toX(row[0]), left = Math.min(width - textWidth - 2, x + 6);
  ctx.strokeStyle = ctx.fillStyle = '#2a2b29';
  ctx.lineWidth = 1;
  line(ctx, [[x, TOP], [x, bottom]]);
  ctx.fillRect(left, TOP, textWidth, 19);
  ctx.fillStyle = '#f0ebdd';
  ctx.textAlign = 'left';
  ctx.textBaseline = 'middle';
  ctx.fillText(text, left + 5, TOP + 10);
}

/** The reader's own line, or where to draw it. */
function drawSketch(ctx, { points, open, seconds }, toX, toY) {
  ctx.save();
  ctx.strokeStyle = ctx.fillStyle = '#1f6f8b';
  ctx.textBaseline = 'middle';
  ctx.textAlign = 'left';
  ctx.font = '600 13px "IBM Plex Mono", monospace';
  if (open) {
    ctx.fillStyle = '#1f6f8b18';
    ctx.fillRect(toX(0), TOP, toX(seconds) - toX(0), toY(0) - TOP);
    ctx.fillStyle = '#1f6f8b';
    if (!points.length) {
      ctx.beginPath();
      ctx.arc(toX(0), toY(0), 6, 0, 7);
      ctx.fill();
      ctx.fillText('draw your line from here', toX(0) + 12, toY(0) - 14);
    }
  }
  if (points.length) {
    ctx.lineWidth = 3;
    line(ctx, points.map(([time, value]) => [toX(time), toY(value)]));
    const [time, value] = points.at(-1);
    ctx.fillText(open ? 'go on, to the end of the blue' : 'your guess', toX(time) + 8, toY(value) - (open ? 12 : 0));
  }
  ctx.restore();
}

function line(ctx, points) {
  ctx.beginPath();
  for (const [x, y] of points) ctx.lineTo(x, y);
  ctx.stroke();
}
