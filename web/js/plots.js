// The speed and steering plots: the last 20 seconds, the same seconds of the run before, and a readout under the pointer.
import { $, clamp, fitCanvas } from './dom.js';
import { DT, HISTORY_S } from './player.js';

const LEFT = 30, RIGHT = 8, TOP = 7;       // room around the curve, pixels
const AXIS = 16;                           // for the time axis, when the plot is tall enough
const TOPS = [4, 8, 12, 16, 20, 30, 40, 60, 80, 120];
const pointer = {};                        // canvas id -> x of the pointer over it

export function initPlots() {
  for (const id of ['speedPlot', 'steerPlot']) {
    $(id).addEventListener('pointermove', event => { pointer[id] = event.offsetX; });
    $(id).addEventListener('pointerleave', () => { delete pointer[id]; });
  }
}

export function drawPlots({ state, limits, history, before }) {
  if (!state) return;
  const target = state.target_speed;
  $('speedValue').textContent = state.speed.toFixed(2) + (target === null ? '' : ` / ${target.toFixed(1)}`);
  $('targetKey').hidden = target === null;
  $('steerValue').textContent = state.steer_angle_deg.toFixed(1) + '°';

  const start = Math.max(0, (history.at(-1)?.[0] ?? 0) - HISTORY_S);
  const earlier = (before ?? []).slice(Math.floor(start / DT), Math.round((start + HISTORY_S) / DT));
  for (const key of document.querySelectorAll('.plot .before')) key.hidden = !earlier.length;

  const speeds = history.flatMap(([, speed, , wanted]) => [speed, wanted ?? 0]).concat(earlier.map(row => row[1]));
  const top = nextAbove(Math.max(3.9, ...speeds));
  const bottom = Math.min(0, ...speeds) < -0.2 ? -nextAbove(-Math.min(...speeds)) : 0;
  draw('speedPlot', { history, earlier, start }, 1, bottom, top, 3);

  const turn = Math.max(-limits.min_steering_angle_deg, limits.max_steering_angle_deg, 1);
  draw('steerPlot', { history, earlier, start }, 2, -turn, turn);
}

const nextAbove = value => TOPS.find(top => top >= value) ?? Math.ceil(value);

/** column: what to plot from each row of [time, speed, steer, target]. dashed: a column to show as a dashed line. */
function draw(id, { history, earlier, start }, column, low, high, dashed) {
  const canvas = fitCanvas($(id));
  if (!canvas) return;
  const { ctx, width, height } = canvas;
  const bottom = height - (height > 90 ? AXIS : 4);
  const right = width - RIGHT;
  const toX = time => LEFT + (time - start) / HISTORY_S * (right - LEFT);
  const toY = value => TOP + (high - clamp(value, low, high)) / (high - low) * (bottom - TOP);
  ctx.font = '12px "IBM Plex Mono", monospace';

  ctx.fillStyle = '#4b4a43';
  ctx.strokeStyle = '#2a2b292e';
  ctx.lineWidth = 1;
  ctx.textAlign = 'right';
  ctx.textBaseline = 'middle';
  for (const tick of [low, (low + high) / 2, high]) {
    line(ctx, [[LEFT, toY(tick)], [right, toY(tick)]]);
    ctx.fillText(Number(tick.toFixed(1)), LEFT - 5, toY(tick));
  }
  if (bottom === height - AXIS) {
    ctx.textBaseline = 'alphabetic';
    ctx.textAlign = 'left';
    ctx.fillText(`${Math.round(start)} s`, LEFT, height - 3);
    ctx.textAlign = 'right';
    ctx.fillText(`${Math.round(start + HISTORY_S)} s`, right, height - 3);
  }

  ctx.lineJoin = 'round';
  ctx.strokeStyle = '#8f8b7b';
  ctx.lineWidth = 1.5;
  line(ctx, earlier.map(row => [toX(row[0]), toY(row[column])]));
  if (dashed) {
    ctx.setLineDash([5, 4]);
    ctx.strokeStyle = '#2a2b29';
    ctx.lineWidth = 1.5;
    line(ctx, history.filter(row => row[dashed] !== null).map(row => [toX(row[0]), toY(row[dashed])]));
    ctx.setLineDash([]);
  }
  ctx.strokeStyle = '#c2500f';
  ctx.lineWidth = 2;
  line(ctx, history.map(row => [toX(row[0]), toY(row[column])]));

  if (pointer[id] === undefined || !history.length) return;
  const time = start + (pointer[id] - LEFT) / (right - LEFT) * HISTORY_S;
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

function line(ctx, points) {
  ctx.beginPath();
  for (const [x, y] of points) ctx.lineTo(x, y);
  ctx.stroke();
}
