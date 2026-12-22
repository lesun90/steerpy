// What a page around SteerPy points at (embed.js): parts of the pictures that light up, and notes on the plots and the map.
// Alone, SteerPy never uses this: both are empty.

const LIT = '#1f6f8b';

export const pointers = {
  lit: new Set(),        // of: target, speed, steer, before (plots); middle, track, planner, error, car (top view)
  sketch: null,          // a guess that the reader draws into a plot: {on: 'speedPlot', seconds, top, open, points: [[time, value]], done()}
  span: null,            // seconds that the plots show, when not the usual 20
  notes: [],             // {on: 'speedPlot' | 'steerPlot', time, value, to, text, more} or {on: 'map' or a panel's
                         // name, at: [x, y], text}. plain: only a name for what is there
};

/** [color, width] for this part: as it is, or lit up. */
export const lit = (part, color, width) => (pointers.lit.has(part) ? [LIT, width * 2] : [color, width]);

/** A note beside [x, y] in CSS pixels, inside a picture of this size. */
export function drawNote(ctx, { text, more, plain }, x, y, width, height) {
  ctx.save();
  if (plain) {
    ctx.font = '600 12px "IBM Plex Mono", monospace';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    const half = ctx.measureText(text).width / 2 + 5;
    ctx.fillStyle = '#fffdf5e6';
    ctx.fillRect(x - half, y - 9, 2 * half, 18);
    ctx.fillStyle = '#2a2b29';
    ctx.fillText(text, x, y);
    ctx.restore();
    return;
  }
  ctx.font = '600 13px "IBM Plex Mono", monospace';
  const lines = [text, more].filter(Boolean);
  const wide = Math.max(ctx.measureText(text).width, more ? ctx.measureText(more).width : 0) + 22, high = 10 + 18 * lines.length;
  const left = x + 14 + wide < width ? x + 14 : Math.max(4, x - 14 - wide);
  const top = Math.min(Math.max(4, y - high / 2), height - high - 4);
  ctx.fillStyle = LIT;
  ctx.beginPath();
  ctx.arc(x, y, 5, 0, 7);
  ctx.roundRect(left, top, wide, high, 7);
  ctx.fill();
  ctx.textAlign = 'left';
  ctx.textBaseline = 'middle';
  lines.forEach((line, i) => {
    ctx.fillStyle = i ? '#d6e8ee' : '#fff';
    ctx.font = `${i ? '' : '600 '}13px "IBM Plex Mono", monospace`;
    ctx.fillText(line, left + 11, top + 14 + 18 * i);
  });
  ctx.restore();
}
