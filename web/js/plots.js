// The small speed and steering plots.
const COLORS = {
  speed: { line: '#00e5ff', fill: 'rgba(0,229,255,.07)', glow: 'rgba(0,229,255,.35)' },
  steer: { line: '#a78bfa', fill: 'rgba(167,139,250,.08)', glow: 'rgba(167,139,250,.35)' },
};
const FONT = '"JetBrains Mono",monospace';

/**
 * samples: rows of [time, ...values], oldest first. column: which value to plot.
 * Shows the last `seconds` up to time `now`, filled down to `base`.
 */
export function drawPlot(canvas, samples, column, { now, seconds, low, high, base, color }) {
  const ctx = canvas.getContext('2d');
  const { width, height } = canvas;
  const { line, fill, glow } = COLORS[color];
  const toX = time => (time - now + seconds) / seconds * width;
  const toY = value => height - (value - low) / (high - low) * height;
  ctx.clearRect(0, 0, width, height);

  ctx.strokeStyle = 'rgba(255,255,255,.08)';
  ctx.lineWidth = 1;
  ctx.setLineDash([3, 4]);
  ctx.beginPath();
  ctx.moveTo(0, toY(0));
  ctx.lineTo(width, toY(0));
  ctx.stroke();
  ctx.setLineDash([]);

  const first = samples.findIndex(sample => sample[0] >= now - seconds);
  const visible = first < 0 ? [] : samples.slice(first);
  if (visible.length < 2) return;

  const curve = new Path2D();
  for (const sample of visible) curve.lineTo(toX(sample[0]), toY(sample[column]));
  const area = new Path2D(curve);
  area.lineTo(toX(visible.at(-1)[0]), toY(base));
  area.lineTo(toX(visible[0][0]), toY(base));
  ctx.fillStyle = fill;
  ctx.fill(area);

  ctx.strokeStyle = line;
  ctx.lineWidth = 1.5;
  ctx.shadowColor = glow;
  ctx.shadowBlur = 5;
  ctx.stroke(curve);
  ctx.shadowBlur = 0;

  ctx.font = '9px ' + FONT;
  ctx.textAlign = 'right';
  ctx.fillStyle = line;
  ctx.fillText(visible.at(-1)[column].toFixed(1), width - 2, 10);
  ctx.font = '8px ' + FONT;
  ctx.textAlign = 'left';
  ctx.fillStyle = 'rgba(255,255,255,.28)';
  ctx.fillText(high.toFixed(0), 2, 9);
  ctx.fillText(low.toFixed(0), 2, height - 2);
}
