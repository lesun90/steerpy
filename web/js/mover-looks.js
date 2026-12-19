// How moving obstacles look from above: another car, or a pedestrian. Each is drawn inside its
// rectangle, which is what the car crashes into. movers3d.js builds the same in 3D.

const INK = '#2a2b29';
export const MOVER_COLORS = {
  car: ['#3d6e9e', '#5b8a4a', '#d8d2c2', '#7a4f8f'],          // never the ego car's orange
  shirt: ['#2f7fb5', '#c43d5a', '#e0a526', '#3f9a6b', '#7c5cc4'],
  trousers: ['#2d3a4f', '#4a3b2f', '#3a3d40'],
  skin: ['#e9c3a0', '#b98563', '#7d5238'],
  hair: '#2b2118',
};
export const STRIDE_M = 1.3;          // a pedestrian's two steps, left and right
export const pick = (list, n) => list[n % list.length];

/**
 * One mover from above, centered on (0, 0) with its length along x, facing +x.
 * walked: meters along its route, for the legs. pixel: meters per pixel.
 */
export function drawMoverLook(ctx, { kind, length, width }, n, walked, speed, pixel) {
  if (kind === 'pedestrian') drawPedestrian(ctx, length, width, n, walked, speed, pixel);
  else drawOtherCar(ctx, length, width, n, pixel);
}

/** How far a pedestrian's legs swing, from -1 to 1: they stand still when it does. */
export function legSwing(walked, speed) {
  return Math.sin(walked / STRIDE_M * 2 * Math.PI) * Math.min(1, speed / 0.5);
}

function drawOtherCar(ctx, length, width, n, pixel) {
  const wheel = [Math.min(0.7, length * 0.16), Math.min(0.24, width * 0.13)];
  ctx.fillStyle = INK;
  for (const along of [length * 0.3, -length * 0.3]) {
    for (const side of [-1, 1]) ctx.fillRect(along - wheel[0] / 2, side * width * 0.42 - wheel[1] / 2, ...wheel);
  }
  rounded(ctx, length * 0.96, width * 0.86, Math.min(0.4, width * 0.2));
  ctx.fillStyle = pick(MOVER_COLORS.car, n);
  ctx.fill();
  ctx.strokeStyle = INK;
  ctx.lineWidth = 1.5 * pixel;
  ctx.stroke();
  // windscreen at the front, so that one can tell where it goes
  ctx.fillStyle = '#2c3b47';
  ctx.fillRect(-length * 0.22, -width * 0.32, length * 0.42, width * 0.64);
  ctx.fillStyle = pick(MOVER_COLORS.car, n);
  ctx.fillRect(-length * 0.14, -width * 0.3, length * 0.26, width * 0.6);
}

function drawPedestrian(ctx, length, width, n, walked, speed, pixel) {
  const swing = legSwing(walked, speed) * length * 0.55;
  ctx.fillStyle = pick(MOVER_COLORS.trousers, n);
  for (const side of [-1, 1]) {
    ctx.beginPath();
    ctx.ellipse(side * swing, side * width * 0.17, length * 0.2, width * 0.1, 0, 0, 2 * Math.PI);
    ctx.fill();
  }
  ctx.beginPath();
  ctx.ellipse(0, 0, length * 0.3, width * 0.48, 0, 0, 2 * Math.PI);
  ctx.fillStyle = pick(MOVER_COLORS.shirt, n);
  ctx.fill();
  ctx.strokeStyle = INK;
  ctx.lineWidth = 1.5 * pixel;
  ctx.stroke();
  ctx.beginPath();
  ctx.arc(length * 0.04, 0, Math.min(length, width) * 0.24, 0, 2 * Math.PI);
  ctx.fillStyle = MOVER_COLORS.hair;
  ctx.fill();
  ctx.stroke();
}

function rounded(ctx, length, width, r) {
  ctx.beginPath();
  ctx.roundRect(-length / 2, -width / 2, length, width, r);
}
