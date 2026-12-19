// How obstacles look, as world_config.py's obstacle_type says. Each look fills the obstacle's
// rectangle with repeated pieces (crates, bales, tires...), so it works at any size.
// This file draws the top view and needs no 3D; obstacles3d.js builds the same looks in 3D.

export const DEFAULT_TYPE = 'crates';
export const COLORS = {
  wood: '#c08f55', woodEdge: '#7d5a35',
  concrete: '#cfc9ba', red: '#c4322a', white: '#f2ede2', orange: '#e8641c',
  hay: '#dcb85e', twine: '#9c7a33',
  tire: '#2a2b2e', hole: '#5c5a52',
  drums: ['#2f6f8f', '#d9a32c', '#b8482b', '#2f6f8f', '#6f8f4e'], rib: '#3b3a36',
  pale: '#e8e2d2', hazard: '#e8b01e', ink: '#2a2b29',
};
// meters: the usual size of one piece of each look, along the length and across it
export const PIECES = {
  crates: [1.1, 1.1], concrete: [2, 0.7], plastic: [1, 0.55], hay: [1, 0.5], tires: [0.72, 0.72], drums: [0.64, 0.64],
};
const MAX_PIECES = 150;     // a very large obstacle gets larger pieces rather than thousands of them

/**
 * The pieces that fill length x width exactly, centered on the obstacle, x along its length:
 * [{i, j, x, y, l, w}], i counting along the length and j across.
 */
export function cells(length, width, [sizeL, sizeW]) {
  let nx = Math.max(1, Math.round(length / sizeL)), ny = Math.max(1, Math.round(width / sizeW));
  const shrink = Math.sqrt(Math.min(1, MAX_PIECES / (nx * ny)));
  nx = Math.max(1, Math.floor(nx * shrink));
  ny = Math.max(1, Math.floor(ny * shrink));
  const l = length / nx, w = width / ny, out = [];
  for (let j = 0; j < ny; j++) {
    for (let i = 0; i < nx; i++) out.push({ i, j, x: -length / 2 + (i + 0.5) * l, y: -width / 2 + (j + 0.5) * w, l, w });
  }
  return out;
}

export const drumColor = ({ i, j }) => COLORS.drums[(i * 3 + j) % COLORS.drums.length];

/** One obstacle from above, centered on (0, 0) with its length along x. pixel: meters per pixel. */
export function drawLook(ctx, type, length, width, pixel) {
  const draw = TOP[type] ?? TOP[DEFAULT_TYPE];
  ctx.save();
  ctx.beginPath();
  ctx.rect(-length / 2, -width / 2, length, width);
  ctx.clip();
  draw(ctx, length, width, pixel);
  ctx.restore();
}

const TOP = {
  crates(ctx, length, width, pixel) {
    for (const c of cells(length, width, PIECES.crates)) {
      piece(ctx, c, COLORS.wood, 0.025, pixel);
      const a = Math.min(0.1, c.l / 5, c.w / 5);
      ctx.strokeStyle = COLORS.woodEdge;
      ctx.lineWidth = Math.max(0.05, pixel);
      ctx.strokeRect(c.x - c.l / 2 + a, c.y - c.w / 2 + a, c.l - 2 * a, c.w - 2 * a);
      line(ctx, [c.x - c.l / 2 + a, c.y - c.w / 2 + a], [c.x + c.l / 2 - a, c.y + c.w / 2 - a]);
    }
  },
  concrete(ctx, length, width) {
    fill(ctx, length, width, COLORS.concrete);
    for (const c of cells(length, width, PIECES.concrete)) {
      const n = Math.max(1, Math.round(c.l / 0.5)), step = c.l / n, half = c.w * 0.37;
      for (let k = 0; k < n; k++) {
        ctx.fillStyle = k % 2 ? COLORS.white : COLORS.red;
        ctx.fillRect(c.x - c.l / 2 + k * step, c.y - half, step, 2 * half);
      }
    }
  },
  plastic(ctx, length, width, pixel) {
    for (const c of cells(length, width, PIECES.plastic)) piece(ctx, c, (c.i + c.j) % 2 ? COLORS.white : COLORS.orange, 0.025, pixel);
  },
  hay(ctx, length, width, pixel) {
    for (const c of cells(length, width, PIECES.hay)) {
      piece(ctx, c, COLORS.hay, 0.02, pixel);
      ctx.strokeStyle = COLORS.twine;
      ctx.lineWidth = Math.max(0.05, pixel);
      for (const f of [-0.25, 0.25]) line(ctx, [c.x + f * c.l, c.y - c.w / 2], [c.x + f * c.l, c.y + c.w / 2]);
    }
  },
  tires(ctx, length, width, pixel) {
    cells(length, width, PIECES.tires).forEach((c, n) => {
      const r = Math.min(c.l, c.w) / 2 * 0.97;
      disc(ctx, c.x, c.y, r, n % 2 ? COLORS.red : COLORS.white, pixel);
      disc(ctx, c.x, c.y, r * 0.3, COLORS.hole, pixel);
    });
  },
  drums(ctx, length, width, pixel) {
    for (const c of cells(length, width, PIECES.drums)) {
      const r = Math.min(c.l, c.w) / 2 * 0.94;
      disc(ctx, c.x, c.y, r, drumColor(c), pixel);
      ctx.strokeStyle = COLORS.rib;
      ctx.lineWidth = Math.max(0.04, pixel);
      ctx.beginPath();
      ctx.arc(c.x, c.y, r * 0.7, 0, 2 * Math.PI);
      ctx.stroke();
    }
  },
  striped(ctx, length, width) {
    fill(ctx, length, width, COLORS.hazard);
    ctx.strokeStyle = COLORS.ink;
    ctx.lineWidth = 0.22;
    for (let x = -length - width; x < length + width; x += 0.6) line(ctx, [x, -width / 2 - 1], [x + width + 2, width / 2 + 1]);
  },
};

function fill(ctx, length, width, color) {
  ctx.fillStyle = color;
  ctx.fillRect(-length / 2, -width / 2, length, width);
}

/** One piece of a look, a little smaller than its cell so that the pieces stand apart. */
function piece(ctx, { x, y, l, w }, color, gap, pixel) {
  ctx.fillStyle = color;
  ctx.fillRect(x - l / 2 + gap, y - w / 2 + gap, l - 2 * gap, w - 2 * gap);
  ctx.strokeStyle = '#2a2b2960';
  ctx.lineWidth = Math.max(0.02, pixel);
  ctx.strokeRect(x - l / 2 + gap, y - w / 2 + gap, l - 2 * gap, w - 2 * gap);
}

function disc(ctx, x, y, r, color, pixel) {
  ctx.beginPath();
  ctx.arc(x, y, r, 0, 2 * Math.PI);
  ctx.fillStyle = color;
  ctx.fill();
  ctx.strokeStyle = COLORS.ink;
  ctx.lineWidth = Math.max(0.03, pixel);
  ctx.stroke();
}

function line(ctx, [x0, y0], [x1, y1]) {
  ctx.beginPath();
  ctx.moveTo(x0, y0);
  ctx.lineTo(x1, y1);
  ctx.stroke();
}
