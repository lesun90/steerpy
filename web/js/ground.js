// The ground as Python sent it: a coarse grid of heights, with finer patches near a bumpy road.
export class Ground {
  /** grid: {x0, y0, spacing, columns, rows, heights}. patches: Map of cell -> heights, edges included. */
  constructor({ grid, patches }) {
    this.grid = grid;
    this.patches = patches;
    const [first] = patches.values();
    this.steps = first ? Math.sqrt(first.length) - 1 : 0;       // per cell and direction
  }

  /** Height between the points that Python sent. Outside the grid, that of its edge. */
  height(x, y) {
    const { x0, y0, spacing, columns, rows, heights } = this.grid;
    const u = within((x - x0) / spacing, columns - 1), v = within((y - y0) / spacing, rows - 1);
    const i = Math.floor(u), j = Math.floor(v);
    const cell = j * columns + i;
    const patch = this.patches.get(cell);
    if (!patch) return between(heights, cell, columns, u - i, v - j);
    const { steps } = this;
    const a = within((u - i) * steps, steps), b = within((v - j) * steps, steps);
    const p = Math.floor(a), q = Math.floor(b);
    return between(patch, q * (steps + 1) + p, steps + 1, a - p, b - q);
  }
}

const within = (value, last) => Math.max(0, Math.min(last - 1e-6, value));

function between(heights, at, columns, a, b) {
  return (heights[at] * (1 - a) + heights[at + 1] * a) * (1 - b)
    + (heights[at + columns] * (1 - a) + heights[at + columns + 1] * a) * b;
}
