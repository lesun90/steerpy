// The planner's line: a drawLine() whose points carry a speed, (x, y, speed, ...). The top view and the
// 3D view both color it by how hard it asks the car to speed up or slow down.

const FULL_COLOR_ACCEL = 1.5;       // m/s²: speeding up this hard is fully green, slowing down fully red
const SPAN_M = 1.5;                 // the speed change is measured over this much of the line, so that the color is smooth

export const isPlanned = line => line.points[0]?.length > 2;

/**
 * How hard the line asks to speed up at point i, from -1 (slowing down by FULL_COLOR_ACCEL or more) to 1.
 * The acceleration it asks for is (v1² - v0²) / (2 × distance), between points about SPAN_M / 2 before
 * and after it, or the ends of the line.
 */
export function speedChange(points, i) {
  const [from, before] = walk(points, i, -1), [to, after] = walk(points, i, 1);
  const v0 = points[from][2] ?? 0, v1 = points[to][2] ?? 0;
  const distance = before + after;
  const accel = distance > 1e-6 ? (v1 * v1 - v0 * v0) / (2 * distance) : 0;
  return Math.max(-1, Math.min(1, accel / FULL_COLOR_ACCEL));
}

/**
 * The part of the line the car will drive: up to the point where it stands still for good, when the line
 * ends standing (a planner that plans a stop may give every point after it speed 0).
 */
export function drivenPart(points) {
  let end = points.length;
  while (end > 0 && !((points[end - 1][2] ?? 0) > 1e-6)) end--;
  return end === points.length ? points : points.slice(0, end + 1);
}

/** [index, meters]: from point i along the line, one way (step -1 or 1), about SPAN_M / 2 or to its end. */
function walk(points, i, step) {
  let k = i, distance = 0;
  while (distance < SPAN_M / 2 && points[k + step]) {
    distance += Math.hypot(points[k + step][0] - points[k][0], points[k + step][1] - points[k][1]);
    k += step;
  }
  return [k, distance];
}

/** From the color where the speed stays the same to green (speeding up) or red (slowing down); [r, g, b] each 0..1. */
export function mixSpeedColor(steady, change) {
  const [r, g, b] = change > 0 ? [0.15, 0.75, 0.3] : [0.85, 0.12, 0.08];
  const share = Math.abs(change);
  return [steady[0] + (r - steady[0]) * share, steady[1] + (g - steady[1]) * share, steady[2] + (b - steady[2]) * share];
}
