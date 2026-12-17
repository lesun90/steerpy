// Draws the world from above. Reads the player and the camera, changes neither.
import { $ } from './dom.js';
import { view } from './view.js';

const ctx = $('sim').getContext('2d');
const RADIANS = Math.PI / 180;

export const layers = { grid: true, trail: true, lines: true };

export function drawScene({ state, world, limits, model, trail, lidarOn, settings }) {
  ctx.setTransform(devicePixelRatio, 0, 0, devicePixelRatio, 0, 0);
  ctx.fillStyle = '#0a0c10';
  ctx.fillRect(0, 0, view.width, view.height);
  if (layers.grid) drawGrid();
  if (!state || !world) return;

  ctx.save();
  const origin = view.origin;
  ctx.translate(origin.x, origin.y);
  ctx.scale(view.pxPerM, -view.pxPerM);
  drawRoad(world);
  world.obstacles.forEach(drawObstacle);
  if (layers.trail) drawTrail(trail);
  if (layers.lines) state.lines.forEach(line => drawLine(line, state.speed, limits));
  if (lidarOn && state.lidar) drawLidar(state, settings.lidar_range);
  drawCar(state, limits, model);
  ctx.restore();
}

function tracePath(points) {
  ctx.beginPath();
  points.forEach(([x, y], i) => (i ? ctx.lineTo(x, y) : ctx.moveTo(x, y)));
}

function stroke(color, width, dash = []) {
  ctx.strokeStyle = color;
  ctx.lineWidth = width;
  ctx.lineJoin = ctx.lineCap = 'round';
  ctx.setLineDash(dash);
  ctx.stroke();
  ctx.setLineDash([]);
}

function roundedRect(x, y, width, height, radius) {
  ctx.beginPath();
  ctx.roundRect(x, y, width, height, radius);
}

function drawGrid() {
  const spacing = view.pxPerM;
  const origin = view.origin;
  ctx.beginPath();
  for (let x = origin.x % spacing; x <= view.width; x += spacing) { ctx.moveTo(x, 0); ctx.lineTo(x, view.height); }
  for (let y = origin.y % spacing; y <= view.height; y += spacing) { ctx.moveTo(0, y); ctx.lineTo(view.width, y); }
  ctx.strokeStyle = 'rgba(255,255,255,.018)';
  ctx.lineWidth = 1;
  ctx.stroke();
}

function drawRoad({ path, closed, width }) {
  tracePath(path);
  if (closed) ctx.closePath();
  stroke('#1c2235', width);
  stroke('#1a1f30', Math.max(0.1, width - 0.6));
  stroke('rgba(255,210,40,.18)', 0.08, [1.6, 1.4]);
}

function drawObstacle({ x, y, length, width, heading_deg }, index) {
  const hue = 5 + index * 17 % 40;
  ctx.save();
  ctx.translate(x, y);
  ctx.rotate(heading_deg * RADIANS);
  roundedRect(-length / 2, -width / 2, length, width, 0.12);
  ctx.restore();
  ctx.fillStyle = `hsla(${hue},90%,55%,.15)`;
  ctx.fill();
  stroke(`hsl(${hue},90%,55%)`, 0.08);
}

function drawTrail(trail) {
  if (trail.length < 2) return;
  tracePath(trail);
  stroke('rgba(0,229,255,.13)', 0.18);
}

/** A line from drawLine(). Points with a third value, a speed, are colored by it. */
function drawLine({ points, width, color }, carSpeed, limits) {
  if (!points.some(point => point.length > 2)) {
    tracePath(points);
    stroke(color, width);
    return;
  }
  const half = Math.max(0.08, width * 3) / 2;
  for (let i = 1; i < points.length; i++) {
    const [x0, y0, speed0] = points[i - 1];
    const [x1, y1, speed1] = points[i];
    const length = Math.hypot(x1 - x0, y1 - y0);
    if (length < 1e-6) continue;
    const nx = -(y1 - y0) / length * half;
    const ny = (x1 - x0) / length * half;
    ctx.beginPath();
    ctx.moveTo(x0 + nx, y0 + ny);
    ctx.lineTo(x1 + nx, y1 + ny);
    ctx.lineTo(x1 - nx, y1 - ny);
    ctx.lineTo(x0 - nx, y0 - ny);
    ctx.closePath();
    ctx.fillStyle = speedColor(speed1 ?? speed0, carSpeed, limits);
    ctx.fill();
  }
}

/** Green where the line is faster than the car, red where it is slower, white when equal. */
function speedColor(target, current, limits) {
  if (target === undefined) return 'rgba(125,249,255,.9)';
  const full = Math.max(1, Math.abs(limits.max_speed - limits.min_speed) * 0.25);
  const amount = Math.max(-1, Math.min(1, (target - current) / full));
  const fade = Math.round(255 * (1 - Math.abs(amount)));
  return amount >= 0 ? `rgba(${fade},255,${fade},.96)` : `rgba(255,${fade},${fade},.96)`;
}

function drawLidar({ x, y, heading_deg, lidar, time }, range) {
  const pulse = 0.72 + 0.28 * Math.sin(time * 8);
  const glow = ctx.createRadialGradient(x, y, 0, x, y, range);
  glow.addColorStop(0, 'rgba(0,229,255,.06)');
  glow.addColorStop(1, 'rgba(0,229,255,0)');
  ctx.beginPath();
  ctx.arc(x, y, range, 0, Math.PI * 2);
  ctx.fillStyle = glow;
  ctx.fill();
  stroke('rgba(0,229,255,.14)', 0.03, [0.26, 0.26]);

  lidar.forEach((distance, i) => {
    const hit = distance > 0;
    const strength = hit ? 1 - distance / range : 0;
    const angle = (heading_deg + i / lidar.length * 360) * RADIANS;
    const endX = x + Math.cos(angle) * (hit ? distance : range);
    const endY = y + Math.sin(angle) * (hit ? distance : range);
    tracePath([[x, y], [endX, endY]]);
    stroke(`rgba(125,249,255,${(hit ? 0.12 + 0.32 * strength : 0.05) * pulse})`, hit ? 0.035 : 0.02);
    if (!hit) return;
    ctx.beginPath();
    ctx.arc(endX, endY, 0.065 + 0.08 * strength, 0, Math.PI * 2);
    ctx.fillStyle = `rgba(0,229,255,${(0.22 + 0.42 * strength) * pulse})`;
    ctx.fill();
  });
}

// ---- car. Drawn pointing along +x, like a heading of 0.

const WHEEL_LENGTH = 0.72;
const WHEEL_WIDTH = 0.28;

function drawCar({ x, y, heading_deg, steer_angle_deg }, { length, width, wheelbase }, model) {
  ctx.save();
  ctx.translate(x, y);
  ctx.rotate(heading_deg * RADIANS);

  const axle = wheelbase / 2;
  const side = width / 2 + 0.16;
  const [left, right] = wheelAngles(steer_angle_deg, wheelbase, side * 2, model);
  drawWheel(-axle, side, 0);
  drawWheel(-axle, -side, 0);
  drawWheel(axle, side, left);
  drawWheel(axle, -side, right);

  // steering direction at the front axle
  tracePath([[axle, 0], [axle + 1, 0]]);
  stroke('rgba(148,163,184,.35)', 0.035);
  const steer = -steer_angle_deg * RADIANS;
  tracePath([[axle, 0], [axle + Math.cos(steer), Math.sin(steer)]]);
  stroke('rgba(0,229,255,.85)', 0.05);

  const glow = ctx.createRadialGradient(0, 0, 0, 0, 0, 6.5);
  glow.addColorStop(0, 'rgba(0,229,255,.10)');
  glow.addColorStop(1, 'rgba(0,229,255,0)');
  ctx.fillStyle = glow;
  ctx.fillRect(-6.5, -6.5, 13, 13);

  roundedRect(-length / 2, -width / 2, length, width, 0.18);
  ctx.fillStyle = '#081426';
  ctx.fill();
  stroke('#00e5ff', 0.08);

  tracePath([[length / 2 + 0.6, 0], [length / 2 - 0.2, 0.25], [length / 2 - 0.2, -0.25]]);
  ctx.fillStyle = 'rgba(0,229,255,.55)';
  ctx.fill();
  ctx.restore();
}

/** Canvas angles of the left and right front wheels. Positive steering turns right. */
function wheelAngles(steer, wheelbase, trackWidth, model) {
  if (model !== 'ackermann' || Math.abs(steer) <= 0.05) return [-steer, -steer];
  // the inner wheel follows a tighter circle than the outer one
  const radius = wheelbase / Math.tan(Math.abs(steer) * RADIANS);
  const inner = Math.atan(wheelbase / Math.max(0.05, radius - trackWidth / 2)) / RADIANS;
  const outer = Math.atan(wheelbase / (radius + trackWidth / 2)) / RADIANS;
  return steer > 0 ? [-outer, -inner] : [inner, outer];
}

function drawWheel(x, y, angle) {
  ctx.save();
  ctx.translate(x, y);
  ctx.rotate(angle * RADIANS);
  roundedRect(-WHEEL_LENGTH / 2, -WHEEL_WIDTH / 2, WHEEL_LENGTH, WHEEL_WIDTH, 0.06);
  ctx.fillStyle = '#0f172a';
  ctx.fill();
  stroke('rgba(148,163,184,.85)', 0.045);
  tracePath([[-WHEEL_LENGTH / 2 + 0.06, 0], [WHEEL_LENGTH / 2 - 0.06, 0]]);
  stroke('rgba(203,213,225,.45)', 0.03);
  ctx.restore();
}
