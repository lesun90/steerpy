// Draws the world from above. Reads the player, changes nothing. Works without 3D.
import { fitCanvas } from './dom.js';
import { drawLook } from './obstacle-looks.js';
import { drawMoverLook } from './mover-looks.js';
import { drawNote, lit, pointers } from './pointers.js';
import { isPlanned, mixSpeedColor, speedChange } from './planned.js';
import { ZEBRA_BAR_M, zebraBars } from './zebra.js';

const RADIANS = Math.PI / 180;
const INK = '#2a2b29';
const FAINT = '#8f8b7b';
const ROCK = '#b5765859', CACTUS = '#6f8f4e8c';
const WHEEL = [0.84, 0.3];         // meters
const CAR_PX = 24;                 // the car's length on the map, at least: zoomed out, it is a marker and not to scale
const THIN_LINE = 0.1;             // meters: without dark edges, so that many lines stay readable

/**
 * camera: {x, y, scale}, the point in the middle in meters and the pixels per meter.
 * edit: the track while it is being edited, to show instead of the world's: { path, obstacles, crosswalks,
 * picked, movers, moverPicked }, obstacles and crosswalks as [x, y, length, width, heading_deg], movers as
 * world_config.py has them, picked [list, index] of the chosen obstacle or crosswalk, and moverPicked the
 * index of the chosen mover. Then there is no car, but the line it drove stays as a faint one, to fit the
 * path to; each moving obstacle stands at the start of its route.
 */
export function drawTopView(canvas, player, camera, edit = null) {
  const area = fitCanvas(canvas);
  const { state, world, limits, trail, trailBefore, lidarOn, settings } = player;
  if (!area || !world) return;
  const { ctx, width, height } = area;
  const pixel = 1 / camera.scale;
  const path = edit?.path;
  const rectangle = ([x, y, length, width, heading_deg]) => ({ x, y, length, width, heading_deg });
  const obstacles = edit ? edit.obstacles.map(rectangle) : world.obstacles;
  const crosswalks = edit ? edit.crosswalks.map(rectangle) : world.crosswalks ?? [];
  const isPicked = (list, i) => edit?.picked[0] === list && edit.picked[1] === i;

  ctx.save();
  ctx.translate(width / 2, height / 2);
  ctx.scale(camera.scale, -camera.scale);
  ctx.translate(-camera.x, -camera.y);
  ctx.lineJoin = ctx.lineCap = 'round';   // a line of two points close together is a dot
  drawGrid(ctx, camera, width * pixel, height * pixel);
  // not while editing: they make room for the new road once it is there
  if (!edit && player.ground) drawScenery(ctx, player.ground.scenery);
  drawRoad(ctx, path ?? world.path, world, pixel);
  crosswalks.forEach((crosswalk, i) => drawCrosswalk(ctx, crosswalk, pixel, isPicked('crosswalks', i), Boolean(edit)));
  obstacles.forEach((obstacle, i) => drawObstacle(ctx, obstacle, world.obstacle_type, pixel, isPicked('obstacles', i)));
  if (edit) edit.movers.forEach((mover, i) => drawRoute(ctx, mover, i, pixel, i === edit.moverPicked));
  else if (state) state.movers.forEach(([x, y, heading, speed, walked], i) => {
    drawMover(ctx, world.moving_obstacles[i], i, { x, y, heading, speed, walked }, pixel);
  });
  stroke(ctx, path ? trail : trailBefore, FAINT, 2 * pixel);
  if (!path && state) {
    if (lidarOn && state.lidar) drawLidar(ctx, state, settings.lidar_range, pixel);
    stroke(ctx, [...trail, [state.x, state.y]], ...lit('track', INK, 2 * pixel));
    for (const line of state.lines) drawReaderLine(ctx, line, pixel);
    const ghost = player.ghostAt(state.time);
    if (ghost) {
      ctx.globalAlpha = 0.4;
      drawCar(ctx, { ...ghost, front_wheels_deg: [0, 0] }, limits, pixel);
      ctx.globalAlpha = 1;
    }
    drawCar(ctx, state, limits, pixel);
    if (state.off_middle > 0.03) stroke(ctx, [[state.x, state.y], state.middle_point], ...lit('error', '#a32014', 2.5 * pixel));
  }
  ctx.restore();
  drawScaleBar(ctx, camera.scale, height);
  if (edit) return;
  for (const note of pointers.notes) {
    if (note.on === 'map') drawNote(ctx, note, width / 2 + (note.at[0] - camera.x) * camera.scale, height / 2 - (note.at[1] - camera.y) * camera.scale, width, height);
  }
}

/** A camera that shows all of these points. */
export function fitCamera(points, width, height, border) {
  const xs = points.map(point => point[0]), ys = points.map(point => point[1]);
  const [left, right, bottom, top] = [Math.min(...xs), Math.max(...xs), Math.min(...ys), Math.max(...ys)];
  return {
    x: (left + right) / 2,
    y: (bottom + top) / 2,
    scale: Math.min(width / (right - left + 2 * border), height / (top - bottom + 2 * border)),
  };
}

function trace(ctx, points, closed = false) {
  ctx.beginPath();
  for (const [x, y] of points) ctx.lineTo(x, y);
  if (closed) ctx.closePath();
}

function stroke(ctx, points, color, width, closed = false) {
  trace(ctx, points, closed);
  ctx.strokeStyle = color;
  ctx.lineWidth = width;
  ctx.stroke();
}

const gridStep = scale => [1, 5, 20, 50].find(step => step * scale > 35) ?? 100;

function drawGrid(ctx, { x, y, scale }, width, height) {
  const step = gridStep(scale);
  const [left, right, bottom, top] = [x - width / 2, x + width / 2, y - height / 2, y + height / 2];
  ctx.beginPath();
  for (let at = Math.ceil(left / step) * step; at < right; at += step) { ctx.moveTo(at, bottom); ctx.lineTo(at, top); }
  for (let at = Math.ceil(bottom / step) * step; at < top; at += step) { ctx.moveTo(left, at); ctx.lineTo(right, at); }
  ctx.strokeStyle = '#2a2b2917';
  ctx.lineWidth = 1 / scale;
  ctx.stroke();
}

/** What the car crashes into off the road: rocks and hills, and cacti. Paler than obstacles, which the car's code knows. */
function drawScenery(ctx, { rocks, cacti, hills }) {
  const circles = (places, color) => {
    ctx.beginPath();
    for (const [x, y, radius] of places) { ctx.moveTo(x + radius, y); ctx.arc(x, y, radius, 0, 7); }
    ctx.fillStyle = color;
    ctx.fill();
  };
  circles([...rocks, ...hills.map(({ x, y, foot }) => [x, y, foot])], ROCK);
  circles(cacti.map(([x, y, size]) => [x, y, size * 0.6]), CACTUS);
}

/** The road, with the side roads that cross it: all edges first, so that where they cross is open. */
function drawRoad(ctx, path, { width, closed, side_roads: sides = [] }, pixel) {
  for (const side of sides) stroke(ctx, side, '#4b4a43', width + 2.4 * pixel);
  stroke(ctx, path, '#4b4a43', width + 2.4 * pixel, closed);
  for (const side of sides) stroke(ctx, side, '#ded6c1', width);
  stroke(ctx, path, '#ded6c1', width, closed);
  // the dashed middle: only the road that the car follows has one
  ctx.setLineDash([7 * pixel, 5 * pixel]);
  stroke(ctx, path, ...lit('middle', '#064a52', 2 * pixel), closed);
  ctx.setLineDash([]);
}

function inPlace(ctx, x, y, heading, draw) {
  ctx.save();
  ctx.translate(x, y);
  ctx.rotate(heading * RADIANS);
  draw();
  ctx.restore();
}

function box(ctx, length, width, fill, pixel) {
  ctx.beginPath();
  ctx.rect(-length / 2, -width / 2, length, width);
  ctx.fillStyle = fill;
  ctx.fill();
  if (!pixel) return;
  ctx.strokeStyle = INK;
  ctx.lineWidth = 1.5 * pixel;
  ctx.stroke();
}

/** In the look of the world's obstacle_type, with the edge of the rectangle that the car crashes into.
 * picked: the one chosen in the editor, drawn with a thick orange edge. */
function drawObstacle(ctx, { x, y, length, width, heading_deg }, type, pixel, picked = false) {
  inPlace(ctx, x, y, heading_deg, () => {
    drawLook(ctx, type, length, width, pixel);
    const edge = [[-length / 2, -width / 2], [length / 2, -width / 2], [length / 2, width / 2], [-length / 2, width / 2]];
    if (picked) stroke(ctx, edge, '#f07a3a', 5 * pixel, true);
    stroke(ctx, edge, INK, 1.5 * pixel, true);
  });
}

/**
 * White bars across the walking direction, as on a zebra crossing: each bar runs along the road (the
 * crosswalk's width), and people step from bar to bar along its length. In the editor it has an edge.
 */
function drawCrosswalk(ctx, { x, y, length, width, heading_deg }, pixel, picked = false, editing = false) {
  inPlace(ctx, x, y, heading_deg, () => {
    const bar = Math.min(ZEBRA_BAR_M, length);
    ctx.fillStyle = '#fbfaf4';
    for (const at of zebraBars(length)) ctx.fillRect(at - bar / 2, -width / 2, bar, width);
    const edge = [[-length / 2, -width / 2], [length / 2, -width / 2], [length / 2, width / 2], [-length / 2, width / 2]];
    if (picked) stroke(ctx, edge, '#f07a3a', 4 * pixel, true);
    else if (editing) {
      ctx.setLineDash([4 * pixel, 3 * pixel]);
      stroke(ctx, edge, FAINT, 1.2 * pixel, true);
      ctx.setLineDash([]);
    }
  });
}

function drawMover(ctx, mover, n, { x, y, heading, speed, walked }, pixel, picked = false) {
  inPlace(ctx, x, y, heading, () => {
    if (picked) {
      const { length: l, width: w } = mover;
      stroke(ctx, [[-l / 2, -w / 2], [l / 2, -w / 2], [l / 2, w / 2], [-l / 2, w / 2]], '#f07a3a', 5 * pixel, true);
    }
    if (mover.kind === 'pedestrian') {          // from above, a person is too small to notice
      ctx.fillStyle = '#f07a3a59';
      ctx.beginPath();
      ctx.arc(0, 0, Math.max(0.9, 10 * pixel), 0, 7);
      ctx.fill();
    }
    drawMoverLook(ctx, mover, n, walked, speed, pixel);
  });
}

/** In the editor: its route as a dashed line, with the mover at its start, facing the next point. */
function drawRoute(ctx, mover, n, pixel, picked) {
  const { route, loop } = mover;
  ctx.setLineDash([5 * pixel, 4 * pixel]);
  stroke(ctx, route, picked ? '#f07a3a' : '#3d6e9e', 2 * pixel, loop);
  ctx.setLineDash([]);
  const [[x0, y0], [x1, y1]] = route;
  drawMover(ctx, mover, n, { x: x0, y: y0, heading: Math.atan2(y1 - y0, x1 - x0) / RADIANS, speed: 0, walked: 0 }, pixel, picked);
}

const STEADY = [42 / 255, 43 / 255, 41 / 255];      // INK

/** The radius of the planner's dots, in screen pixels: small in a dense row, bigger for a few points that stand far apart. */
export function dotSize(points, pixel) {
  const [first, last] = [points[0], points.at(-1)];
  const gap = Math.hypot(last[0] - first[0], last[1] - first[1]) / Math.max(1, points.length - 1) / pixel;
  return Math.max(2.3, Math.min(5.5, gap / 14));
}

/**
 * A line from drawLine(). One whose points have speeds is the planner's, and is drawn as dots: dark
 * where its speed stays the same, green where it speeds up, red where it slows down, as in the 3D view.
 */
function drawReaderLine(ctx, line, pixel) {
  const { points, width, color } = line;
  if (isPlanned(line)) {
    const [, size] = lit('planner', '', dotSize(points, pixel) * pixel);
    let last = null;
    points.forEach(([x, y], i) => {
      if (last && Math.hypot(x - last[0], y - last[1]) < 7 * pixel) return;
      last = [x, y];
      const [r, g, b] = mixSpeedColor(STEADY, speedChange(points, i)).map(part => Math.round(part * 255));
      ctx.fillStyle = `rgb(${r}, ${g}, ${b})`;
      ctx.beginPath();
      ctx.arc(x, y, size, 0, 7);
      ctx.fill();
    });
    return;
  }
  if (width < THIN_LINE) return stroke(ctx, points, color, 1.2 * pixel);
  // dark edges keep pale colors readable on the pale road
  const thickness = Math.max(width, 1.5 * pixel);
  stroke(ctx, points, INK, thickness + 2 * pixel);
  stroke(ctx, points, color, thickness);
}

function drawLidar(ctx, { x, y, heading_deg, lidar }, range, pixel) {
  lidar.forEach((distance, i) => {
    const angle = (heading_deg + i / lidar.length * 360) * RADIANS;
    const hit = distance > 0;
    const end = [x + Math.cos(angle) * (hit ? distance : range), y + Math.sin(angle) * (hit ? distance : range)];
    stroke(ctx, [[x, y], end], hit ? '#1f4e5f80' : '#1f4e5f2e', pixel);
    if (!hit) return;
    ctx.fillStyle = '#1f4e5f';
    ctx.fillRect(end[0] - 1.5 * pixel, end[1] - 1.5 * pixel, 3 * pixel, 3 * pixel);
  });
}

function drawCar(ctx, { x, y, heading_deg, front_wheels_deg }, { length, width, wheelbase }, pixel) {
  inPlace(ctx, x, y, heading_deg, () => {
    const larger = Math.max(1, CAR_PX * pixel / length);
    ctx.scale(larger, larger);
    pixel /= larger;
    const axle = wheelbase / 2, side = width * 0.43;
    box(ctx, length * 0.92, width * 0.75, '#c9502e', pixel);
    ctx.fillStyle = INK;
    ctx.fillRect(-length * 0.41, -width * 0.3, length * 0.47, width * 0.6);      // roof: the plain end is the front
    for (const [along, across, steer] of [
      [axle, side, front_wheels_deg[0]], [axle, -side, front_wheels_deg[1]], [-axle, side, 0], [-axle, -side, 0],
    ]) inPlace(ctx, along, across, -steer, () => box(ctx, ...WHEEL, INK));
  });
}

function drawScaleBar(ctx, scale, height) {
  const meters = gridStep(scale);
  ctx.strokeStyle = ctx.fillStyle = INK;
  ctx.lineWidth = 1.5;
  trace(ctx, [[10, height - 12], [10, height - 8], [10 + meters * scale, height - 8], [10 + meters * scale, height - 12]]);
  ctx.stroke();
  ctx.font = '12px "IBM Plex Mono", monospace';
  ctx.fillText(`${meters} m`, 16, height - 13);
}
