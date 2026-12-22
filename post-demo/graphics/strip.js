// s and l: a point beside a curvy road, and the same point on the road pulled straight. The point can be dragged.
import { clamp, COLORS, Graphic, range } from './kit.js';

const HALF = 6;                  // meters from the middle to the edge
const TOTAL = 70;                // meters of road
const OBSTACLE = [44, 2.5];

// the middle of the road: straight, a left bend, and a right bend
const MIDDLE = (() => {
  const points = [[0, 0, -0.35]];
  for (let s = 0; s < TOTAL; s += 0.5) {
    const [x, y, angle] = points.at(-1);
    const bend = s < 14 ? 0 : s < 42 ? 0.052 : -0.055;
    points.push([x + 0.5 * Math.cos(angle), y + 0.5 * Math.sin(angle), angle + 0.5 * bend]);
  }
  return points;
})();

export default function strip(host) {
  const graphic = new Graphic(host, { label: 'A curvy road from above, and the same road pulled straight.', draw });
  let point = [22, -3];          // s, l
  let view = null;
  const along = graphic.slider('s', { min: 0, max: TOTAL, step: 1, value: point[0], unit: 'm' }, s => { point[0] = s; });
  const beside = graphic.slider('l', { min: -HALF, max: HALF, step: 0.5, value: point[1], unit: 'm' }, l => { point[1] = l; });
  const showSliders = () => {
    along.set(point[0]);
    beside.set(point[1]);
  };

  const curvy = ([s, l]) => {
    const [x, y, angle] = MIDDLE[Math.round(clamp(s, 0, TOTAL) * 2)];
    return [x - l * Math.sin(angle), y + l * Math.cos(angle)];
  };

  graphic.onDrag((x, y) => (view ? (y < view.split ? 'road' : 'strip') : null), (part, x, y) => {
    if (part === 'strip') {
      point = [clamp((x - view.left) / view.wide, 0, TOTAL), clamp((view.line - y) / view.high, -HALF, HALF)];
      showSliders();
      return;
    }
    // the place on the middle line that is nearest, and the distance from it
    const [wx, wy] = view.toRoad(x, y);
    let best = [Infinity, 0];
    MIDDLE.forEach(([mx, my], i) => {
      const gap = Math.hypot(wx - mx, wy - my);
      if (gap < best[0]) best = [gap, i];
    });
    const [mx, my, angle] = MIDDLE[best[1]];
    const l = (wy - my) * Math.cos(angle) - (wx - mx) * Math.sin(angle);
    point = [best[1] / 2, clamp(l, -HALF, HALF)];
    showSliders();
  });

  function draw(pen) {
    const { width, height } = pen;
    const split = height * 0.64;
    const xs = MIDDLE.map(([x]) => x), ys = MIDDLE.map(([, y]) => y);
    const [x0, x1, y0, y1] = [Math.min(...xs) - 7, Math.max(...xs) + 7, Math.min(...ys) - 7, Math.max(...ys) + 7];
    const scale = Math.min(width / (x1 - x0), split / (y1 - y0));
    const dx = (width - scale * (x1 - x0)) / 2, dy = (split - scale * (y1 - y0)) / 2;
    const place = ([x, y]) => [dx + (x - x0) * scale, split - dy - (y - y0) * scale];
    const left = 20, wide = (width - 40) / TOTAL, line = split + (height - split) / 2 + 6;
    const high = (height - split - 44) / (2 * HALF);
    view = { split, left, wide, high, line, toRoad: (x, y) => [(x - dx) / scale + x0, (split - dy - y) / scale + y0] };
    const straight = ([s, l]) => [left + s * wide, line - l * high];

    for (const [to, s] of [[p => place(curvy(p)), scale], [straight, wide]]) {
      const meters = range(TOTAL + 1);
      pen.area([...meters.map(i => to([i, HALF])), ...meters.toReversed().map(i => to([i, -HALF]))], COLORS.road);
      for (const at of [10, 20, 30, 40, 50, 60]) pen.line([to([at, HALF]), to([at, -HALF])], COLORS.purple, 1, [2, 5]);
      pen.line(meters.map(i => to([i, 0])), COLORS.good, 2.5);
      const [os, ol] = OBSTACLE;
      pen.area([to([os - 2, ol - 1.2]), to([os + 2, ol - 1.2]), to([os + 2, ol + 1.2]), to([os - 2, ol + 1.2])], '#a97c4a');
      const [ps, pl] = point;
      pen.line(range(41).map(i => to([ps * i / 40, 0])), COLORS.orange, 5);
      pen.line([to([ps, 0]), to([ps, pl])], COLORS.bad, 4);
      pen.dot(...to([ps, pl]), Math.max(8, s * 0.5), COLORS.orange, COLORS.ink);
    }
    pen.text('the road, from above', 12, 16, { color: COLORS.soft });
    pen.text('the same road, pulled straight', 12, split + 12, { color: COLORS.soft });
    const [s, l] = point;
    graphic.say(`s = ${s.toFixed(0)} m along the road, l = ${l.toFixed(1)} m: ${Math.abs(l) < 0.3 ? 'on the middle' : l > 0 ? 'left of the middle' : 'right of the middle'}.`);
  }
}
