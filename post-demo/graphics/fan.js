// How MPC chooses: many imagined ways to go on, what each one costs, and the cheapest. The box can be dragged.
// options.show: "horizon", "weights" or both.
import { clamp, COLORS, Graphic, range } from './kit.js';

const ROAD = 8, LENGTH = 17;     // meters of road in the picture
const WAYS = 15;
const SAFE = 2.4;                // closer than this to the box is a complaint
const mix = share => `hsl(${Math.round(130 - 130 * share)} 45% 42%)`;

export default function fan(host, { show = 'horizon weights' }) {
  const graphic = new Graphic(host, { label: 'A car on a road, a box, and many imagined ways to go on, each with its cost.', draw });
  const box = [10, 0.3];
  const horizon = show.includes('horizon') ? graphic.slider('looks ahead', { min: 2, max: 14, step: 1, value: 12, unit: 'm' }) : { value: 13 };
  const line = show.includes('weights') ? graphic.slider('weight, line', { min: 0, max: 20, step: 1, value: 2 }) : { value: 2 };
  const crash = show.includes('weights') ? graphic.slider('weight, box', { min: 0, max: 60, step: 5, value: 30 }) : { value: 30 };
  const across = graphic.slider('move the box', { min: -3, max: 3, step: 0.1, value: box[1], unit: 'm' }, side => { box[1] = side; });
  let place = null;
  graphic.onDrag(
    (x, y) => {
      if (!place) return null;
      const [bx, by] = place(box);
      return Math.hypot(x - bx, y - by) < 45 ? 'box' : null;
    },
    (_, x, y) => {
      box[0] = clamp((x - place.left) / place.scale, 6, LENGTH - 2);
      box[1] = clamp((place.middle - y) / place.scale, -3, 3);
      across.set(box[1]);
    },
  );

  /** One way: it slides to the side over the first 7 m, and goes on from there. */
  function way(side) {
    const points = range(horizon.value * 2 + 1).map(i => {
      const along = i / 2, share = clamp(along / 7, 0, 1);
      return [along, side * share * share * (3 - 2 * share)];
    });
    let onLine = 0, close = 0;
    for (const [x, y] of points) {
      onLine += line.value * y * y / points.length;
      const gap = Math.hypot(Math.max(0, Math.abs(x - box[0]) - 1.2), y - box[1]);
      close += crash.value * Math.max(0, SAFE - gap) / points.length;
    }
    return { points, onLine, close, cost: onLine + close };
  }

  function draw(pen) {
    const { width, height } = pen;
    const scale = Math.min((width - 30) / (LENGTH + 3), (height - 20) / ROAD);
    const middle = height / 2, left = 15 + 3 * scale;
    place = ([x, y]) => [left + x * scale, middle - y * scale];
    Object.assign(place, { scale, middle, left });
    pen.area([[0, middle - ROAD / 2 * scale], [width, middle - ROAD / 2 * scale], [width, middle + ROAD / 2 * scale], [0, middle + ROAD / 2 * scale]], COLORS.road);
    pen.line([[0, middle], [width, middle]], COLORS.blue, 2, [8, 7]);

    // straight on comes first: of two equally cheap ways it wins
    const ways = range(WAYS).map(i => way((i - (WAYS - 1) / 2) * 0.45)).sort((a, b) => Math.abs(a.points.at(-1)[1]) - Math.abs(b.points.at(-1)[1]));
    const best = ways.reduce((a, b) => (b.cost < a.cost - 1e-9 ? b : a));
    const worst = Math.max(...ways.map(each => each.cost), 1);
    for (const each of ways) pen.line(each.points.map(place), mix(each.cost / worst), 1.6);
    pen.line(best.points.map(place), COLORS.orange, 5);
    const [bx, by] = place(box);
    pen.box(bx, by, 2.4 * scale, 2 * scale, '#a97c4a', 0, COLORS.ink);
    pen.text('drag me', bx, by, { align: 'center', color: '#fffdf5', bold: true });
    pen.car(...place([-1.6, 0]), 3.4 * scale);
    graphic.say(`The cheapest way costs ${best.cost.toFixed(1)}: ${best.onLine.toFixed(1)} for leaving the line, ${best.close.toFixed(1)} for the box. Straight on costs ${ways[0].cost.toFixed(1)}.`);
  }
}
