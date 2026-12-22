// The planner's search on its SL lattice: layers, nodes, joins and their costs, node by node (dynamic programming).
// The road is the lesson's, pulled straight: s along it, l to the side. The dead end can be dragged, and the search is
// done again at once. A click on a node that has a cost shows the cheapest way to it.
import { clamp, COLORS, Graphic, range } from './kit.js';

const LAYERS = [17, 34, 51], NODES = [4, 2, 0, -2, -4];      // s of each layer, l of each node
const EDGE = 6, END = 55;                                    // meters
const CAR = { long: 2.25, wide: 1 };                         // half of its size
const DIVIDER = { s: 28, l: 1, long: 11.25, wide: 1 };
const SAFE_GAP = 1, WEIGHT_COLLISION = 200, HIT_COST = 100000, WEIGHT_LANE_KEEP = 1;     // as in planner.py
const WORDS_PX = 76;                                         // width of 'dead end'
const ALL = LAYERS.length * NODES.length;

const isHit = cost => cost >= HIT_COST;
const show = cost => (isHit(cost) ? 'hit' : String(Math.round(cost)));

export default function lattice(host) {
  const graphic = new Graphic(host, { label: 'The road pulled straight, with three layers of five nodes, the joins between them and what they cost.', draw });
  const deadEnd = { s: 40.5, l: -3, long: 1, wide: 2.25 };
  let done = 0;                  // nodes whose cheapest way is known
  let asked = null;              // [layer, node] that the reader clicked
  let costs, best, place = null;

  graphic.button('▶ Next node', () => { done = Math.min(ALL, done + 1); asked = null; });
  graphic.button('Finish the search', () => { done = ALL; asked = null; });
  graphic.button('↺ Clear', () => { done = 0; asked = null; });

  /** l of a smooth join at a share of its length. */
  const along = (from, to, share) => from + (to - from) * share * share * (3 - 2 * share);

  /** What one join pays: every meter off the middle, squared, and coming too close to an obstacle. */
  function joinCost(s0, l0, s1, l1) {
    let cost = 0;
    for (let s = s0 + 1; s <= s1; s++) {
      const l = along(l0, l1, (s - s0) / (s1 - s0));
      cost += WEIGHT_LANE_KEEP * l * l;
      for (const obstacle of [DIVIDER, deadEnd]) {
        const gap = Math.hypot(Math.max(0, Math.abs(s - obstacle.s) - obstacle.long - CAR.long), Math.max(0, Math.abs(l - obstacle.l) - obstacle.wide - CAR.wide));
        if (gap === 0) cost += HIT_COST;
        else cost += WEIGHT_COLLISION * Math.max(0, SAFE_GAP - gap);
      }
    }
    return cost;
  }

  /** costs[layer][node][from] of every join, and best[layer][node]: {cost, from}, the cheapest way there. */
  function search() {
    costs = LAYERS.map((s, layer) => NODES.map(l => (
      layer ? NODES.map(from => joinCost(LAYERS[layer - 1], from, s, l)) : [joinCost(0, 0, s, l)]
    )));
    best = [];
    LAYERS.forEach((_, layer) => {
      best.push(NODES.map((__, node) => ways(layer, node).reduce((a, b) => (b.cost < a.cost ? b : a))));
    });
  }
  const ways = (layer, node) => costs[layer][node].map((join, from) => ({ from, join, cost: join + (layer ? best[layer - 1][from].cost : 0) }));
  const known = (layer, node) => layer * NODES.length + node < done;

  /** The nodes of the cheapest way to this one, first layer first. */
  function wayTo(layer, node) {
    const way = [];
    for (let at = layer, n = node; at >= 0; n = best[at][n].from, at--) way.unshift(n);
    return way;
  }
  const cheapest = () => NODES.reduce((a, _, node) => (best[LAYERS.length - 1][node].cost < best[LAYERS.length - 1][a].cost ? node : a), 0);

  search();

  graphic.onDrag((x, y) => {
    if (!place) return null;
    const [ox, oy] = place(deadEnd.s, deadEnd.l);
    if (Math.abs(x - ox) < 26 && Math.abs(y - oy) < deadEnd.wide * place.high + 6) return 'dead end';
    for (let layer = 0; layer < LAYERS.length; layer++) {
      for (let node = 0; node < NODES.length; node++) {
        const [nx, ny] = place(LAYERS[layer], NODES[node]);
        if (known(layer, node) && Math.hypot(x - nx, y - ny) < 20) return [layer, node];
      }
    }
    return null;
  }, (what, x, y) => {
    if (Array.isArray(what)) {
      asked = what;
      return;
    }
    deadEnd.s = clamp((x - place.left) / place.wide, 8, END - 1);
    deadEnd.l = clamp((place.middle - y) / place.high, -EDGE - 2.7, EDGE + 2.7);     // off the road, but still in the picture
    asked = null;
    search();
  });

  function draw(pen) {
    const { width, height } = pen;
    const left = 46, wide = (width - left - 26) / END, high = (height - 96) / (2 * EDGE), middle = 44 + EDGE * high;
    place = (s, l) => [left + s * wide, middle - l * high];
    Object.assign(place, { left, wide, high, middle });
    const curve = (layer, from, to) => {
      const s0 = layer ? LAYERS[layer - 1] : 0, l0 = layer ? NODES[from] : 0;
      return range(19).map(i => place(s0 + (LAYERS[layer] - s0) * i / 18, along(l0, NODES[to], i / 18)));
    };
    const block = ({ s, l, long, wide: half }) => {
      const [x, y] = place(s, l);
      pen.box(x, y, 2 * long * wide, 2 * half * high, '#a97c4a', 0, COLORS.ink);
    };

    pen.area([place(0, EDGE), place(END, EDGE), place(END, -EDGE), place(0, -EDGE)], COLORS.road);
    pen.line([place(0, 0), place(END, 0)], COLORS.good, 2, [8, 6]);
    for (const l of [-4, 0, 4]) pen.text(`${l > 0 ? '+' : ''}${l}`, left - 10, place(0, l)[1], { align: 'right', color: COLORS.soft });
    pen.text('l', 14, middle, { color: COLORS.soft, bold: true });
    pen.text('s, meters along the road', place(END, 0)[0], height - 14, { align: 'right', color: COLORS.soft });
    LAYERS.forEach((s, layer) => pen.text(`layer ${layer + 1}`, place(s, 0)[0], 18, { align: 'center', color: COLORS.purple, bold: true }));
    block(DIVIDER);
    block(deadEnd);

    // every join, faint; and the one that each finished node keeps
    LAYERS.forEach((_, layer) => NODES.forEach((__, node) => costs[layer][node].forEach((___, from) => pen.line(curve(layer, from, node), '#6d4c8f30', 1))));
    LAYERS.forEach((_, layer) => NODES.forEach((__, node) => {
      if (known(layer, node)) pen.line(curve(layer, best[layer][node].from, node), isHit(best[layer][node].cost) ? '#a3201470' : '#6d4c8fb0', 2);
    }));

    const finished = done === ALL;
    const path = asked ? wayTo(...asked) : finished ? wayTo(LAYERS.length - 1, cheapest()) : [];
    path.forEach((node, layer) => pen.line(curve(layer, path[layer - 1] ?? 0, node), COLORS.orange, 6));

    // the node that is next: every join into it, with cost so far + the join's own cost
    const now = finished || asked ? null : [Math.floor(done / NODES.length), done % NODES.length];
    if (now) {
      const [layer, node] = now;
      const keep = best[layer][node].from;
      ways(layer, node).forEach(({ from }) => pen.line(curve(layer, from, node), from !== keep ? '#e36b2470' : isHit(best[layer][node].cost) ? COLORS.bad : COLORS.orange, from === keep ? 4 : 2, from === keep ? [] : [5, 5]));
      ways(layer, node).forEach(({ from, join }) => {
        const [x, y] = curve(layer, from, node)[layer ? 5 : 9], text = isHit(join) ? 'hit' : `+${show(join)}`;
        pen.box(x, y, 13 + 8 * text.length, 20, '#fffdf5', 0, from === keep ? COLORS.orange : COLORS.faint);
        pen.text(text, x, y, { align: 'center', bold: from === keep, color: isHit(join) ? COLORS.bad : COLORS.ink, size: 12 });
      });
    }

    const [dx, dy] = place(DIVIDER.s, DIVIDER.l), [ex, ey] = place(deadEnd.s, deadEnd.l);
    pen.text('divider', dx, dy, { align: 'center', color: '#fffdf5', bold: true });
    // beside the block when the next layer leaves room for the words, or else under it (over it, low on the road)
    const side = ex + deadEnd.long * wide + 8, next = LAYERS.find(s => s > deadEnd.s);
    if ((next === undefined ? width : place(next, 0)[0] - 16) - side > WORDS_PX) {
      pen.text('dead end', side, ey - 8, { color: COLORS.ink, bold: true });
      pen.text('drag me', side, ey + 9, { color: COLORS.orangeText, bold: true });
    } else {
      const low = ey + deadEnd.wide * high + 12, y = low < height - 28 ? low : ey - deadEnd.wide * high - 12;
      pen.text('dead end: drag me', clamp(ex, 80, width - 80), y, { align: 'center', color: COLORS.orangeText, bold: true });
    }

    pen.dot(...place(0, 0), 8, COLORS.orange, COLORS.ink);
    LAYERS.forEach((s, layer) => NODES.forEach((l, node) => {
      const [x, y] = place(s, l), isNow = now?.[0] === layer && now[1] === node;
      if (!known(layer, node)) return pen.dot(x, y, isNow ? 11 : 6, isNow ? '#f6d9bf' : COLORS.purple, isNow ? COLORS.orange : null);
      const { cost } = best[layer][node], text = show(cost);
      pen.box(x, y, 16 + 8.5 * text.length, 25, isHit(cost) ? '#7a5a52' : COLORS.purple, 0, asked?.[0] === layer && asked[1] === node ? COLORS.orange : COLORS.ink);
      pen.text(text, x, y, { align: 'center', bold: true, color: '#fffdf5' });
    }));
    graphic.say(words(now));
  }

  const scored = () => Math.min(done, NODES.length) + Math.max(0, done - NODES.length) * NODES.length;

  function words(now) {
    if (asked) return `The cheapest way to this node costs ${show(best[asked[0]][asked[1]].cost)}. Every node knows its own.`;
    if (!now) {
      const { cost } = best[LAYERS.length - 1][cheapest()];
      return `${isHit(cost) ? 'Every path hits something now' : `The cheapest path costs ${show(cost)}`}. ${scored()} joins scored, instead of 125 whole paths.`;
    }
    const [layer, node] = now, { from, join, cost } = best[layer][node];
    const count = `Joins scored: ${scored() + costs[layer][node].length}.`;
    if (!layer) return `One join leads to this node. Its cost: ${show(join)}. ${count}`;
    if (isHit(cost)) return `Five joins lead to this node, and every way there hits something. ${count}`;
    return `Five joins lead to this node. The cheapest way: ${show(best[layer - 1][from].cost)} so far + ${show(join)} = ${show(cost)}. ${count}`;
  }
}
