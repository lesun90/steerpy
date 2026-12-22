// Searching for the lowest spot in the fog. Across: every place is one control sequence. Up: its cost.
// options.mode: "friends" (random sampling), "walk" (gradient descent), or "hill" (walking, with a hill to turn up).
import { clamp, COLORS, dice, Graphic, range } from './kit.js';

export default function valley(host, { mode }) {
  const graphic = new Graphic(host, { label: 'A mountain landscape with valleys, and somebody looking for the deepest one.', draw });
  const hill = mode === 'hill' ? graphic.slider('hill', { min: 0, max: 10, step: 1, value: 2 }, restart) : { value: 4 };
  const STRIDES = mode === 'hill' ? 24 : 8;
  const start = mode === 'hill' ? 2.6 : 3.6;
  const stride = mode === 'friends' ? null : graphic.slider('stride', { min: 0.1, max: 6, step: 0.1, value: mode === 'hill' ? 2 : 1 }, restart);
  const begin = mode === 'walk' ? graphic.slider('start', { min: 0.2, max: 9.8, step: 0.2, value: start }, restart) : null;
  const friends = mode === 'friends' ? graphic.slider('friends', { min: 1, max: 60, step: 1, value: 8 }) : null;
  const random = dice(7);
  let walker, spots, seen, fog;

  if (mode === 'friends') graphic.button('▶ Send the friends', send);
  else graphic.button(`▶ Walk ${STRIDES} strides`, walk);
  const curtain = graphic.button('', () => { fog = !fog; showCurtain(); });
  restart();
  fog = mode !== 'hill';
  showCurtain();

  function showCurtain() { curtain.textContent = fog ? 'Lift the fog' : 'Back into the fog'; }

  /** The cost at x, from 0 to 10: a shallow valley on the left, a deep one on the right, and a hill between. */
  function ground(x) {
    const bump = (at, width, high) => high * Math.exp(-((x - at) ** 2) / width);
    // without its hill, one long way down
    if (mode === 'hill') return 1 + 0.17 * (x - 7.4) ** 2 + bump(5, 0.8, hill.value * 0.4) + bump(10, 0.6, 2);
    return 6.2 + 0.05 * (x - 5) ** 2 - bump(2.6, 1.5, 2.6) - bump(7.4, 1.6, 5.6) + bump(4.7, 1.1, hill.value * 0.55) + bump(0, 0.6, 1.5) + bump(10, 0.6, 1.5);
  }
  const slope = x => (ground(x + 0.01) - ground(x - 0.01)) / 0.02;

  function restart() {
    walker = begin ? begin.value : start;
    spots = mode === 'friends' ? [] : [walker];
    seen = [...spots];
  }

  function walk() {
    if (spots.length > 1) spots = [walker];
    let stridesLeft = STRIDES, wait = 0;
    graphic.animate(seconds => {
      wait -= seconds;
      if (wait > 0) return true;
      wait = 2.8 / STRIDES;
      // each stride shorter than the last, as in the lesson
      const length = stride.value * 0.35 * stridesLeft / STRIDES;
      walker = clamp(walker - length * slope(walker), 0.1, 9.9);
      spots.push(walker);
      seen.push(walker);
      return --stridesLeft > 0;
    });
  }

  function send() {
    spots = range(friends.value).map(() => 0.2 + 9.6 * random());
    seen = [...spots];
    walker = spots.reduce((a, b) => (ground(b) < ground(a) ? b : a));
  }

  let toX = x => x;
  graphic.onDrag((x, y) => (mode === 'friends' || y < 0 ? null : 'walker'), (_, x) => {
    walker = clamp((x - 20) / toX.scale, 0.1, 9.9);
    spots = [walker];
    seen.push(walker);
    begin?.set(walker);
  });

  function draw(pen) {
    const { width, height } = pen;
    const scale = (width - 40) / 10;
    toX = x => 20 + x * scale;
    toX.scale = scale;
    const toY = high => height - 30 - (high - 0.2) / 9 * (height - 60);
    const curve = range(121).map(i => [toX(i / 12), toY(ground(i / 12))]);
    pen.area([[toX(0), height], ...curve, [toX(10), height]], COLORS.road);
    pen.line(curve, COLORS.soft, 2);
    if (fog) {
      const { ctx } = pen;
      ctx.fillStyle = '#e4e0d6';
      ctx.fillRect(0, 0, width, height);
      for (const x of seen) pen.line([[toX(x - 0.12), toY(ground(x - 0.12))], [toX(x + 0.12), toY(ground(x + 0.12))]], COLORS.soft, 2);
    }
    if (mode === 'friends') for (const x of spots) pen.dot(toX(x), toY(ground(x)) - 7, 5, x === walker ? COLORS.orange : COLORS.blue, COLORS.ink);
    else {
      pen.line(spots.map(x => [toX(x), toY(ground(x)) - 9]), COLORS.orangeText, 1.5, [4, 4]);
      for (const x of spots) pen.dot(toX(x), toY(ground(x)) - 8, 3, COLORS.orangeText);
    }
    if (spots.length) {
      pen.dot(toX(walker), toY(ground(walker)) - 9, 9, COLORS.orange, COLORS.ink);
      pen.text(`cost ${ground(walker).toFixed(1)}`, clamp(toX(walker), 50, width - 50), toY(ground(walker)) - 30, { align: 'center', bold: true });
    }
    pen.text('every place is one control sequence', width / 2, height - 12, { align: 'center', color: COLORS.soft });
    graphic.say(words());
  }

  function words() {
    if (mode === 'friends') {
      if (!seen.length) return 'Nobody is out there yet. You only learn the height where somebody stands.';
      return `${spots.length} friends, and the lowest one stands at ${ground(walker).toFixed(1)}. The deepest spot of all is ${lowest().toFixed(1)}.`;
    }
    if (spots.length === 1) return 'Drag the walker anywhere, then let them walk.';
    if (Math.abs(slope(walker)) > 0.6) return `After ${spots.length - 1} strides: still on a slope.`;
    return ground(walker) > lowest() + 1 ? 'At the bottom of a valley. But not of the deepest one.' : 'At the bottom of the deepest valley.';
  }
  function lowest() { return Math.min(...range(201).map(i => ground(i / 20))); }
}
