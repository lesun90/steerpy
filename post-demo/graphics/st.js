// An ST graph: time across, distance along the path up, and the street under it. Three sliders shape the line.
// options.scene: "school" (nothing in the way), "car" (a car ahead), "person" (somebody who stands on the path) or
// "walker" (somebody who crosses, and is gone again).
import { COLORS, Graphic, range } from './kit.js';

const SECONDS = 7, METERS = 35;
const PARTS = [[0, 2], [2, 4], [4, 7]];
const SCENES = {
  school: [],
  car: [t => [9 + 2 * t, 14 + 2 * t]],
  person: [() => [18, 23]],
  walker: [t => (t >= 2.5 && t <= 5 ? [7, 12] : null)],
};
const NAMES = { car: 'the car ahead', person: 'a person', walker: 'a person crossing' };

export default function st(host, { scene = 'school' }) {
  const graphic = new Graphic(host, { label: 'A graph with time across and distance up, and a street with a car on it.', draw });
  const start = { school: [5, 0, 5], car: [5, 5, 5], person: [5, 5, 5], walker: [4, 4, 4] }[scene];
  const speeds = PARTS.map(([from, to], i) => graphic.slider(`${from} to ${to} s`, { min: 0, max: 5, step: 0.5, value: start[i], unit: 'm/s' }));
  let time = 0;
  graphic.button('▶ Drive it', () => {
    time = 0;
    graphic.animate(seconds => {
      time = Math.min(SECONDS, time + seconds);
      return time < SECONDS;
    });
  });

  const distance = t => PARTS.reduce((sum, [from, to], i) => sum + speeds[i].value * Math.max(0, Math.min(t, to) - from), 0);
  const blocks = SCENES[scene];
  const hits = t => blocks.some(block => {
    const part = block(t);
    return part && distance(t) > part[0] && distance(t) < part[1];
  });

  function draw(pen) {
    const { width, height } = pen;
    const left = 46, bottom = height - 96, top = 14, right = width - 16;
    const at = (t, s) => [left + t / SECONDS * (right - left), bottom - s / METERS * (bottom - top)];
    for (const s of [0, 10, 20, 30]) {
      pen.line([at(0, s), at(SECONDS, s)], COLORS.rule, 1);
      pen.text(`${s} m`, left - 6, at(0, s)[1], { align: 'right', color: COLORS.soft });
    }
    for (const t of range(SECONDS + 1)) pen.text(`${t} s`, at(t, 0)[0], bottom + 14, { align: 'center', color: COLORS.soft });

    for (const block of blocks) {
      const times = range(141).map(i => i / 20).filter(t => block(t));
      pen.area([...times.map(t => at(t, block(t)[1])), ...times.toReversed().map(t => at(t, block(t)[0]))], '#a3201455');
      const middle = times[times.length >> 1], [low, high] = block(middle);
      pen.text(NAMES[scene], at(middle, 0)[0], at(0, (low + high) / 2)[1], { align: 'center', bold: true, color: COLORS.bad });
    }
    const line = range(71).map(i => i / 10);
    const crash = line.find(hits);
    pen.line(line.map(t => at(t, distance(t))), COLORS.ink, 4);
    pen.line([at(time, 0), at(time, METERS)], COLORS.orange, 1.5, [4, 4]);
    pen.dot(...at(time, distance(time)), 6, COLORS.orange, COLORS.ink);
    if (crash !== undefined) pen.dot(...at(crash, distance(crash)), 9, COLORS.bad, COLORS.ink);

    // the street, seen from above, at the same moment
    const road = height - 38, scale = (width - 60) / (METERS + 6);
    pen.area([[0, road - 16], [width, road - 16], [width, road + 16], [0, road + 16]], COLORS.road);
    for (const block of blocks) {
      const part = block(time);
      if (part && scene === 'car') pen.box(40 + (part[0] + part[1]) / 2 * scale, road, 4.5 * scale, 2 * scale + 3, COLORS.blue, 0, COLORS.ink);
      if (scene === 'person') pen.dot(40 + 20.5 * scale, road, 6, COLORS.bad, COLORS.ink);
      if (scene === 'walker') pen.dot(40 + 9.5 * scale, road + 34 - 68 * Math.max(0, Math.min(1, (time - 1.5) / 4.5)), 6, COLORS.bad, COLORS.ink);
    }
    pen.car(40 + distance(time) * scale, road, 4.5 * scale);
    graphic.say(words(crash));
  }

  function words(crash) {
    if (crash !== undefined) return `Hit, after ${crash.toFixed(1)} s: the line runs into the red.`;
    const end = `${distance(SECONDS).toFixed(0)} m in ${SECONDS} s`;
    if (scene === 'walker' && distance(2.5) >= 12) return `No hit: already past when they come. ${end}.`;
    return scene === 'school' ? `${end}.` : `No hit. ${end}.`;
  }
}
