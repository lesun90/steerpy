// P and I on an escalator that goes down: how far a person gets whose rule is "the further from the top, the faster".
// options.patience: show the slider for I as well.
import { clamp, COLORS, Graphic, range } from './kit.js';

const START = 20;                // steps below the top
const STAIRS = 2;                // steps per second that the escalator goes down
const FASTEST = 7;               // steps per second a person can run
const STEPS_SHOWN = 24;

export default function escalator(host, { patience }) {
  const graphic = new Graphic(host, { label: 'A person walks up an escalator that goes down.', draw });
  let below = START, pile = 0, time = 0;
  const push = graphic.slider('P', { min: 0.1, max: 1.5, step: 0.1, value: 0.4 });
  const annoyed = patience === undefined ? { value: 0 } : graphic.slider('I', { min: 0, max: 1, step: 0.05, value: 0 });
  graphic.button('↻ Start at the bottom', start);
  start();

  const walking = () => clamp(push.value * below + annoyed.value * pile, -FASTEST, FASTEST);

  function start() {
    below = START;
    pile = 0;
    time = 0;
    graphic.animate(seconds => {
      time += seconds;
      pile += below * seconds;
      below = clamp(below + (STAIRS - walking()) * seconds, -4, START + 2);
    });
  }

  function draw(pen) {
    const { width, height } = pen;
    const size = Math.min((width - 60) / (STEPS_SHOWN + 5), (height - 90) / (STEPS_SHOWN * 0.62));
    const rise = size * 0.62;
    const top = [width - 5.5 * size - 10, height - 40 - rise * STEPS_SHOWN];
    const at = steps => (steps > 0 ? [top[0] - steps * size, top[1] + steps * rise] : [top[0] - steps * size, top[1]]);

    pen.area([at(0), [width - 10, top[1]], [width - 10, top[1] + 10], [at(0)[0], top[1] + 10]], COLORS.faint);
    pen.text('the top', width - 12, top[1] + 24, { align: 'right', color: COLORS.soft });
    const slide = (time * STAIRS) % 1;
    for (const i of range(STEPS_SHOWN)) {
      const [x, y] = at(i + slide);
      pen.area([[x, y], [x - size, y], [x - size, y + rise], [x - size, y + rise + 6], [x, y + 6]], i % 2 ? '#d6cdb4' : COLORS.road);
      pen.line([[x, y], [x - size, y], [x - size, y + rise]], COLORS.faint, 1);
    }

    const [x, y] = at(below);
    pen.line([[x, y - 8], [x, y - 24]], COLORS.orange, 7);
    pen.line([[x - 5, y], [x, y - 10], [x + 5, y]], COLORS.ink, 3);
    pen.dot(x, y - 33, 6, COLORS.orange, COLORS.ink);
    const speed = walking();
    pen.arrow([x + 14, y - 30], [x + 14 + speed * 11, y - 30 - speed * 7], COLORS.orangeText);
    pen.arrow([x - 14, y - 14], [x - 14 - STAIRS * 11, y - 14 + STAIRS * 7], COLORS.soft);

    pen.text(`walks up ${speed.toFixed(1)}`, 14, 20, { color: COLORS.orangeText, bold: true });
    pen.text(`stairs go down ${STAIRS.toFixed(1)}`, 14, 40, { color: COLORS.soft, bold: true });
    if (patience !== undefined) {
      pen.text('the pile', 14, 66);
      pen.area([[14, 78], [14 + clamp(pile * 1.1, 0, width * 0.4), 78], [14 + clamp(pile * 1.1, 0, width * 0.4), 92], [14, 92]], COLORS.blue);
    }
    graphic.say(words(speed));
  }

  function words(speed) {
    const steps = Math.abs(below).toFixed(below > 1.95 ? 0 : 1);
    if (Math.abs(speed - STAIRS) > 0.1) return speed > STAIRS ? 'Faster than the stairs: up it goes.' : 'Slower than the stairs: back down.';
    if (below > 0.3) return `Stuck ${steps} steps below the top: walking exactly as fast as the stairs go down.`;
    return below < -0.3 ? 'Past the top!' : 'At the top, walking on the spot.';
  }
}
