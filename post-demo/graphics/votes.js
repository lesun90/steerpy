// One number of the control sequence, the wheel, as MPPI chooses it: shake, taste, blend. Across: the wheel. Up: the cost.
// options.show: which sliders, of "samples", "noise" and "temperature".
import { clamp, COLORS, dice, Graphic, range } from './kit.js';

export default function votes(host, { show = 'samples noise temperature' }) {
  const graphic = new Graphic(host, { label: 'Copies of a plan as dots on a cost curve; the bigger the dot, the bigger its vote.', draw });
  const has = name => show.includes(name);
  const samples = has('samples') ? graphic.slider('SAMPLES', { min: 1, max: 60, step: 1, value: 20 }, shake) : { value: 20 };
  const noise = has('noise') ? graphic.slider('NOISE', { min: 0, max: 1, step: 0.05, value: 0.5 }, shake) : { value: 0.5 };
  const temperature = has('temperature') ? graphic.slider('TEMPERATURE', { min: 0.5, max: 60, step: 0.5, value: 5 }) : { value: 5 };
  const random = dice(3);
  let plan = 0, copies = [], rounds = 0;
  graphic.button('▶ Blend, and shake again', () => {
    plan = blend().wheel;
    rounds++;
    shake();
  });
  graphic.button('↻ Start over', () => {
    plan = 0;
    rounds = 0;
    shake();
  });
  shake();

  function shake() {
    copies = range(samples.value).map(() => clamp(plan + noise.value * (2 * random() - 1), -1, 1));
  }

  /** An obstacle straight ahead, with a bit more room on the right; a big turn costs too. */
  const cost = wheel => 42 * Math.exp(-((wheel + 0.05) ** 2) / 0.05) + 26 * (wheel - 0.05) ** 2 + 4;

  function blend() {
    const costs = copies.map(cost), best = Math.min(...costs);
    const weights = costs.map(each => 0.5 ** ((each - best) / temperature.value));
    const sum = weights.reduce((a, b) => a + b, 0);
    return {
      weights,
      wheel: copies.reduce((total, wheel, i) => total + wheel * weights[i], 0) / sum,
      effective: sum ** 2 / weights.reduce((a, b) => a + b * b, 0),
    };
  }

  function draw(pen) {
    const { width, height } = pen;
    const toX = wheel => width / 2 + wheel * (width / 2 - 30);
    const toY = high => height - 62 - high / 48 * (height - 90);
    const curve = range(101).map(i => i / 50 - 1).map(wheel => [toX(wheel), toY(cost(wheel))]);
    pen.area([[toX(-1), height - 50], ...curve, [toX(1), height - 50]], COLORS.road);
    pen.line(curve, COLORS.soft, 2);
    pen.text('the obstacle', toX(-0.05), toY(48) - 6, { align: 'center', color: COLORS.soft });
    for (const [wheel, name, align] of [[-1, 'full left', 'left'], [0, 'straight on', 'center'], [1, 'full right', 'right']]) {
      pen.text(name, toX(wheel), height - 34, { align, color: COLORS.soft });
    }
    const { weights, wheel, effective } = blend();
    copies.forEach((copy, i) => pen.dot(toX(copy), toY(cost(copy)) - 4, 2.5 + 9 * Math.sqrt(weights[i]), '#2f6f9f99', COLORS.ink));
    pen.arrow([toX(wheel), height - 12], [toX(wheel), height - 46], COLORS.orange, 4);
    pen.text('the blend', toX(wheel) + (wheel > 0.6 ? -10 : 10), height - 12, { align: wheel > 0.6 ? 'right' : 'left', color: COLORS.orangeText, bold: true });
    const where = Math.abs(wheel) < 0.2 ? 'nearly straight on, at the obstacle' : `${wheel < 0 ? 'left' : 'right'}, around the obstacle`;
    graphic.say(`Effective samples: ${effective.toFixed(0)} of ${copies.length}. The blend steers ${where}.${rounds ? ` Round ${rounds + 1}.` : ''}`);
  }
}
