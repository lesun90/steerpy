// Why P alone makes a snake: a person walks to a painted line, and turns toward it more the further away they are.
// options.d: show the slider for D as well.
import { COLORS, Graphic } from './kit.js';

const START = 3;                 // meters beside the line
const SPEED = 2.2;               // meters per second along the field
const TURN = 1.1;                // how much the distance turns the walker
const FIELD_M = 26;

export default function field(host, { d }) {
  const graphic = new Graphic(host, { label: 'A person walks across a field toward a painted line, seen from above.', draw });
  let side, turn, track, waiting, crossed;
  const calm = d === undefined ? { value: 0 } : graphic.slider('D', { min: 0, max: 4, step: 0.1, value: 0 }, start);
  const next = graphic.button('', () => {
    if (waiting) go();
    else start();
  });
  start();

  function start() {
    side = START;
    turn = 0;                    // sideways speed: the way the nose points
    track = [[0, side]];
    crossed = d !== undefined;   // with D there is nothing to stop and look at
    go();
  }

  function go() {
    waiting = false;
    next.textContent = '↻ Start again';
    graphic.animate(seconds => {
      const parts = 5;
      for (let i = 0; i < parts; i++) {
        const before = side;
        turn += (-TURN * side - calm.value * turn) * seconds / parts;
        side += turn * seconds / parts;
        if (!crossed && before > 0 && side <= 0) {
          crossed = true;
          waiting = true;
          side = 0;
          next.textContent = '▶ Go on';
          return false;
        }
      }
      const along = track.at(-1)[0] + SPEED * seconds;
      track.push([along, side]);
      return along < FIELD_M;
    });
  }

  function draw(pen) {
    const { width, height } = pen;
    const scale = Math.min((width - 40) / FIELD_M, (height - 60) / 8);
    const at = ([along, off]) => [20 + along * scale, height / 2 - off * scale];
    pen.line([[0, height / 2], [width, height / 2]], '#fffdf5', 9);
    pen.line([[0, height / 2], [width, height / 2]], COLORS.faint, 1);
    pen.text('the line', width - 12, height / 2 + 18, { align: 'right', color: COLORS.soft });
    pen.line(track.map(at), COLORS.ink, 2);
    const [x, y] = at([track.at(-1)[0], side]);
    const angle = Math.atan2(-turn, SPEED);
    if (Math.abs(side) > 0.08) pen.line([[x, y], [x, height / 2]], COLORS.bad, 2.5);
    pen.arrow([x, y], [x + 46 * Math.cos(angle), y + 46 * Math.sin(angle)], COLORS.orangeText, 3);
    pen.dot(x, y, 9, COLORS.orange, COLORS.ink);
    if (waiting) graphic.say('On the line. The error is 0, so you stop turning. Now look at your nose: the arrow still points across.');
    else if (Math.abs(side) < 0.12 && Math.abs(turn) < 0.12) graphic.say('On the line, and walking along it.');
    else graphic.say(`${Math.abs(side).toFixed(1)} m beside the line: ${Math.abs(side) > 1.2 ? 'turning hard toward it' : 'turning toward it a little'}.`);
  }
}
