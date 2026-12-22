// Six steps of Part 0. What a step can say is listed at the top of bench.js.
export const title = 'Part 0: Meet SteerPy', short = 'Part 0', lesson = 'part-0', file = 'controller.py';
export const next = { short: 'Part 4a', href: '?part=part-4a' };
export const knobs = { PEDAL: { step: 0.05, min: -1, max: 1 }, STEER: { step: 0.005, min: -1, max: 1 } };
const FUNCTION = ['def controller', ''];

export const steps = [
  {
    chapter: 'Two numbers', title: 'A car in a web page', show: ['top'], auto: true, run: { at: 8 },
    text: `<p>SteerPy is a car in a web page. There is nothing to install. You change a number in its Python code, and the car reacts, so you can try an idea while you still remember it.</p>
      <p>Right now the car heads for the desert. The <see part="planner middle">road</see> bends, and its code never looks at it. The <see part="error">red line</see> on the map shows how far it is from the middle.</p>
      <p>Point at a blue word, and it lights up on the right. Today you drive this car with two numbers, and then with two lines of your own code. Nothing here can break for good.</p>`,
  },
  {
    title: 'Sixty questions a second', show: ['speed', 'top'], main: 'speed', span: 8, run: { at: 5 }, code: ['PEDAL =', 'PEDAL ='], knobs: ['PEDAL'],
    text: `<p>SteerPy asks your code 60 times a second: what now? This code always gives the same answer: half gas, and the wheel straight.</p>
      <p>Somebody asked for 5 m/s, but this code does not listen. The car stands still now, and it can do 10 m/s at most.</p>
      <p><b>How will its speed go over the next five seconds?</b></p>`,
    draw: { on: 'speedPlot', seconds: 5, top: 12 },
    answer: ({ end }) => `<p><b>It still gets to 10 m/s.</b> ${end === null ? '' : end > 8.7 ? 'You saw that coming! ' : `Your line ended at ${end.toFixed(0)}. `}Half gas is not half speed, it only takes longer to get there. The pedal adds speed again and again, until the car is at its limit.</p>
      <p>Now drag the number in the code down to <code>0.2</code>. The pale car is your run before.</p>`,
    notes: [{ on: 'speedPlot', time: 1.9, value: 10, text: 'top speed', more: 'after 2 seconds' }], ghost: true,
  },
  {
    title: 'A little to the left', show: ['top'], main: 'top', zoom: 0.2, run: { set: { STEER: -0.1 }, at: 26, stop: true, fast: { speed: 3 } }, code: ['# -1: full left', 'STEER ='], knobs: ['STEER'],
    text: `<p>Back to half gas. -1 is full left, and we take <see code="STEER">a tenth of that</see>, and keep it there. Where does the car end up after half a minute?</p>`,
    guesses: ['Far away in the desert, on the left', 'Back where it started', 'On a spiral, turning tighter and tighter'], right: 1,
    answer: () => `<p><b>Back where it started.</b> The same wheel angle all the time makes a <see part="track">circle</see>. A gentle angle makes a wide one: this one is 80 m across.</p>`,
    notes: [{ on: 'map', at: [0, 0], text: 'back after 26 s' }],
  },
  {
    title: 'Get into the first corner', show: ['top'], main: 'top', zoom: 0.45, run: { at: 8, stop: true, fast: { speed: 2, until: 6 } }, code: ['PEDAL =', 'STEER ='], knobs: ['PEDAL', 'STEER'], ghost: true,
    best: ({ max }) => [max, `${max.toFixed(2)} m from the middle, at most.`],
    hint: 'A tenth is too much, and nothing is too little. The road is forgiving between about -0.02 and -0.03.',
    text: `<p>Now you drive, with two numbers. Drag one, or type it and press Enter.</p>
      <p>With a <see code="STEER">STEER</see> of 0, the car drives straight past the corner. With -0.1, it was off the road long before it. So think small.</p>
      <p><b>Goal: into the first corner, without leaving the road.</b> The pale car is your last try.</p>`,
    goal: ({ max, x, y, speed }) => {
      if (max < 6 && x > 45 && y > 9) return [true, '<b>You made it into the corner with closed eyes.</b> One moment more, and it would be off the road anyway: the straight wants no wheel, the corner wants a lot, and your code has one number for both.'];
      if (speed < 9) return [false, '<b>Not there yet.</b> The car was too slow. Give it more gas.'];
      if (x > 30 && y > 18.6) return [false, '<b>It turned left too early,</b> and left the road before the corner. Still too much wheel. Closer to 0!'];
      if (x > 45) return [false, '<b>It drove past the corner,</b> on the outside. A tiny bit more to the left.'];
      return [false, '<b>That is a lot of wheel!</b> Fun, but no way to get to the corner. Think much smaller.'];
    },
  },
  {
    chapter: 'Your own code', title: 'Break the code', show: ['top', 'speed'], run: { at: 1 }, byHand: true, code: FUNCTION, knobs: [],
    text: `<p>These two lines are the rest of the code: every time SteerPy asks, they hand back your two numbers.</p>
      <p>Delete the last <code>]</code>, and press <b>Run</b>. What will SteerPy do?</p>`,
    guesses: ['It drives anyway', 'It stops, and shows where the mistake is', 'It puts the ] back'], right: 1,
    forMe: ['Delete it for me', text => text.replace('[PEDAL, STEER]', '[PEDAL, STEER')],
    onError: () => `<p><b>It stops, and shows where the mistake is.</b> Put the <code>]</code> back and press <b>Run</b>: the car drives again.</p>`,
    noError: 'It still drives, so no harm done. Is the last <code>]</code> gone?',
  },
  {
    title: 'Your first real code', show: ['top'], main: 'top', zoom: 0.2, run: { at: 20, fast: { speed: 3 } }, byHand: true, code: FUNCTION, knobs: [],
    text: `<p>One number cannot do a straight <b>and</b> a corner. So give the corner its own. <code>car.x</code> says how far along the first straight the car is, and the corner begins a little after 35 m. Add these two lines before the last one, and press <b>Run</b>:</p>
      <pre>    if car.x &gt; 35:
        return [PEDAL, -0.1]</pre>
      <p><b>Goal: still on the road after 20 seconds.</b></p>`,
    forMe: ['Type it for me', text => (text.includes('car.x') ? text : text.replace(/(def controller.*\n)/, '$1    if car.x > 35:\n        return [PEDAL, -0.1]\n'))],
    goal: ({ max }) => (max < 6
      ? [true, '<b>More than halfway around,</b> with two lines of your own! It still never looks at the road, and the next corner shows it. Part 1 gives it eyes.']
      : [false, '<b>It left the road.</b> Are the two lines in, before the last one, and four spaces further in than <code>def</code>?']),
  },
];
