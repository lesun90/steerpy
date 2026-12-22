// Seven steps of Part 4a. What a step can say is listed at the top of bench.js.
export const title = 'Part 4a: Everything Needs a Plan', short = 'Part 4a', lesson = 'part-4a', file = 'planner.py';
export const next = { short: 'Part 4b', href: '?part=part-0' };       // there is no demo of Part 4b: back to the other one
export const knobs = {
  PATH_PLANNING_HORIZON: { step: 5, min: 10, max: 100 },
  WEIGHT_LANE_KEEP: { step: 0.5, min: 0, max: 10 },
};
const HORIZON = ['PATH_PLANNING_HORIZON =', 'PATH_PLANNING_HORIZON ='];

export const steps = [
  {
    chapter: 'The trap', title: 'The roomy side', show: ['top'], main: 'top', zoom: 0.5, auto: true, run: { set: { PATH_PLANNING_HORIZON: 20 }, at: 11 },
    text: `<p>You are in the back seat on a wide street. A delivery truck stands in your lane, and the gap to its right looks roomy. The driver sees orange cones far ahead, closing that side. So she pulls left now, early, and never gets near the cones.</p>
      <p>Our car is not that clever yet. A long row of obstacles, the <b>divider</b>, splits the road in two. The car takes the roomy lane, and finds the <b>dead end</b> when it is already inside.</p>
      <p>It needs somebody who looks far down the road and chooses the way: a <b>path planner</b>. Today you find out how it chooses.</p>`,
  },
  {
    title: 'How far must it see?', show: ['top'], main: 'top', zoom: 0.5, ghost: true, run: { set: { PATH_PLANNING_HORIZON: 20 }, at: 13, onHit: true }, code: HORIZON, knobs: ['PATH_PLANNING_HORIZON'],
    best: (_, { PATH_PLANNING_HORIZON: horizon }) => [horizon, `a horizon of ${horizon} m.`],
    hint: 'The car needs about 15 m to change lanes, and the divider is 22.5 m long. It must see the dead end before the lane change begins.',
    text: `<p>This car had a planner, but a short-sighted one. It looked 20 m down the road, a bit more than four car lengths. How far a planner looks is its <b>planning horizon</b>.</p>
      <p>The purple curves are the ways it considers. The black dots are the one it chose, the <see part="planner">planner path</see>.</p>
      <p><b>Goal: past the divider without touching anything.</b> Drag the number, let go, and watch. How short a horizon is enough? The pale car is your last try.</p>`,
    goal: ({ hit, time, max }) => {
      if (hit && time < 7) return [false, '<b>So close!</b> It sees the dead end in time to change its mind, but not in time to get there. It scrapes along the front of the divider.'];
      if (hit) return [false, '<b>Into the dead end.</b> When the dead end came into its horizon, the car was already beside the divider. It must look further.'];
      if (max > 4.6) return [true, '<b>Through!</b> But look how far it swings out, nearly to the edge of the road. You see why in two steps: a long horizon stretches everything it chooses from. Try less.'];
      return [true, '<b>Through, and calm.</b> It sees the dead end while there is still room to change lanes. The divider is 22.5 m long and a lane change takes about 15 m, so the horizon must be a bit under 40 m, at least.'];
    },
  },
  {
    chapter: 'The lattice', title: 'How far along, how far to the side', graphic: { name: 'strip' },
    text: `<p>On a road that bends, "left of the middle" points another way in every corner. A running track does it better: "lane 3, at the 200 m mark".</p>
      <p>The planner measures along the middle of the road, its <b>reference line</b>, the green one. Every place gets two numbers: <b><var>s</var></b>, how far along the reference line, and <b><var>l</var></b>, how far to the side of it. Left is plus, right is minus.</p>
      <p>Drag the point, in either picture. How do you get around the brown obstacle?</p>`,
    guesses: ['Have another <var>l</var> when <var>s</var> gets there', 'Have another <var>s</var> when <var>l</var> gets there'], right: 0,
    answer: () => '<p><b>Have another <var>l</var> when <var>s</var> gets there.</b> On the straight strip that is easy to see, whatever the road does. Turning <var>x</var> and <var>y</var> into <var>s</var> and <var>l</var> is called the <b>SL projection</b>.</p>',
  },
  {
    title: 'Layers, nodes and joins', show: ['SL', 'top'], main: 'SL', zoom: 0.5, run: { at: 2, stop: true }, auto: false,
    text: `<p>The <see part="SL">SL</see> plot is our road, pulled straight: <var>s</var> to the right, <var>l</var> up. The divider stands above the green reference line, and the dead end below its far end.</p>
      <p>The planner cannot look at every path there is. It puts three lines across the road, the <b>layers</b>, and five purple dots on each, the <b>nodes</b>. Smooth curves, the <b>joins</b>, lead from every node to every node of the next layer. All of it together is a <b>lattice</b>.</p>
      <p>How many of a layer's five nodes can the car use beside the divider?</p>`,
    labels: [{ on: 'SL', at: [28.5, 1], text: 'divider', plain: true }, { on: 'SL', at: [47, -3], text: 'dead end', plain: true }],
    notes: [4, -2, -4].map(l => ({ on: 'SL', at: [17, l], text: 'fits' })),
    guesses: ['One', 'Three', 'All five'], right: 1,
    answer: () => '<p><b>Three:</b> two in the wide lane, at <var>l</var> = -2 and -4, and one in the narrow lane, at <var>l</var> = 4. The other two put the car on the divider. The black line is the path that the planner chose: through the narrow lane.</p>',
  },
  {
    chapter: 'The cheapest path', title: 'What a path costs', show: ['top'], main: 'top', zoom: 0.5, run: { set: { WEIGHT_LANE_KEEP: 0 }, at: 24, fast: { speed: 2, until: 8 } }, code: ['WEIGHT_LANE_KEEP =', 'WEIGHT_LANE_KEEP ='], knobs: ['WEIGHT_LANE_KEEP'],
    text: `<p>Which path is the best one? The planner drives every join in its head, and adds up a <b>cost</b> for each meter. Coming close to an obstacle is dear, and touching one costs more than anything else.</p>
      <p>Being off the reference line costs a little, too: that is <see code="WEIGHT_LANE_KEEP">lane keep</see>. Its <b>weight</b> says how much it counts. Here we set it to 0. What will the car do?</p>`,
    guesses: ['It takes the wide lane, into the dead end', 'It gets past, and then stays on the left', 'It gets past, and goes back to the middle'], right: 1,
    answer: () => '<p><b>It gets past, and stays there,</b> 4 m left of the reference line. A hit costs as much as ever. But without lane keep, staying on the left costs nothing, and sliding back does.</p>',
  },
  {
    title: 'Search: the cheapest path', graphic: { name: 'lattice' },
    text: `<p>A <b>path</b> is one node per layer and the joins between them. That makes 5 × 5 × 5 = 125 paths, and the planner needs the cheapest one ten times a second.</p>
      <p>Press <b>Next node</b> until you are in layer 2. The number at a node is the cost of the cheapest way to it. Five joins lead into every new node: the planner keeps the cheapest, and forgets the other four. Is that safe?</p>`,
    guesses: ['Yes: from this node on, the costs are the same for all five', 'No: one of the four may turn out cheaper later'], right: 0,
    answer: () => `<p><b>It is safe.</b> Whatever comes after this node adds the same cost to all five, so only the cheapest of them can be part of the cheapest path. Press <b>Finish the search</b>: 5 + 25 + 25 = 55 joins, and it has the best of all 125 paths. This is called <b>dynamic programming</b>.</p>
      <p>Now drag the dead end out of the way. Where does the cheapest path go?</p>`,
  },
  {
    title: 'Change the cost, change the path', show: ['top'], main: 'top', zoom: 0.5, run: { at: 30, fast: { speed: 3, until: 24 } }, byHand: true, code: ['def lane_keep_cost', { lines: 4 }], knobs: [],
    text: `<p>This is the lane keep cost of one meter: <var>l</var> squared, times its weight. It is 0 where <var>l</var> is 0, on the reference line, and grows to both sides.</p>
      <p>You want a car that keeps to the right half of the road. So the cost should be 0 where <var>l</var> is -2. Change one thing in the last line, and press <b>Run</b>.</p>
      <p><b>Goal: after 30 seconds, on the straight across the loop, the car drives about 2 m right of the reference line.</b></p>`,
    forMe: ['Type it for me', text => text.replace('WEIGHT_LANE_KEEP * l ** 2', 'WEIGHT_LANE_KEEP * (l + 2) ** 2')],
    goal: ({ hit, y }) => {
      if (hit) return [false, '<b>It hit something.</b> Is the rest of the line as it was?'];
      if (y < -1.2 && y > -3) return [true, '<b>It keeps to the right!</b> No line says "drive on the right". You changed the cost, and the search found the path that is cheapest now, also past the divider.'];
      if (y > 1.2) return [false, '<b>It keeps to the left.</b> For which <var>l</var> is <var>l</var> - 2 zero? And for which should it be?'];
      return [false, '<b>Still on the reference line.</b> Try <code>(l + 2)</code> in place of <var>l</var>, with the brackets.'];
    },
  },
];
