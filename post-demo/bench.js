// The engine of a step-by-step post on one bench with SteerPy: ?part=part-0 or ?part=part-4a, whose steps are in a file each.
//
// A step: title, text (HTML), and any of
//   chapter  the name of the chapter that this step begins
//   show, main, zoom, span, ghost   what SteerPy shows, see web/js/embed.js
//   run      {set, fast, stop, onHit}, and at: the simulated second at which its result shows. onHit: or when the car hits something
//   auto     the run starts by itself
//   code     [first line, last line] to show, by how they start; no last line: to the end; {lines: 4}: so many. file: which file
//   knobs    the numbers in it that the reader may drag
//   guesses, right, answer({end})   or draw: {on, seconds, top}: a guess drawn into a plot
//   goal(state) => [met, words]     what to say about a run
//   best(state, numbers) => [value, text]   of a run that met the goal, lower is better: the best one so far is kept and told
//   hint     offered after two runs that missed the goal
//   notes    on the plots and the map, with the answer; labels: names for things there, from the start. See web/js/pointers.js
//   byHand   the reader changes the code first; forMe: [label, code => code] does it for them
//   onError(), noError              what to say when the code has a mistake, or has none
//   graphic  {name, options}: a graphic in place of the car, from graphics/
//   <see part="target">the dashed line</see> in a text lights that part up in SteerPy; <see code="STEER"> a line of the code
const $ = id => document.getElementById(id);
const PART = /^part-\w+$/.exec(new URLSearchParams(location.search).get('part') ?? '')?.[0] ?? 'part-0';
const { title: TITLE, short: SHORT, lesson: LESSON, file: MAIN_FILE, knobs: KNOBS, steps: STEPS, next: NEXT } = await import(`./${PART}.js`);
const PLACE = `post.${PART}`;                           // where the reader was, for the next visit
const PIXELS_PER_STEP = 5;

document.title = `Demo: ${TITLE}`;
$('title').textContent = SHORT;
$('title').title = TITLE;
$('car').src = `../?lesson=${LESSON}&embed&look=bench`;

const button = (className, textContent, onclick) => Object.assign(document.createElement('button'), { type: 'button', className, textContent, onclick });
const step = () => STEPS[current];

/** [{name, first, count}] */
const CHAPTERS = [];
STEPS.forEach(({ chapter }, i) => {
  if (chapter || !i) CHAPTERS.push({ name: chapter ?? TITLE, first: i, count: 0 });
  CHAPTERS.at(-1).count++;
});
const chapterOf = i => CHAPTERS.findLast(({ first }) => first <= i);
const file = () => step().file ?? MAIN_FILE;

// ---- SteerPy

const car = $('car').contentWindow;
const send = message => car.postMessage({ to: 'steerpy', ...message }, location.origin);
const notes = list => send({ action: 'note', notes: [...(step().labels ?? []), ...list] });
let ready = false, number = 0, run = null;
let lesson = null, files = {};       // every file, as the lesson has it and as it is now

addEventListener('message', ({ source, data }) => {
  if (source !== car || data?.from !== 'steerpy') return;
  if (data.event === 'code') { lesson ??= data.files; files = { ...data.files }; showCode(files[file()]); }
  if (data.event === 'ready') { ready = true; $('poster').classList.add('gone'); $('run').disabled = false; if (!step().graphic) enter(); }     // a graphic goes on: the reader may be in the middle of it
  if (data.event === 'sketch') { sketched = data.points; $('step').querySelector('.hint')?.replaceChildren('Now watch the car.'); drive(true); }
  if (data.run !== number) return;
  if (data.event === 'time' && run) arrived(data);
  if (data.event === 'error') failed(data);
});

/** The code on the page, or with fresh the lesson's code with this step's change. */
function drive(fresh = false) {
  ({ run } = step());
  notes([]);
  showMistake(null);
  if (step().goal) $('told').replaceChildren();
  $('run').classList.remove('now');
  $('run').textContent = '↻ Run';
  send({ action: 'run', run: ++number, fast: run.fast, ...(fresh ? { set: run.set } : { files: { ...files, [file()]: code.getValue() } }) });
}

function arrived(state) {
  if (state.time < run.at && !(run.onHit && state.hit)) return;
  if (run.stop) send({ action: 'pause' });
  run = null;
  if (step().goal) judge(state);
  else if (step().noError && !answered) tell(false, step().noError);
  else if (step().answer) reveal(step().answer);
}

function failed({ message, file: where, line, problem }) {
  run = null;
  showMistake({ line: where === file() && line, text: problem ? `Line ${line}: ${problem}` : message });
  if (step().onError) reveal(step().onError);
}

// ---- the code

const code = window.CodeMirror($('editor'), {
  mode: 'python', lineNumbers: true, indentUnit: 4, viewportMargin: Infinity,
  extraKeys: {
    'Ctrl-Enter': () => drive(), 'Cmd-Enter': () => drive(),
    // on a line with a number to set, Enter means: go
    Enter: editor => (onKnobLine(editor.getCursor().line) ? drive() : editor.execCommand('newlineAndIndent')),
    Tab: editor => editor.execCommand('insertSoftTab'), Esc: editor => editor.getInputField().blur(),
  },
});
code.getInputField().setAttribute('aria-label', 'The code');
let bad = null, whole = false, decorating = false;

const lineOf = start => code.getValue().split('\n').findIndex(line => line.startsWith(start));
const knobs = () => (step().knobs ?? []).map(name => [name, lineOf(`${name} =`)]).filter(([, line]) => line >= 0);
const onKnobLine = line => knobs().some(([, each]) => each === line);
/** Where the number of a line "NAME = 0.5  # comment" is: {from, to, value}, or null. */
function numberOn(line) {
  const [, before, value] = /^(\w+ *= *)([^#\s]*)/.exec(code.getLine(line)) ?? [];
  return value ? { from: { line, ch: before.length }, to: { line, ch: before.length + value.length }, value: Number(value) } : null;
}
function setNumber(name, value) {
  const at = numberOn(lineOf(`${name} =`));
  const { min, max } = KNOBS[name];
  if (at) code.replaceRange(String(Number(Math.max(min, Math.min(max, value)).toFixed(3))), at.from, at.to, 'knob');
}

function showCode(text) {
  if (code.getValue() !== text) code.setValue(text);
  focusCode();
}

/** Fold everything but this step's lines. A click on a fold opens it. */
function focusCode() {
  for (const mark of code.getAllMarks()) mark.clear();
  $('all').textContent = whole ? 'Only this step' : 'Show all';
  if (!whole && step().code) {
    const [from, to] = step().code, last = code.lastLine();
    const first = Math.max(0, lineOf(from));
    let end = to?.lines ? first + to.lines - 1 : to ? lineOf(to) : last;
    if (!to) while (end > first && !code.getLine(end).trim()) end--;          // without the empty lines at the end
    fold(0, first - 1);
    fold(end + 1, last);
  }
  decorate();
  code.refresh();
}

function fold(from, to) {
  if (to < from) return;
  const opener = button('fold', `⋯ ${to - from + 1} more line${to > from ? 's' : ''}`, () => { mark.clear(); code.refresh(); });
  const mark = code.markText({ line: from, ch: 0 }, { line: to, ch: code.getLine(to).length }, { replacedWith: opener, selectable: false, inclusiveLeft: true, inclusiveRight: true });
}

/** The numbers to turn stand out, and a changed one says what it was. On a phone they are fields of their own. */
function decorate() {
  if (decorating || lesson === null) return;
  decorating = true;
  for (const mark of code.getAllMarks()) if (mark.className === 'knob' || mark.type === 'bookmark') mark.clear();
  for (const [name, line] of knobs()) {
    const at = numberOn(line);
    if (!at) continue;
    code.markText(at.from, at.to, { className: 'knob', inclusiveLeft: true, inclusiveRight: true, attributes: { title: 'Drag it, or click and type' } });
    const was = Number(new RegExp(`^${name} *= *([^#\\s]*)`, 'm').exec(lesson[file()])?.[1]);
    if (was !== at.value) code.setBookmark({ line, ch: code.getLine(line).length }, { widget: Object.assign(document.createElement('span'), { className: 'was', textContent: `was ${was}` }), insertLeft: true });
    const field = document.querySelector(`#numbers input[name=${name}]`);
    if (field && document.activeElement !== field) field.value = at.value;
  }
  decorating = false;
}

function showNumbers() {
  $('numbers').replaceChildren(...(step().knobs ?? []).map(name => {
    const field = Object.assign(document.createElement('input'), { name, id: `number-${name}`, type: 'number', step: 'any', min: KNOBS[name].min, max: KNOBS[name].max, onchange: () => { setNumber(name, Number(field.value)); drive(); } });
    const nudge = (text, sign) => button('nudge', text, () => { setNumber(name, numberOn(lineOf(`${name} =`)).value + sign * KNOBS[name].step); field.value = numberOn(lineOf(`${name} =`)).value; });
    // the label is for the field alone: around the buttons, a tap on the name would press the −
    const label = Object.assign(document.createElement('label'), { textContent: name, htmlFor: field.id });
    const stepper = Object.assign(document.createElement('span'), { className: 'stepper' });
    stepper.append(nudge('−', -1), field, nudge('+', 1));
    const number = Object.assign(document.createElement('div'), { className: 'number' });
    number.append(label, stepper);
    return number;
  }));
}

code.on('change', (_, { origin }) => {
  decorate();
  if (origin === 'setValue') return;
  showMistake(null);
  $('reset').hidden = false;
  if (ready) $('run').classList.add('now');
});

// a number: drag it left and right and let go, or click it and type
code.on('mousedown', (_, event) => {
  if (!event.target.closest?.('.knob')) return;
  const { line } = code.coordsChar({ left: event.clientX, top: event.clientY });
  const at = numberOn(line), name = /^\w+/.exec(code.getLine(line))?.[0];
  if (!at || !step().knobs?.includes(name)) return;
  event.preventDefault();
  let moved = 0;
  const move = ({ clientX }) => {
    const steps = Math.round((clientX - event.clientX) / PIXELS_PER_STEP);
    if (steps === moved) return;
    moved = steps;
    document.body.classList.add('dragging');
    setNumber(name, at.value + steps * KNOBS[name].step);
  };
  const up = () => {
    removeEventListener('mousemove', move);
    removeEventListener('mouseup', up);
    document.body.classList.remove('dragging');
    if (moved) return drive();
    code.focus();
    code.setSelection(at.from, at.to);
  };
  addEventListener('mousemove', move);
  addEventListener('mouseup', up);
});

function showMistake(mistake) {
  if (bad !== null) code.removeLineClass(bad, 'background', 'line-bad');
  bad = mistake?.line ? code.addLineClass(mistake.line - 1, 'background', 'line-bad') : null;
  $('mistake').hidden = !mistake;
  $('mistake').textContent = mistake?.text ?? '';
}

/** The code box is there when a step is about code, and one click away on the others. */
function showBox(open) {
  $('code').hidden = !open;
  $('open').hidden = open || Boolean(step().graphic);
  $('file').textContent = file();
  if (open && lesson) showCode(files[file()]);
}

// ---- one step

let current = 0, guess = null, sketched = null, answered = false;

/** again: the same step once more. What the reader did in its graphic stays. */
function enter(again = false) {
  guess = sketched = run = null;
  answered = false;
  whole = false;
  number++;
  localStorage.setItem(PLACE, current);
  const { first, count } = chapterOf(current);
  $('chapter').value = first;
  $('count').textContent = `${current - first + 1} of ${count}`;
  $('dots').replaceChildren(...STEPS.slice(first, first + count).map((each, at) => {
    const i = first + at;
    const dot = Object.assign(button(i < current ? 'done' : '', '', () => go(i)), { title: each.title });
    dot.setAttribute('aria-label', `Step ${at + 1}: ${each.title}`);
    if (i === current) dot.setAttribute('aria-current', 'step');
    return dot;
  }));
  $('back').disabled = current === 0;
  const end = current === STEPS.length - 1;
  $('next').disabled = end && !NEXT;
  $('next').textContent = end ? (NEXT ? `${NEXT.short} →` : 'The end') : current + 1 === first + count ? 'Next chapter →' : 'Next →';
  const { title, text, guesses, draw, byHand, forMe, auto } = step();
  $('step').innerHTML = `<h1 tabindex="-1">${title}</h1>${text}<div class="guesses" role="group" aria-label="Your guess"></div><p class="hint"></p><div id="told" role="status"></div>`;
  $('step').scrollTop = 0;
  wire($('step'));
  $('step').querySelector('.guesses').append(...(guesses ?? []).map((each, i) => Object.assign(button('', '', () => choose(i)), { innerHTML: each })));
  const hint = $('step').querySelector('.hint');
  if (draw) hint.append('Draw your line into the plot, from left to right. ', button('link', 'Just show me', () => drive(true)));
  else if (guesses) hint.append(step().graphic ? 'Try it first, then pick one.' : byHand ? 'Guess, then do it below.' : 'Pick a guess, and the car shows you.');
  if (!ready && !step().graphic) hint.replaceChildren(guesses || draw ? 'The car is on its way.' : '');
  $('forMe').hidden = !forMe;
  $('reset').hidden = true;
  $('forMe').textContent = forMe?.[0] ?? '';
  showNumbers();
  $('run').textContent = '▶ Run';
  $('run').classList.remove('now');
  showMistake(null);
  showBox(Boolean(step().code));
  if (!again) showGraphic(step().graphic);
  if (!ready) return;
  notes([]);
  send({ action: 'light', parts: [] });
  send({ action: 'show', parts: step().show ?? [], main: step().main, zoom: step().zoom, span: step().span, ghost: step().ghost });
  if (step().graphic) send({ action: 'pause' });
  else if (auto) drive(true);
  else {
    // the car stands at the start, with this step's number already in the code
    send({ action: 'run', run: ++number, set: step().run.set });
    send({ action: 'pause' });
  }
  send({ action: 'forget' });
  send({ action: 'sketch', ...draw });
}

/** A graphic stands in the place of the car, for ideas that happen in the planner's head. */
async function showGraphic(graphic) {
  $('graphic').hidden = !graphic;
  $('graphic').replaceChildren();
  if (!graphic) return;
  const host = document.createElement('div');
  $('graphic').append(host);
  const { default: make } = await import(`./graphics/${graphic.name}.js`);
  make(host, graphic.options ?? {});
}

/** Words that point at the car, the plots or the code. */
function wire(part) {
  for (const word of part.querySelectorAll('see')) {
    const pointer = button('see', '', null);
    pointer.innerHTML = word.innerHTML;
    const name = word.getAttribute('code');
    const light = on => {
      if (!name) return send({ action: 'light', parts: on ? word.getAttribute('part').split(' ') : [] });
      const line = lineOf(`${name} =`);
      if (line >= 0) code[on ? 'addLineClass' : 'removeLineClass'](line, 'background', 'line-lit');
    };
    pointer.onpointerenter = pointer.onfocus = () => light(true);
    pointer.onpointerleave = pointer.onblur = () => light(false);
    word.replaceWith(pointer);
  }
}

function choose(i) {
  if (answered || (!ready && !step().graphic)) return;
  guess = i;
  [...$('step').querySelectorAll('.guesses button')].forEach((each, at) => each.setAttribute('aria-pressed', at === i));
  if (step().graphic) reveal(step().answer);
  else if (!step().byHand && !run) drive(true);
}

function reveal(answer) {
  if (answered) return;
  answered = true;
  notes(step().notes ?? []);
  [...$('step').querySelectorAll('.guesses button')].forEach((each, i) => {
    const mark = `${i === guess ? 'your guess' : ''} ${i === step().right ? '✓' : ''}`.trim();
    each.disabled = true;
    each.classList.toggle('right', i === step().right);
    each.hidden = !mark;             // the others have done their job
    if (mark) each.insertAdjacentHTML('beforeend', `<small>${mark}</small>`);
  });
  $('step').querySelector('.guesses').append(button('again', step().draw ? '↺ Draw again' : '↺ Guess again', () => enter(true)));
  $('step').querySelector('.hint').remove();
  $('told').innerHTML = `<div class="answer">${answer({ end: sketched ? sketched.at(-1)[1] : null })}</div>`;
  wire($('told'));
  $('told').scrollIntoView({ block: 'nearest' });
}

/** What a run says about the step's goal: met or not, the best one so far, and a way out for who is stuck. */
const kept = {};                   // step -> { best, misses }
function judge(state) {
  const [met, words] = step().goal(state), mine = kept[current] ??= { best: null, misses: 0 };
  tell(met, words);
  if (!met) {
    mine.misses++;
    if (mine.misses >= 2 && step().hint) {
      const more = button('link more', 'Give me a hint', () => more.replaceWith(Object.assign(document.createElement('p'), { className: 'more', innerHTML: step().hint })));
      $('told').firstChild.append(more);
    }
  } else if (step().best) {
    const numbers = Object.fromEntries(knobs().map(([name, line]) => [name, numberOn(line)?.value]));
    const [value, text] = step().best(state, numbers), first = mine.best === null, better = !first && value < mine.best.value;
    if (first || better) mine.best = { value, text };
    $('told').firstChild.append(Object.assign(document.createElement('p'), { className: 'best', textContent: `${better ? 'New best' : 'Your best so far'}: ${mine.best.text}` }));
  }
  $('told').scrollIntoView({ block: 'nearest' });
}

function tell(good, words) {
  $('told').innerHTML = `<div class="answer${good ? ' good' : ''}"><p>${words}</p></div>`;
  $('told').scrollIntoView({ block: 'nearest' });
}

$('run').onclick = () => drive();
$('all').onclick = () => { whole = !whole; focusCode(); };
$('open').onclick = () => { whole = true; showBox(true); };
$('forMe').onclick = () => { showCode(step().forMe[1](code.getValue())); $('reset').hidden = false; drive(); };
$('full').onclick = () => {
  send({ action: 'hand over', files: { ...files, [file()]: code.getValue() }, back: location.href });
  $('full').href = `../?lesson=${LESSON}`;
};

function go(next) {
  history.pushState(null, '', `${location.search}#${next + 1}`);
  $('welcome').hidden = true;
  current = next;
  enter();
  $('step').querySelector('h1').focus({ preventScroll: true });
}
$('back').onclick = () => go(current - 1);
$('next').onclick = () => {
  if (current + 1 < STEPS.length) go(current + 1);
  else location.href = NEXT.href;
};
$('chapter').replaceChildren(...CHAPTERS.map(({ name, first }, i) => new Option(`${i + 1}. ${name}`, first)));
$('chapter').onchange = () => go(Number($('chapter').value));
$('reset').onclick = () => enter();
const fromAddress = () => Math.min(STEPS.length, Math.max(1, Number(location.hash.slice(1)) || 1)) - 1;
addEventListener('popstate', () => { current = fromAddress(); enter(); });

// a second visit: offer the way back, and leave the choice to the reader
const last = Number(localStorage.getItem(PLACE)) || 0;
if (last > 0 && last < STEPS.length && !location.hash) {
  $('welcome').hidden = false;
  $('welcome').append(`Welcome back. You were at "${STEPS[last].title}". `, button('link', 'Go on there', () => go(last)));
}
current = fromAddress();
enter();
