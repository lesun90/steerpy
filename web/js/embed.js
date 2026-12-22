// SteerPy inside another page (?lesson=part-1&embed): a post's steps change values and start runs with messages.
//
// The page sends {to: 'steerpy', action, ...}:
//   run        the lesson from the start, changed in these ways, each of them optional:
//                run: 3                       the page's number for this run, which comes back with its events
//                lesson: 'part-1'             another lesson's code
//                set: {KI_SPEED: 0}           its constants: numbers, true, false, plain words, or lists of these
//                edit: 'missing bracket'      one of the edits in the lesson's manifest.json, or a list of them
//                model: 'drift'               the car model
//                terrain: 'bumpy'
//                keepRoad: true               the road as the reader left it in the path editor
//                keys: true                   the reader drives, with the arrow keys
//                fast: {speed: 4, until: 30}  fast forward, up to this time if there is one
//                stop: 20                    pause at this time, and tell it: the last 'time' of the run is what stands on the screen
//                hold: true                   the car waits at the start, at 0 s
//                files: {'controller.py': '...'}   code that the reader typed on the page, in place of the first four.
//                                             Only a page of the same site may send code
//   pause
//   step       one step of the simulation, 1/100 s, and then pause. A 'time' tells when it is done
//   show       parts: ['top', 'speed', 'steer', 'log', 'ST']: what to show beside the 3D view; a panel by its name.
//              zoom: of the top view, or 'road' for the whole road. main: the part that this step is about, bigger than the others (?look=bench)
//              lidar: its beams in the top view. ghost: the run before drives along, see-through. span: seconds that the plots show, when not 20
//              lines: of the log, when not only the latest
//   forget     the run before: the next one has nothing to be compared with
//   sketch     on: 'speedPlot', seconds, top: the reader draws a guess into this plot, which shows up to this value.
//              Without on, the guess goes away
//   edit road  opens the path editor
//   light      parts: ['target']: lights them up, see pointers.js
//   note       notes: [...]: puts these on the plots and the map, see pointers.js
//   hand over  files, back: the full SteerPy, opened next with ?lesson=, starts with this code and links back to this address
// SteerPy sends {from: 'steerpy', event, ...}:
//   ready
//   time       run, time, speed, max (off the middle), hit, x, y: about ten times a second
//   sketch     points: [[time, value], ...], when the reader has drawn a guess
//   error      run, message, and for a mistake in the code its file, line and problem
//   code       files: the lesson's files as they are for this run, to show them on the page
import { $ } from './dom.js';
import * as editor from './editor.js';
import { setConstant, toPython } from './constant.js';
import { restore, workspace } from './workspace.js';
import { LESSON_FILES, loadLesson } from './lesson.js';
import { pointers } from './pointers.js';
import { handOver } from './handover.js';
import { Floating } from './floating.js';

const TELL_EVERY_MS = 100;
const WORLD = 'world_config.py';

export const isEmbedded = () => new URLSearchParams(location.search).has('embed') && window.parent !== window;

export class Embed {
  constructor({ player, actions, track, topView }) {
    Object.assign(this, { player, actions, track, topView });
    this.run = null;             // the page's number for the run that the car is on
    this.fastUntil = null;       // simulated time at which the fast forward ends
    this.stopAt = null;          // and at which the car pauses
    this.oneStep = false;        // the page asked for a single step, and it is not told yet
    this.logLines = 1;
    this._told = 0;
    this._last = Promise.resolve();
    $('app').dataset.embed = '';
    $('app').dataset.look = new URLSearchParams(location.search).get('look') ?? '';
    $('app').dataset.show = 'speed';
    if ($('app').dataset.look === 'bench') this.floating = new Floating();
    else $('app').append(document.querySelector('.top-view'));       // out of the column of plots, to stand beside the 3D view
    this._addLog();
    player.paused = true;        // the car waits for the page's first run
    window.addEventListener('message', event => this._receive(event));
  }

  ready() {
    this._tellCode();
    this._tell({ event: 'ready' });
  }

  _tellCode() { this._tell({ event: 'code', files: Object.fromEntries(LESSON_FILES.map(name => [name, editor.getCode(name)])) }); }

  /** The reader's code has a mistake, now or while it drives. */
  failed({ file, line, message: problem }) {
    const place = [file, line && `line ${line}`].filter(Boolean).join(', ');
    this._tell({ event: 'error', run: this.run ?? this._starting, message: place ? `${place}: ${problem}` : problem, file, line, problem });
  }

  /** Call once per frame. */
  draw(now) {
    const { player } = this;
    if (this.fastUntil !== null && player.state.time >= this.fastUntil) this._setFast(null);
    if (this.run === null) return;
    if (this.stopAt !== null && player.state.time >= this.stopAt) {
      if (!player.paused) player.setPaused(true);
      if (!player.still) return;
      this.stopAt = null;
    } else if (this.oneStep) {
      if (!player.still) return;
      this.oneStep = false;
    } else if (player.paused || now - this._told < TELL_EVERY_MS) return;
    this._told = now;
    const { time, speed, off_middle_max: max, last_contact: contact, x, y } = player.state;
    this._tell({ event: 'time', run: this.run, time, speed, max, hit: contact !== null, x, y });
  }

  _receive({ source, origin, data }) {
    if (source !== window.parent || data?.to !== 'steerpy' || !this.actions.ready) return;
    if (data.action === 'pause') this._queue(() => this.player.setPaused(true));
    if (data.action === 'step') {
      this._queue(() => {
        this.player.stepOnce();
        this.oneStep = true;
      });
    }
    if (data.action === 'run') this._queue(() => this._start(data, isSameSite(origin)), data.run);
    if (data.action === 'edit road') this._queue(() => this.track.startEditing());
    if (data.action === 'show') {
      $('app').dataset.show = data.parts.join(' ');
      this.topView.wholeRoad = data.zoom === 'road';
      this.topView.zoom = this.topView.wholeRoad ? 1 : data.zoom ?? 1;
      this.player.ghost = Boolean(data.ghost);
      this.player.setLidar(Boolean(data.lidar));
      this.floating?.setMain(data.main);
      pointers.span = data.span ?? null;
      this.logLines = data.lines ?? 1;
    }
    if (data.action === 'forget') this._queue(() => this.player.forgetBefore());
    if (data.action === 'sketch') this._sketch(data);
    if (data.action === 'light') {
      pointers.lit = new Set(data.parts);
      this.floating?.point(data.parts);
    }
    if (data.action === 'note') pointers.notes = data.notes;
    if (data.action === 'hand over' && isSameSite(origin) && new URL(data.back).origin === origin) {
      this._useFiles(data.files);
      handOver(workspace.lesson.id, data.back);
    }
  }

  _sketch({ on, seconds, top }) {
    for (const id of ['speedPlot', 'steerPlot']) $(id).style.touchAction = id === on ? 'none' : '';     // a finger draws, too
    if (!on) {
      pointers.sketch = null;
      return;
    }
    const sketch = { on, seconds, top, open: true, points: [] };
    sketch.done = () => {
      sketch.open = false;
      this._tell({ event: 'sketch', points: sketch.points });
    };
    pointers.sketch = sketch;
  }

  /** One message after the other: a pause must not overtake the run before it. */
  _queue(job, run) {
    this._last = this._last.then(job).catch(error => this._tell({ event: 'error', run, message: error.message }));
  }

  async _start({ run, lesson, set, edit, model, terrain, keepRoad, keys, fast, stop, hold, files }, trusted) {
    this.run = null;             // times and lines of the run before do not belong to this one
    $('log').replaceChildren();
    this.oneStep = false;
    this.track.bigView.close(Boolean(keepRoad));     // running is as good as Done
    await this.track.finished;
    if (files && !trusted) throw new Error('Only a page of the same site may send code.');
    if (files) this._useFiles(files);
    else await this._prepare({ lesson, set, edit, model, terrain, keepRoad });
    this._tellCode();
    await this._drive({ run, keys, fast, stop, hold });
  }

  _useFiles(files) {
    for (const name of LESSON_FILES) if (files[name] !== undefined) editor.setCode(name, files[name]);
  }

  /** The code of a run: the lesson's, with these changes. */
  async _prepare({ lesson, set, edit, model, terrain, keepRoad }) {
    const road = editor.getCode(WORLD);
    const from = lesson ? await loadLesson(lesson) : { ...workspace.lesson, files: {} };
    if (!from) throw new Error(`There is no lesson named ${lesson}.`);
    restore({
      ...workspace.original,
      files: { ...workspace.original.files, ...from.files, ...(keepRoad && { [WORLD]: road }) },
      model: model ?? from.model ?? workspace.original.model,
    });
    for (const name of [edit ?? []].flat()) applyEdit(from.edits?.[name], name);
    for (const [name, value] of Object.entries(set ?? {})) changeValue(name, value);
    if (terrain) editor.setCode(WORLD, await this.player.editWorld(editor.getCode(WORLD), { terrain }) ?? editor.getCode(WORLD));
  }

  async _drive({ run, keys, fast, stop, hold }) {
    this._setFast(null);
    this.stopAt = null;
    this._starting = run;
    if (hold) {                  // before the run: a pause after it could be some steps late
      if (this.player.manual) this.actions.setManual(false);
      this.player.setPaused(true);
    }
    const worked = await this.actions.run({ restart: true, takeOver: !hold });
    this.stopAt = stop ?? null;
    if (fast) this._setFast(fast);     // not before: the clock still showed the run before this one
    this.run = run;
    if (worked && keys) {
      this.actions.setManual(true);
      $('stage').focus();
    }
  }

  _setFast(fast) {
    this.fastUntil = fast?.until ?? null;
    this.player.setTimeScale(fast?.speed ?? 1);
  }

  /** The latest line, or lines, that the lesson's code or a crash wrote to the log. */
  _addLog() {
    const card = document.createElement('section');
    card.className = 'card embed-log';
    card.innerHTML = '<h2>LOG</h2><p></p>';
    $('app').append(card);
    this.lastLog = card.lastElementChild;
    new MutationObserver(() => {
      const lines = [...$('log').children].map(line => line.textContent).filter(line => !line.startsWith('planner pts='));
      this.lastLog.textContent = lines.slice(-this.logLines).join('\n');
    }).observe($('log'), { childList: true });
  }

  // any page may embed SteerPy, and nothing told here is private
  _tell(message) { window.parent.postMessage({ from: 'steerpy', ...message }, '*'); }
}

/** The blog and SteerPy are neighbors: work.withduong.com and steerpy.withduong.com, or two ports of this computer. */
function isSameSite(origin) {
  const site = host => host.split('.').slice(-2).join('.');
  return site(new URL(origin).hostname) === site(location.hostname);
}

/** Values only: a page that embeds SteerPy does not get to run code of its own. */
function changeValue(name, value) {
  if (!/^[A-Za-z]\w*$/.test(name)) throw new Error(`Not a constant: ${name}`);
  for (const file of LESSON_FILES) {
    const changed = setConstant(editor.getCode(file), name, toPython(value));
    if (!changed) continue;
    editor.setCode(file, changed.text);
    return;
  }
  throw new Error(`No file of this lesson sets ${name}.`);
}

/** edit: {file, find, replace} from a lesson's manifest.json. */
function applyEdit(edit, name) {
  if (!edit) throw new Error(`This lesson has no edit named ${name}.`);
  editor.setCode(edit.file, editor.getCode(edit.file).replace(edit.find, () => edit.replace));
}
