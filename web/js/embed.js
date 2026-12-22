// SteerPy inside another page (?lesson=part-1&embed): a post's steps change values and start runs with messages.
//
// The page sends {to: 'steerpy', action, ...}:
//   run        the lesson from the start, changed in these ways, each of them optional:
//                run: 3                       the page's number for this run, which comes back with its events
//                lesson: 'part-1'             another lesson's code
//                set: {KI_SPEED: 0}           its constants: numbers, true, false, plain words, or lists of these
//                edit: 'missing bracket'      one of the edits in the lesson's manifest.json
//                model: 'drift'               the car model
//                terrain: 'bumpy'
//                keepRoad: true               the road as the reader left it in the path editor
//                keys: true                   the reader drives, with the arrow keys
//                fast: {speed: 4, until: 30}  fast forward, up to this time if there is one
//   pause
//   show       parts: ['top', 'speed', 'steer', 'log', 'ST']: what to show beside the 3D view; a panel by its name.
//              zoom: of the top view
//   edit road  opens the path editor
// SteerPy sends {from: 'steerpy', event, ...}:
//   ready
//   time       run, time, speed, max (off the middle), hit, x, y: about ten times a second
//   error      run, message
import { $ } from './dom.js';
import * as editor from './editor.js';
import { setConstant, toPython } from './constant.js';
import { restore, workspace } from './workspace.js';
import { LESSON_FILES, loadLesson } from './lesson.js';

const TELL_EVERY_MS = 100;
const WORLD = 'world_config.py';

export const isEmbedded = () => new URLSearchParams(location.search).has('embed') && window.parent !== window;

export class Embed {
  constructor({ player, actions, track, topView }) {
    Object.assign(this, { player, actions, track, topView });
    this.run = null;             // the page's number for the run that the car is on
    this.fastUntil = null;       // simulated time at which the fast forward ends
    this._told = 0;
    this._last = Promise.resolve();
    $('app').dataset.embed = '';
    $('app').dataset.show = 'speed';
    $('app').append(document.querySelector('.top-view'));       // out of the column of plots, to stand beside the 3D view
    this._addLog();
    player.paused = true;        // the car waits for the page's first run
    window.addEventListener('message', event => this._receive(event));
  }

  ready() { this._tell({ event: 'ready' }); }

  /** Call once per frame. */
  draw(now) {
    const { player } = this;
    if (this.fastUntil !== null && player.state.time >= this.fastUntil) this._setFast(null);
    if (this.run === null || player.paused || now - this._told < TELL_EVERY_MS) return;
    this._told = now;
    const { time, speed, off_middle_max: max, last_contact: contact, x, y } = player.state;
    this._tell({ event: 'time', run: this.run, time, speed, max, hit: contact !== null, x, y });
  }

  _receive({ source, data }) {
    if (source !== window.parent || data?.to !== 'steerpy' || !this.actions.ready) return;
    if (data.action === 'pause') this._queue(() => this.player.setPaused(true));
    if (data.action === 'run') this._queue(() => this._start(data), data.run);
    if (data.action === 'edit road') this._queue(() => this.track.startEditing());
    if (data.action === 'show') {
      $('app').dataset.show = data.parts.join(' ');
      this.topView.zoom = data.zoom ?? 1;
    }
  }

  /** One message after the other: a pause must not overtake the run before it. */
  _queue(job, run) {
    this._last = this._last.then(job).catch(error => this._tell({ event: 'error', run, message: error.message }));
  }

  async _start({ run, lesson, set, edit, model, terrain, keepRoad, keys, fast }) {
    this.run = null;             // times and lines of the run before do not belong to this one
    this.lastLog.textContent = '';
    this.track.bigView.close(Boolean(keepRoad));     // running is as good as Done
    await this.track.finished;
    const road = editor.getCode(WORLD);
    const from = lesson ? await loadLesson(lesson) : { ...workspace.lesson, files: {} };
    if (!from) throw new Error(`There is no lesson named ${lesson}.`);
    restore({
      ...workspace.original,
      files: { ...workspace.original.files, ...from.files, ...(keepRoad && { [WORLD]: road }) },
      model: model ?? from.model ?? workspace.original.model,
    });
    if (edit) applyEdit(from.edits?.[edit], edit);
    for (const [name, value] of Object.entries(set ?? {})) changeValue(name, value);
    if (terrain) editor.setCode(WORLD, await this.player.editWorld(editor.getCode(WORLD), { terrain }) ?? editor.getCode(WORLD));

    this._setFast(null);
    const worked = await this.actions.run({ restart: true });
    if (fast) this._setFast(fast);     // not before: the clock still showed the run before this one
    this.run = run;
    if (!worked) {
      this._tell({ event: 'error', run, message: `${$('errorPlace').textContent}: ${$('errorMessage').textContent}` });
    } else if (keys) {
      this.actions.setManual(true);
      $('stage').focus();
    }
  }

  _setFast(fast) {
    this.fastUntil = fast?.until ?? null;
    this.player.setTimeScale(fast?.speed ?? 1);
  }

  /** The latest line that the lesson's code or a crash wrote to the log. */
  _addLog() {
    const card = document.createElement('section');
    card.className = 'card embed-log';
    card.innerHTML = '<h2>LOG</h2><p></p>';
    $('app').append(card);
    this.lastLog = card.lastElementChild;
    new MutationObserver(() => {
      const line = $('log').lastElementChild?.textContent ?? '';
      if (!line.startsWith('planner pts=')) this.lastLog.textContent = line;
    }).observe($('log'), { childList: true });
  }

  // any page may embed SteerPy, and nothing told here is private
  _tell(message) { window.parent.postMessage({ from: 'steerpy', ...message }, '*'); }
}

/** Values only: a page that embeds SteerPy does not get to run code of its own. */
function changeValue(name, value) {
  if (!/^[A-Za-z]\w*$/.test(name)) throw new Error(`Not a constant: ${name}`);
  for (const file of LESSON_FILES) {
    const changed = setConstant(editor.getCode(file), name, toPython(value));
    if (changed) return editor.setCode(file, changed.text);
  }
  throw new Error(`No file of this lesson sets ${name}.`);
}

/** edit: {file, find, replace} from a lesson's manifest.json. */
function applyEdit(edit, name) {
  if (!edit) throw new Error(`This lesson has no edit named ${name}.`);
  editor.setCode(edit.file, editor.getCode(edit.file).replace(edit.find, () => edit.replace));
}
