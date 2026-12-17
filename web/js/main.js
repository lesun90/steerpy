// Start-up, and what the buttons and keys do.
import { $, clamp } from './dom.js';
import { initConsole, log } from './console.js';
import { loadPythonFiles } from './python-files.js';
import { READER_FILES, CAR_MODELS, readerFile } from './reader-files.js';
import * as storage from './storage.js';
import * as editor from './editor.js';
import { Player } from './player.js';
import { TIME_LIMIT_MS } from './sim-client.js';
import { initView, view } from './view.js';
import { drawScene } from './render.js';
import { initHud, updateHud } from './hud.js';
import { initSettings, showSettings, carConfigSource } from './settings.js';
import { requestedLesson, loadLesson, showLesson, showMissingLesson, showLessonState } from './lesson.js';
import { exportFile, importFile } from './transfer.js';

const player = new Player({ change: showPlayer, error: showError, stopped: showStopped });
const models = {};               // source of every car model, edited one at a time
let defaults = {};               // the code that Reset brings back
let lesson = null;               // null in the sandbox
let selectedModel = 'kinematic';
let ready = false;               // the editors hold the reader's code
const keys = { ArrowUp: 0, ArrowDown: 0, ArrowLeft: 0, ArrowRight: 0 };

// ---- running code

function readEditors() {
  const files = editor.allCode();
  models[selectedModel] = files['car_models.py'];
  return files;
}

/** Apply a file and whatever belongs with it. Returns true when it worked. */
async function run(file = editor.activeFile()) {
  editor.clearErrors();
  if (lesson) save();
  if (!await player.apply(file.kind, readEditors(), selectedModel)) return false;
  if (file.kind === 'code') {
    // Run means "let my code drive now"
    if (player.manual) setManual(false);
    if (player.paused) player.setPaused(false);
  }
  log('ok', `✓ ${file.kind === 'code' ? 'planner.py + controller.py + simulate_one_step.py' : file.name} applied`);
  return true;
}

async function restart() {
  const button = $('btnRestartScenario');
  button.disabled = true;
  editor.clearErrors();
  if (await player.apply('everything', readEditors(), selectedModel)) log('ok', '✓ Restarted');
  button.disabled = false;
}

/** The files and car models that differ from what Reset brings back. */
function changedCode() {
  const changed = (now, original) => Object.fromEntries(Object.entries(now).filter(([name, text]) => text !== original[name]));
  const { 'car_models.py': _, ...files } = readEditors();
  return { files: changed(files, defaults.files), models: changed(models, defaults.models) };
}

function save() {
  try {
    // an unchanged file is not saved in a lesson, so it follows later corrections to the post
    if (lesson) storage.save(changedCode(), lesson.id);
    else storage.save({ files: readEditors(), models }, null);
  } catch (error) {
    log('err', 'Save failed: ' + error.message);
  }
}

async function reset(file) {
  if (file.kind === 'car_config') editor.setCode(file.name, carConfigSource(player.limits));
  else if (file.kind === 'model') editor.setCode(file.name, defaults.models[selectedModel]);
  else editor.setCode(file.name, defaults.files[file.name]);
  if (await run(file)) log('info', file.name + (file.kind === 'car_config' ? ' filled in from the settings' : ' reset to the default'));
}

function showCode({ files, models: sources }) {
  Object.assign(models, sources);
  for (const [name, text] of Object.entries(files)) editor.setCode(name, text);
  editor.setCode('car_models.py', models[selectedModel]);
}

async function resetLesson() {
  storage.clear(lesson.id);
  editor.clearErrors();
  if (player.manual) setManual(false);
  selectedModel = lesson.model;
  showModel();
  showCode(defaults);
  if (await player.startFresh(readEditors(), selectedModel)) log('ok', '✓ Back to the code from the post');
}

function openFile(file) {
  importFile(async (text, fileName) => {
    editor.setCode(file.name, text);
    save();
    log('ok', `Imported ${fileName} into ${file.name}`);
    await run(file);
  });
}

function selectModel(name) {
  if (!ready) return;
  readEditors();
  selectedModel = name;
  editor.setCode('car_models.py', models[name]);
  showModel();
  return run(readerFile('car_models.py'));
}

async function generateWorld() {
  const inputs = [...document.querySelectorAll('#worldRandomWrap input')];
  for (const input of inputs) input.value = clamp(Number(input.value) || 0, Number(input.min), Number(input.max));
  // randObsSizeMin -> obsSizeMin
  const settings = Object.fromEntries(inputs.map(({ id, value }) => [id[4].toLowerCase() + id.slice(5), Number(value)]));
  const reply = await player.randomWorld(settings);
  if (!reply) return;
  editor.setCode('world_config.py', reply.source);
  if (await run(readerFile('world_config.py'))) log('info', 'Random world: ' + reply.summary);
}

// ---- driving

function setManual(on) {
  for (const code of Object.keys(keys)) keys[code] = 0;
  player.manual = on ? [0, 0] : null;
  $('btnControlMode').innerHTML = on ? '🕹 <span>Mode: Manual</span>' : '🤖 <span>Mode: Auto</span>';
  $('btnControlMode').title = on ? 'Switch to auto mode' : 'Switch to manual mode';
  log('info', on ? 'Manual mode: the arrow keys drive the car' : 'Auto mode: your Python code drives the car');
}

function pressKey(code, down) {
  if (!player.manual || !(code in keys)) return false;
  keys[code] = Number(down);
  player.manual = [keys.ArrowUp - keys.ArrowDown, keys.ArrowRight - keys.ArrowLeft];
  return true;
}

function togglePause() {
  // after Python was stopped there is nothing to resume: start again with the code as it is now
  if (player.paused && !player.started && ready) run();
  else player.setPaused(!player.paused);
}

// ---- showing things

function showPlayer() {
  const { paused } = player;
  $('btnPause').textContent = paused ? '▶ Resume' : '⏸ Pause';
  $('btnPauseFloat').innerHTML = paused ? '▶ <span>Resume</span>' : '⏸ <span>Pause</span>';
  for (const id of ['btnPause', 'btnPauseFloat']) $(id).setAttribute('aria-pressed', paused);
  showSettings(player);
}

function showError(error) {
  editor.showError(error);
  log('err', `${error.file ?? 'Error'}${error.line ? ', line ' + error.line : ''}: ${error.message}`);
}

function showStopped(reason) {
  showError({
    message: reason === 'timeout'
      ? `Your code ran for ${TIME_LIMIT_MS / 1000} seconds without finishing, so it was stopped. `
        + 'Look for a loop that never ends, then press Run.'
      : `Python stopped: ${reason}. Reload the page.`,
  });
}

function codeChanged() {
  if (!lesson || !ready) return;
  const { files, models: changedModels } = changedCode();
  showLessonState(Object.keys(files).length + Object.keys(changedModels).length > 0);
}

function showModel() {
  for (const chip of $('modelChipsRow').children) chip.classList.toggle('active', chip.textContent === selectedModel);
  $('modelDesc').textContent = selectedModel === 'custom'
    ? 'Write your own step(state, dt) physics here (meters). Size and limits come from car_config.py.'
    : `The ${selectedModel} model (meters). Limits come from car_config.py. Edit it and press “Apply Model” to use your version.`;
}

function showWorldTab(tab) {
  document.querySelectorAll('[data-worldtab]').forEach(chip => chip.classList.toggle('active', chip.dataset.worldtab === tab));
  $('worldEditorWrap').style.display = tab === 'code' ? 'flex' : 'none';
  $('worldRandomWrap').style.display = tab === 'random' ? 'block' : 'none';
  $('worldDesc').textContent = tab === 'code'
    ? 'Define waypoints[] and obstacles[] in Python (meters). Optional: road_width, sample_distance, loop, car_init.'
    : 'Generate random worlds with obstacle count, road length, and road width ranges.';
}

function draw(now) {
  requestAnimationFrame(draw);
  player.tick(now);
  if (player.state) Object.assign(view, { carX: player.state.x, carY: player.state.y });
  drawScene(player);
  updateHud(player, now);
}

// ---- wiring

function initButtons() {
  for (const file of READER_FILES) {
    const { buttons } = file;
    $(buttons.run).addEventListener('click', () => run(file));
    $(buttons.reset).addEventListener('click', () => reset(file));
    $(buttons.import).addEventListener('click', () => openFile(file));
    if (buttons.export) {
      $(buttons.export).addEventListener('click', () => {
        log('ok', 'Exported ' + exportFile(file.name, editor.getCode(file.name)));
      });
    }
  }
  for (const id of ['btnPause', 'btnPauseFloat']) $(id).addEventListener('click', togglePause);
  for (const id of ['btnStep', 'btnStepFloat']) $(id).addEventListener('click', () => player.stepOnce());
  $('btnRestartScenario').addEventListener('click', restart);
  $('btnLessonReset').addEventListener('click', resetLesson);
  $('btnControlMode').addEventListener('click', () => setManual(!player.manual));
  $('btnGenerateRandomWorld').addEventListener('click', generateWorld);
  document.querySelectorAll('[data-worldtab]').forEach(chip => {
    chip.addEventListener('click', () => showWorldTab(chip.dataset.worldtab));
  });
  for (const name of CAR_MODELS) {
    const chip = Object.assign(document.createElement('div'), { className: 'chip', textContent: name });
    chip.addEventListener('click', () => selectModel(name));
    $('modelChipsRow').append(chip);
  }
  showWorldTab('code');
}

const isTyping = () => document.activeElement?.matches('textarea, input, select, [contenteditable]') ?? false;

// Ctrl+Enter plus these, for the file that is open
const RUN_KEYS = { code: '', model: 'shift', car_config: 'shift alt', world: 'alt' };

function initKeyboard() {
  document.addEventListener('keydown', async event => {
    const { key, code, ctrlKey, metaKey, altKey, shiftKey, repeat } = event;

    if ((ctrlKey || metaKey) && !altKey && key.toLowerCase() === 's') {
      event.preventDefault();
      if (repeat || !ready) return;
      save();
      log('ok', '✓ Saved');
      await run();
      return;
    }
    if (ctrlKey && key === 'Enter') {
      const pressed = [shiftKey && 'shift', altKey && 'alt'].filter(Boolean).join(' ');
      if (pressed !== RUN_KEYS[editor.activeFile().kind]) return;
      event.preventDefault();
      if (!repeat && ready) run();
      return;
    }

    if (isTyping() || ctrlKey || metaKey || altKey) return;
    if (code === 'Space' && !repeat) togglePause();
    else if (key === '+') view.stepZoom(1);
    else if (key === '-' || key === '_') view.stepZoom(-1);
    else if (!pressKey(code, true)) return;
    event.preventDefault();
  }, true);      // before the editor, which has its own Ctrl+Enter

  document.addEventListener('keyup', event => pressKey(event.code, false));
  window.addEventListener('blur', () => Object.keys(keys).forEach(code => pressKey(code, false)));
}

function initSplitter() {
  const splitter = $('splitter');
  splitter.addEventListener('pointerdown', event => {
    splitter.setPointerCapture(event.pointerId);
    splitter.classList.add('dragging');
  });
  splitter.addEventListener('pointermove', event => {
    if (splitter.hasPointerCapture(event.pointerId)) $('codePanel').style.width = clamp(event.clientX, 280, 640) + 'px';
  });
  splitter.addEventListener('lostpointercapture', () => splitter.classList.remove('dragging'));
}

async function start() {
  initConsole();
  initView();
  initHud();
  initSettings(player);
  initButtons();
  initKeyboard();
  initSplitter();
  showModel();
  requestAnimationFrame(draw);

  try {
    $('loadTxt').textContent = 'Loading Python…';
    const lessonId = requestedLesson();
    const [sources, found] = await Promise.all([loadPythonFiles(), lessonId && loadLesson(lessonId)]);
    defaults = {
      files: Object.fromEntries(READER_FILES.filter(file => file.source).map(({ name, source }) => [name, sources[source]])),
      models: Object.fromEntries(CAR_MODELS.map(name => [name, sources[`car_models/${name}.py`]])),
    };
    if (found) {
      lesson = found;
      selectedModel = lesson.model;
      Object.assign(defaults.files, lesson.files);
      showLesson(lesson);
      showModel();
      view.setFollow(true);
      editor.showPane('paneController');
    } else if (lessonId) {
      showMissingLesson(lessonId);
    }
    const [python] = await Promise.all([player.boot(sources), editor.initEditors(codeChanged)]);

    const saved = storage.load(lesson?.id);
    showCode({ files: { ...defaults.files, ...saved.files }, models: { ...defaults.models, ...saved.models } });
    ready = true;
    codeChanged();
    editor.enableEditors();
    document.querySelectorAll('button:disabled').forEach(button => { button.disabled = false; });
    $('loadOverlay').style.display = 'none';
    $('pyDot').className = 'dot';
    $('pyStatus').textContent = 'Python ' + python;

    if (await player.start(readEditors(), selectedModel)) log('ok', `✓ Python ${python} is ready. Edit the code and press Run!`);
    log('info', 'planner.py + controller.py + simulate_one_step.py drive the car, car_config.py sets its limits, car_models.py its physics');
  } catch (error) {
    $('pyDot').className = 'dot err';
    $('pyStatus').textContent = 'Error';
    $('loadTxt').textContent = `Could not start: ${error.message || 'Python did not load'}. `
      + 'Check your connection and reload. To run without internet, use scripts/vendor_web_assets.sh first.';
    console.error(error);
  }
}

window.steerpy = { player, view, editor };   // for tests and the browser console
start();
