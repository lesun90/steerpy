// Start-up: makes the parts, connects them to the page, and draws every frame.
import { $, choose } from './dom.js';
import { initConsole, log } from './console.js';
import { loadPythonFiles } from './python-files.js';
import { CAR_MODELS, READER_FILES } from './reader-files.js';
import * as editor from './editor.js';
import { openWorkspace } from './workspace.js';
import { Actions } from './actions.js';
import { Player } from './player.js';
import { TIME_LIMIT_MS } from './sim-client.js';
import { Track } from './track.js';
import { View3D } from './view3d.js';
import { FollowView } from './follow-view.js';
import { drawPlots, initPlots } from './plots.js';
import { drawPanels } from './panels.js';
import { initSettings, showBeams, showSettings } from './settings.js';
import { initKeyboard } from './keyboard.js';
import { loadLesson, requestedLesson, showLesson, showMissingLesson } from './lesson.js';
import { Embed, isEmbedded } from './embed.js';
import { takeOver } from './handover.js';
import { hideLoading, showLoadError, showLoading, showProgress, showStopped, updateStatus } from './status.js';

const player = new Player({
  change: showPlayer,
  error: error => {
    actions.reportError(error);
    embed?.failed(error);
  },
  stopped: pythonStopped,
  progress: showProgress,
  world: () => view3d.worldChanged(),
});
const actions = new Actions(player, showView);
const view3d = new View3D(player);
const track = new Track(player, actions);
const topView = new FollowView(player);
const embed = isEmbedded() ? new Embed({ player, actions, track, topView }) : null;

/** On a phone, driving and code take turns. */
function showView(view) {
  if (embed) return;             // the page around it has the code, if there is any
  $('app').dataset.view = view;
  choose($('switch'), button => button.dataset.view === view);
}

/** Called whenever something other than the car's motion changes. */
function showPlayer() {
  const { ready } = actions;
  const { paused, problem } = player;
  $('pauseText').textContent = paused && !problem ? 'Resume' : 'Pause';
  $('pauseIcon').setAttribute('href', paused && !problem ? '#iconPlay' : '#iconPause');
  $('pause').disabled = $('step').disabled = !ready || Boolean(problem);
  $('run').disabled = $('restart').disabled = !ready;
  for (const button of $('suggestions').children) button.disabled = !ready;
  showSettings(player, ready);
  track.update();
  actions.codeChanged();
}

function pythonStopped(reason) {
  const seconds = TIME_LIMIT_MS / 1000;
  if (reason === 'timeout') {
    showStopped('Your code took too long', `One step ran for more than ${seconds} seconds, so SteerPy stopped it. `
      + 'Look for a loop that never ends. Your code is still here.', true);
    log('err', `Your code ran for ${seconds} seconds without finishing, so it was stopped.`);
  } else {
    showStopped('Python stopped', `${reason}. Reload the page to start again. Save your code first with Ctrl+S.`, false);
    log('err', 'Python stopped: ' + reason);
  }
}

function draw(now) {
  requestAnimationFrame(draw);
  player.tick(now);
  updateStatus(player, actions.ready);
  view3d.draw(now);
  const { state } = player;
  if (!state) return;
  embed?.draw(now);
  topView.draw(now);
  $('beforeKey').hidden = !player.trailBefore.length;
  track.bigView.draw();
  $('offMiddle').textContent = `off middle ${state.off_middle.toFixed(2)} m`;
  $('offMiddleMax').textContent = `max ${state.off_middle_max.toFixed(2)} m`;
  drawPlots(player);
  drawPanels(state);
  showBeams(player);
}

function connectButtons() {
  const click = (id, action) => $(id).addEventListener('click', action);
  click('run', () => actions.run());
  click('runAgain', () => actions.run());
  click('reset', () => actions.reset());
  click('restart', () => actions.restart());
  click('pause', () => actions.togglePause());
  click('step', () => player.stepOnce());
  click('resetFile', () => actions.resetFile());
  click('importFile', () => actions.importFile());
  click('exportFile', () => actions.exportFile());
  $('switch').addEventListener('click', event => { if (event.target.dataset.view) showView(event.target.dataset.view); });

  // the More menu closes like a menu
  const menu = $('more');
  document.addEventListener('click', event => {
    if (!menu.contains(event.target) || event.target.closest('div')) menu.open = false;
  });
  menu.addEventListener('keydown', event => {
    if (event.key !== 'Escape') return;
    menu.open = false;
    menu.querySelector('summary').focus();
  });
}

/** SteerPy's own code, with a lesson's files on top if one was asked for. */
async function openCode(sources, lessonId) {
  const lesson = lessonId && await loadLesson(lessonId);
  const own = Object.fromEntries(READER_FILES.filter(file => file.source).map(({ name, source }) => [name, sources[source]]));
  openWorkspace({
    files: { ...own, ...lesson?.files },
    models: Object.fromEntries(CAR_MODELS.map(name => [name, sources[`car_models/${name}.py`]])),
    model: lesson?.model ?? 'kinematic',
  }, lesson || null, { saved: !embed });
  if (lesson) showLesson(lesson, suggestion => actions.try(suggestion));
  else if (lessonId) showMissingLesson(lessonId);
  if (lesson && !embed) takeOver(lesson.id);
  editor.enableEditor();
  for (const id of ['importFile', 'exportFile', 'resetFile']) $(id).disabled = false;
  actions.codeChanged();
}

async function start() {
  initConsole();
  initPlots();
  initSettings(player, actions, view3d);
  initKeyboard(player, actions, view3d, track.bigView);
  connectButtons();
  requestAnimationFrame(draw);

  try {
    const editorReady = editor.initEditor(() => actions.codeChanged());
    const sources = await loadPythonFiles();
    showLoading('Downloading Python');
    const python = player.boot(sources);
    await Promise.all([openCode(sources, requestedLesson()), editorReady]);
    if (!embed) $('loadingText').textContent = 'The first visit downloads about 5 MB. You can edit the code while you wait.';
    view3d.load();
    const version = await python;
    log('info', `Python ${version} is ready.`);

    actions.ready = true;
    await actions.run({ takeOver: false });
    await track.init();
    hideLoading();
    showPlayer();
    embed?.ready();
  } catch (error) {
    console.error(error);
    showLoadError(`${error.message || 'Python did not load'}. Check your connection and reload the page.`);
  }
}

window.steerpy = { player, actions, editor, track, view3d, topView };   // for tests and the browser console
start();
