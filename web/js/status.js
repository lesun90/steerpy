// What the reader is told about the run: the status label, loading and stopped cards, and short messages.
import { $ } from './dom.js';

const SLOW = 0.9;            // below this share of real time, say so
const MENU_SPEED = 2;        // the fastest in Settings; a post's steps go faster, and may fall behind
const HIT_S = 1;             // simulated time that a hit stays on the label
const TOAST_MS = 6000;
const UNDO_MS = 12000;       // longer, so that there is time to reach the button

let shown = '';
let toastTimer;

/** Call once per frame. */
export function updateStatus(player, ready) {
  const [kind, icon, text, detail] = describe(player, ready);
  // rewriting the text every frame would make a screen reader repeat it
  if (shown !== kind + text) {
    shown = kind + text;
    const time = document.createElement('small');
    time.setAttribute('aria-live', 'off');
    $('status').className = 'status ' + kind;
    $('status').innerHTML = `<svg class="icon" aria-hidden="true"><use href="#${icon}"/></svg><span>${text}</span>`;
    $('status').append(time);
  }
  $('status').lastElementChild.textContent = detail;
}

function describe({ problem, paused, manual, speed, stepMs, state, timeScale, started }, ready) {
  const time = state ? state.time.toFixed(1) + ' s' : '';
  if (problem === 'timeout') return ['warn', 'iconWarning', 'Stopped: too slow', time];
  if (problem) return ['bad', 'iconWarning', 'Stopped: error', time];
  if (!ready || !started) return ['', 'iconLoading', 'Loading', ''];
  if (paused) return ['', 'iconPause', 'Paused', time];
  if (state?.last_contact != null && state.time - state.last_contact < HIT_S) return ['warn', 'iconWarning', 'Hit an obstacle', time];
  if (timeScale > MENU_SPEED) return ['', 'iconPlay', 'Fast forward', time];
  // Python has 1/100 s for a step; below that, something else keeps the computer busy
  const why = stepMs * timeScale > 7 ? `your code takes ${stepMs.toFixed(0)} ms per step` : 'this computer is busy';
  if (speed < SLOW) return ['warn', 'iconWarning', `Running at ${(speed * timeScale).toFixed(1)}× speed`, why];
  return ['', 'iconPlay', manual ? 'You drive: arrow keys' : 'Running', time];
}

// ---- loading

export function showLoading(title, text) {
  $('loadingTitle').textContent = title;
  if (text) $('loadingText').textContent = text;
}

export function showProgress(share) {
  $('loadingBar').value = share;
  if (share >= 1) showLoading('Starting Python');
}

export function hideLoading() { $('loading').hidden = true; }

/** Loading cannot go on. */
export function showLoadError(message) {
  $('loading').classList.add('failed');
  $('loadingBar').hidden = true;
  showLoading('SteerPy could not start', message);
}

// ---- stopped

export function showStopped(title, text, canRun) {
  $('stoppedTitle').textContent = title;
  $('stoppedText').textContent = text;
  $('runAgain').hidden = !canRun;
  $('stopped').hidden = false;
}

export function hideStopped() { $('stopped').hidden = true; }

// ---- short messages

/** undo: called when the reader presses Undo. Without it there is no button. */
export function toast(text, undo) {
  clearTimeout(toastTimer);
  $('toastText').textContent = text;
  $('undo').hidden = !undo;
  $('undo').onclick = () => { hideToast(); undo(); };
  $('toast').hidden = false;
  toastTimer = setTimeout(hideToast, undo ? UNDO_MS : TOAST_MS);
}

export function hideToast() {
  clearTimeout(toastTimer);
  $('toast').hidden = true;
}
