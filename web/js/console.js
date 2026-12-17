// The console panel under the simulation.
import { $ } from './dom.js';

const MAX_LINES = 500;

/** type: 'info' | 'ok' | 'err' */
export function log(type, message) {
  const panel = $('console');
  const line = document.createElement('div');
  const tag = document.createElement('span');
  const text = document.createElement('span');
  line.className = `logline ${type}`;
  tag.className = 'tag';
  tag.textContent = type.toUpperCase();
  text.textContent = ' ' + message;
  line.append(tag, text);
  panel.append(line);
  while (panel.children.length > MAX_LINES) panel.firstChild.remove();
  panel.scrollTop = panel.scrollHeight;
}

export function initConsole() {
  $('btnClearConsole').addEventListener('click', () => $('console').replaceChildren());
}
