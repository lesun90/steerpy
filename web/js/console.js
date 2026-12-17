// The log in Settings.
import { $ } from './dom.js';

const MAX_LINES = 500;

/** type: 'info' | 'err' */
export function log(type, message) {
  const panel = $('log');
  const atEnd = panel.scrollHeight - panel.scrollTop - panel.clientHeight < 20;
  const line = document.createElement('div');
  line.className = type;
  line.textContent = message;
  panel.append(line);
  while (panel.children.length > MAX_LINES) panel.firstChild.remove();
  if (atEnd) panel.scrollTop = panel.scrollHeight;
}

export function initConsole() {
  $('clearLog').addEventListener('click', () => $('log').replaceChildren());
}
