// Code editors, file tabs and error marks. Uses CodeMirror, or plain text areas if it cannot load.
import { $ } from './dom.js';
import { log } from './console.js';
import { READER_FILES, readerFile } from './reader-files.js';

const VERSION = '5.65.20';
const BASES = [`assets/vendor/codemirror/${VERSION}/`, `https://cdn.jsdelivr.net/npm/codemirror@${VERSION}/`];
const STYLES = ['lib/codemirror.min.css', 'theme/material-darker.min.css'];
const ADDONS = [
  'mode/python/python.min.js',
  'addon/edit/matchbrackets.min.js',
  'addon/edit/closebrackets.min.js',
  'addon/selection/active-line.min.js',
];

const mirrors = {};      // file name -> CodeMirror
let marked = null;       // {mirror, line} of the error shown

function loadTag(tag, attributes) {
  return new Promise((resolve, reject) => {
    const element = Object.assign(document.createElement(tag), attributes);
    element.onload = resolve;
    element.onerror = () => { element.remove(); reject(new Error('Failed to load ' + (element.src || element.href))); };
    document.head.append(element);
  });
}

async function loadCodeMirror() {
  for (const base of BASES) {
    try {
      await Promise.all([
        ...STYLES.map(path => loadTag('link', { rel: 'stylesheet', href: base + path })),
        loadTag('script', { src: base + 'lib/codemirror.min.js' }),
      ]);
      await Promise.all(ADDONS.map(path => loadTag('script', { src: base + path })));
      return true;
    } catch { /* try the next place */ }
  }
  return false;
}

/** onChange is called whenever the code in an editor changes. */
export async function initEditors(onChange) {
  document.querySelectorAll('.tab').forEach(tab => {
    tab.addEventListener('click', () => showPane(tab.dataset.pane));
  });
  for (const { editor, name } of READER_FILES) {
    $(editor).addEventListener('input', () => { numberLines(name); onChange(); });
  }

  if (!await loadCodeMirror()) {
    log('err', 'CodeMirror failed to load; using a plain text editor');
    return;
  }
  for (const { name, editor } of READER_FILES) {
    mirrors[name] = window.CodeMirror.fromTextArea($(editor), {
      mode: 'python',
      theme: 'material-darker',
      lineNumbers: true,
      indentUnit: 4,
      tabSize: 4,
      matchBrackets: true,
      autoCloseBrackets: true,
      styleActiveLine: true,
      viewportMargin: 30,
      readOnly: $(editor).disabled ? 'nocursor' : false,
    });
    mirrors[name].getWrapperElement().classList.toggle('cm-disabled', $(editor).disabled);
    mirrors[name].on('change', onChange);
  }
  document.body.classList.add('cm-enabled');
  window.addEventListener('resize', refresh);
  refresh();
}

function refresh() {
  requestAnimationFrame(() => Object.values(mirrors).forEach(mirror => mirror.refresh()));
}

export function getCode(name) {
  return mirrors[name] ? mirrors[name].getValue() : $(readerFile(name).editor).value;
}

export function setCode(name, text) {
  if (mirrors[name]) {
    if (mirrors[name].getValue() !== text) mirrors[name].setValue(text);
  } else {
    $(readerFile(name).editor).value = text;
    numberLines(name);
  }
}

/** Every file as the simulator expects it. */
export function allCode() {
  return Object.fromEntries(READER_FILES.map(({ name }) => [name, getCode(name)]));
}

/** Call once the editors hold the code to start with. */
export function enableEditors() {
  for (const { name, editor } of READER_FILES) {
    $(editor).disabled = false;
    mirrors[name]?.setOption('readOnly', false);
    mirrors[name]?.clearHistory();      // undo must stop at this code, not at an empty file
    mirrors[name]?.getWrapperElement().classList.remove('cm-disabled');
  }
}

export function showPane(id) {
  document.querySelectorAll('.tab').forEach(tab => tab.classList.toggle('active', tab.dataset.pane === id));
  document.querySelectorAll('.pane').forEach(pane => { pane.hidden = pane.id !== id; });
  refresh();
}

/** The file whose tab is open. */
export function activeFile() {
  return READER_FILES.find(file => !$(file.pane).hidden);
}

/** error: {file, line, message}. Opens the file and marks the line. */
export function showError(error) {
  clearErrors();
  const file = readerFile(error.file) ?? activeFile();
  const place = error.line ? `${error.file}, line ${error.line}: ` : error.file ? `${error.file}: ` : '';
  $(file.error).textContent = place + error.message;
  $(file.error).style.display = 'block';
  showPane(file.pane);

  const mirror = mirrors[file.name];
  if (mirror && error.line) {
    marked = { mirror, line: mirror.addLineClass(error.line - 1, 'background', 'error-line') };
    mirror.scrollIntoView({ line: error.line - 1, ch: 0 }, 80);
  }
}

export function clearErrors() {
  for (const { error } of READER_FILES) $(error).style.display = 'none';
  if (marked) marked.mirror.removeLineClass(marked.line, 'background', 'error-line');
  marked = null;
}

/** Line numbers for the plain text areas; CodeMirror draws its own. */
function numberLines(name) {
  const { editor, lines } = readerFile(name);
  const count = $(editor).value.split('\n').length;
  $(lines).innerHTML = Array.from({ length: count }, (_, i) => `<div>${i + 1}</div>`).join('');
}
