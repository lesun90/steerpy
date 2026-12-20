// The code editor: one editor, a tab per file, and the error box under it.
// Uses CodeMirror, or a plain text area if it cannot load.
import { $ } from './dom.js';
import { log } from './console.js';
import { READER_FILES } from './reader-files.js';
import { initFind, openFind } from './find.js';

const VERSION = '5.65.20';
const BASES = [`assets/vendor/codemirror/${VERSION}/`, `https://cdn.jsdelivr.net/npm/codemirror@${VERSION}/`];
const ADDONS = [
  'mode/python/python.min.js',
  'addon/edit/matchbrackets.min.js',
  'addon/edit/closebrackets.min.js',
  'addon/selection/active-line.min.js',
  'addon/search/searchcursor.min.js',      // for the search box, in find.js
  'addon/search/match-highlighter.min.js',
];

const texts = {};        // file name -> code, used until and unless CodeMirror is there
let documents = null;    // file name -> CodeMirror document
let mirror = null;
let active = READER_FILES[0].name;
let edited = new Set();  // files that differ from what Reset brings back
let enabled = false;
let failed = null;       // {file, line, mark} of the error shown
let changed = () => {};  // called whenever any code changes

function loadTag(tag, attributes) {
  return new Promise((resolve, reject) => {
    const element = Object.assign(document.createElement(tag), attributes);
    element.onload = resolve;
    element.onerror = () => { element.remove(); reject(new Error('Failed to load ' + (element.src || element.href))); };
    if (tag === 'link') document.head.prepend(element);     // before app.css, which changes its look
    else document.head.append(element);
  });
}

async function loadCodeMirror() {
  for (const base of BASES) {
    try {
      await Promise.all([
        loadTag('link', { rel: 'stylesheet', href: base + 'lib/codemirror.min.css' }),
        loadTag('script', { src: base + 'lib/codemirror.min.js' }),
      ]);
      await Promise.all(ADDONS.map(path => loadTag('script', { src: base + path })));
      return true;
    } catch { /* try the next place */ }
  }
  return false;
}

/** onChange is called whenever any file changes. */
export async function initEditor(onChange) {
  changed = onChange;
  for (const { name, note } of READER_FILES) {
    texts[name] = '';
    if (note) addToMenu(name, note);
  }
  showTabs();
  $('tabs').addEventListener('keydown', moveBetweenTabs);
  $('goToLine').addEventListener('click', goToError);

  const source = $('source');
  source.addEventListener('input', () => { texts[active] = source.value; numberLines(); changed(); });
  source.addEventListener('scroll', () => { $('lineNumbers').scrollTop = source.scrollTop; });
  source.addEventListener('keydown', event => {
    if (event.key !== 'Tab' || event.shiftKey) return;
    event.preventDefault();
    source.setRangeText('    ', source.selectionStart, source.selectionEnd, 'end');
    source.dispatchEvent(new Event('input'));
  });

  if (!await loadCodeMirror()) {
    log('err', 'The code editor did not load. Using a plain text box.');
    return;
  }
  const { CodeMirror } = window;
  documents = Object.fromEntries(Object.entries(texts).map(([name, text]) => [name, new CodeMirror.Doc(text, 'python')]));
  mirror = CodeMirror.fromTextArea(source, {
    theme: 'steerpy',            // the colors are in app.css
    lineNumbers: true,
    indentUnit: 4,
    tabSize: 4,
    matchBrackets: true,
    autoCloseBrackets: true,
    styleActiveLine: true,
    // the selected text, where else it is in the file
    highlightSelectionMatches: { minChars: 2, showToken: false, annotateScrollbar: false },
    viewportMargin: 30,
    readOnly: enabled ? false : 'nocursor',
    // Tab indents; Escape then Tab leaves the editor, so the keyboard is not trapped
    extraKeys: { Esc: editor => editor.getInputField().blur(), 'Ctrl-F': openFind, 'Cmd-F': openFind },
  });
  mirror.swapDoc(documents[active]);
  mirror.getInputField().setAttribute('aria-label', 'Code editor');
  mirror.on('change', (_, { origin }) => { if (origin !== 'setValue') changed(); });
  $('lineNumbers').hidden = true;
  initFind(mirror);
  new ResizeObserver(() => mirror.refresh()).observe($('editor'));
}

export const getCode = name => (documents ? documents[name].getValue() : texts[name]);

export function setCode(name, text) {
  if (getCode(name) === text) return;
  if (documents) documents[name].setValue(text);
  else texts[name] = text;
  if (!documents && name === active) showText();
  changed();
}

export const allCode = () => Object.fromEntries(READER_FILES.map(({ name }) => [name, getCode(name)]));

/** Call once the editor holds the code to start with. */
export function enableEditor() {
  enabled = true;
  $('source').disabled = false;
  if (!documents) return;
  mirror.setOption('readOnly', false);
  for (const each of Object.values(documents)) each.clearHistory();    // undo must stop at this code
}

export const activeFile = () => active;

export function openFile(name) {
  active = name;
  if (documents) mirror.swapDoc(documents[name]);
  else showText();
  showTabs();
}

/** Put a dot on the tabs of these files. */
export function markEdited(names) {
  edited = new Set(names);
  showTabs();
}

/** Open the file and select a line, counted from 1. */
export function goToLine(name, line) {
  openFile(name);
  if (documents) {
    mirror.setCursor({ line: line - 1, ch: 0 });
    mirror.scrollIntoView({ line: line - 1, ch: 0 }, 90);
    return;
  }
  const before = texts[name].split('\n').slice(0, line - 1).join('\n').length + (line > 1);
  const length = texts[name].split('\n')[line - 1]?.length ?? 0;
  $('source').setSelectionRange(before, before + length);
  $('source').scrollTop = (line - 4) * 20;
}

/** error: {file, line, message}. Opens the file and marks the line. */
export function showError({ file, line, message }) {
  clearError();
  const known = file in texts;
  $('errorPlace').textContent = line ? `${file}, line ${line}` : file ?? 'Python stopped';
  $('errorMessage').textContent = message;
  $('goToLine').hidden = !(known && line);
  $('error').hidden = false;
  if (!known) return;
  // Python can report the line after the last one
  failed = { file, line: line && Math.min(line, getCode(file).split('\n').length) };
  if (!line) openFile(file);
  else {
    goToLine(file, failed.line);
    failed.mark = documents?.[file].addLineClass(failed.line - 1, 'background', 'error-line');
  }
}

export function clearError() {
  $('error').hidden = true;
  if (failed?.mark) documents[failed.file].removeLineClass(failed.mark, 'background', 'error-line');
  failed = null;
}

function goToError() {
  goToLine(failed.file, failed.line);
  if (mirror) mirror.focus();
  else $('source').focus();
}

// ---- tabs

function showTabs() {
  // a file from the More menu gets a tab while it is open
  const names = READER_FILES.filter(file => !file.note || file.name === active).map(file => file.name);
  const tabs = $('tabs');
  while (tabs.children.length < names.length) {
    const tab = Object.assign(document.createElement('button'), { type: 'button' });
    tab.setAttribute('role', 'tab');
    tab.setAttribute('aria-controls', 'editor');
    tab.addEventListener('click', () => openFile(tab.dataset.file));
    tabs.append(tab);
  }
  while (tabs.children.length > names.length) tabs.lastChild.remove();
  names.forEach((name, i) => {
    const tab = tabs.children[i];
    const selected = name === active;
    tab.dataset.file = name;
    tab.textContent = name + (edited.has(name) ? ' •' : '');
    tab.setAttribute('aria-label', edited.has(name) ? `${name}, edited` : name);
    tab.setAttribute('aria-selected', selected);
    tab.tabIndex = selected ? 0 : -1;
    // not scrollIntoView(), which can also scroll the page
    if (selected) tabs.scrollLeft = Math.min(tab.offsetLeft - tabs.offsetLeft, Math.max(tabs.scrollLeft, tab.offsetLeft - tabs.offsetLeft + tab.offsetWidth - tabs.clientWidth));
  });
  document.querySelectorAll('.active-file').forEach(element => { element.textContent = active; });
}

function moveBetweenTabs(event) {
  const step = { ArrowRight: 1, ArrowLeft: -1 }[event.key];
  if (!step) return;
  const tabs = [...$('tabs').children];
  const next = tabs[(tabs.findIndex(tab => tab.dataset.file === active) + step + tabs.length) % tabs.length];
  openFile(next.dataset.file);
  $('tabs').querySelector('[aria-selected=true]').focus();
}

function addToMenu(name, note) {
  const button = Object.assign(document.createElement('button'), { type: 'button', textContent: name });
  button.append(Object.assign(document.createElement('small'), { textContent: note }));
  button.addEventListener('click', () => openFile(name));
  $('moreFiles').append(button);
}

// ---- the plain text box

function showText() {
  $('source').value = texts[active];
  $('source').scrollTop = 0;
  numberLines();
}

function numberLines() {
  const count = texts[active].split('\n').length;
  $('lineNumbers').textContent = Array.from({ length: count }, (_, i) => i + 1).join('\n');
}
