// The search box over the code editor: Ctrl+F opens it, Enter goes to the next match,
// Shift+Enter to the one before, Escape closes it. It searches the open file and
// ignores upper and lower case. Needs CodeMirror and its searchcursor addon.
import { $ } from './dom.js';

const MOST_MARKS = 2000;   // more matches are counted but not all colored
let mirror = null;
let matches = [];          // {from, to} of each match in the open file
let marks = [];            // the colored matches
let current = null;        // the mark on the selected match
let later = 0;             // timer: search again after the code changes

export function initFind(editor) {
  mirror = editor;
  const input = $('searchText');
  $('find').hidden = false;
  $('find').addEventListener('click', openFind);
  input.addEventListener('input', () => search(true));
  input.addEventListener('keydown', event => {
    const control = event.ctrlKey || event.metaKey;
    if (event.key === 'Enter' && !control) step(event.shiftKey ? -1 : 1);
    else if (event.key === 'Escape') closeFind();
    else if (control && event.key.toLowerCase() === 'f') input.select();
    else return;
    event.preventDefault();
  });
  $('searchPrev').addEventListener('click', () => step(-1));
  $('searchNext').addEventListener('click', () => step(1));
  $('searchClose').addEventListener('click', closeFind);
  mirror.on('swapDoc', () => { if (isOpen()) search(false); });
  mirror.on('changes', () => {
    if (!isOpen()) return;
    clearTimeout(later);
    later = setTimeout(() => search(false), 150);
  });
}

const isOpen = () => !$('search').hidden;

/** Opens the box with the selected text in it, if it is on one line. */
export function openFind() {
  const input = $('searchText');
  const selected = mirror.getSelection();
  if (selected && !selected.includes('\n')) input.value = selected;
  $('search').hidden = false;
  input.focus();
  input.select();
  search(true);
}

function closeFind() {
  clearTimeout(later);
  unmark();
  matches = [];
  $('search').hidden = true;
  mirror.focus();     // the last match stays selected
}

/** Finds every match. jump: select the first one from where the selection starts. */
function search(jump) {
  unmark();
  matches = [];
  const query = $('searchText').value;
  if (query) {
    const cursor = mirror.getSearchCursor(query, { line: 0, ch: 0 }, { caseFold: true });
    while (cursor.findNext()) matches.push({ from: cursor.from(), to: cursor.to() });
  }
  marks = matches.slice(0, MOST_MARKS).map(({ from, to }) => mirror.markText(from, to, { className: 'search-match' }));
  if (jump && matches.length) {
    const start = mirror.getCursor('from');
    select(matches.find(({ from }) => compare(from, start) >= 0) ?? matches[0]);
  }
  else count();
}

/** Selects the next match after the selection (direction 1) or the one before it (-1). */
function step(direction) {
  if (!matches.length) return;
  if (direction > 0) {
    const end = mirror.getCursor('to');
    select(matches.find(({ from }) => compare(from, end) >= 0) ?? matches[0]);
  }
  else {
    const start = mirror.getCursor('from');
    select(matches.findLast(({ to }) => compare(to, start) <= 0) ?? matches.at(-1));
  }
}

function select({ from, to }) {
  mirror.setSelection(from, to);
  mirror.scrollIntoView({ from, to }, 60);
  count();
}

/** Says "2 of 7" when a match is selected, else how many there are. */
function count() {
  const query = $('searchText').value;
  const from = mirror.getCursor('from');
  const to = mirror.getCursor('to');
  const at = matches.findIndex(match => compare(match.from, from) === 0 && compare(match.to, to) === 0);
  current?.clear();
  current = at >= 0 ? mirror.markText(matches[at].from, matches[at].to, { className: 'search-current' }) : null;
  const text = !query ? '' : !matches.length ? 'none' : at >= 0 ? `${at + 1} of ${matches.length}` : `${matches.length}`;
  $('searchCount').textContent = text;
  $('searchText').classList.toggle('none', query !== '' && !matches.length);
  $('searchPrev').disabled = $('searchNext').disabled = !matches.length;
}

function unmark() {
  for (const mark of marks) mark.clear();
  current?.clear();
  marks = [];
  current = null;
}

const compare = (a, b) => a.line - b.line || a.ch - b.ch;
