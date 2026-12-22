// Takes the code from a post's frame (embed.js) to the full SteerPy, which the reader opens next. Both are SteerPy pages,
// so the code goes through this browser's storage, and no address or other page can put code here.
import { $ } from './dom.js';
import { changedCode, restore, snapshot } from './workspace.js';
import { toast } from './status.js';

const KEY = 'steerpy.handover';
const FRESH_MS = 60000;            // older: the reader opened the lesson later, for itself

/** back: the address of the step to come back to. */
export function handOver(lessonId, back) {
  localStorage.setItem(KEY, JSON.stringify({ lessonId, back, at: Date.now(), code: changedCode() }));
}

/** At the start of a lesson: use what a post handed over, if it did a moment ago. */
export function takeOver(lessonId) {
  let given;
  try { given = JSON.parse(localStorage.getItem(KEY)); } catch { /* unreadable: nothing given */ }
  localStorage.removeItem(KEY);
  if (given?.lessonId !== lessonId || Date.now() - given.at > FRESH_MS) return;
  const link = Object.assign(document.createElement('a'), { href: given.back, textContent: '← Back to the post', className: 'back' });
  $('openSettings').before(link);
  const before = snapshot();
  restore({ ...before, files: { ...before.files, ...given.code.files }, models: { ...before.models, ...given.code.models } });
  toast('The code from your step is here.', () => restore(before));
}
