// A lesson is a blog post's code, opened with ?lesson=<id>. See lessons/ for the files.
import { $ } from './dom.js';

const FILES = ['world_config.py', 'planner.py', 'controller.py'];

export const requestedLesson = () => new URLSearchParams(location.search).get('lesson');

/** Returns {id, title, post, model, expect, try, files}, or null if there is no such lesson. */
export async function loadLesson(id) {
  if (!/^[\w-]+$/.test(id)) return null;
  const read = async name => {
    const response = await fetch(`lessons/${id}/${name}`, { cache: 'no-cache' });
    if (!response.ok) throw new Error(`lessons/${id}/${name}: ${response.status}`);
    return response.text();
  };
  try {
    const [manifest, ...sources] = await Promise.all(['manifest.json', ...FILES].map(read));
    return { id, ...JSON.parse(manifest), files: Object.fromEntries(FILES.map((name, i) => [name, sources[i]])) };
  } catch (error) {
    console.warn(error);
    return null;
  }
}

/** onTry is called with the suggestion that the reader picked. */
export function showLesson({ title, expect, post, try: suggestions }, onTry) {
  document.title = `${title} · SteerPy`;
  $('title').textContent = title;
  $('title').title = title;
  $('post').href = post;
  $('post').textContent = 'Read the post';
  $('reset').textContent = 'Reset to lesson';
  $('saveHint').textContent = 'Ctrl+S runs';
  $('expect').textContent = expect;
  for (const suggestion of suggestions) {
    const { name, value, effect, file } = suggestion;
    const button = Object.assign(document.createElement('button'), {
      type: 'button', disabled: true, textContent: `${name} = ${value}`, title: `${file}: ${effect}`,
    });
    button.addEventListener('click', () => onTry(suggestion));
    $('suggestions').append(button);
  }
  $('try').hidden = false;
}

export function showMissingLesson(id) {
  $('tryTitle').textContent = `There is no lesson named “${id}”`;
  $('expect').textContent = 'This is your sandbox instead. Check the link, or open the lesson from its post.';
  $('try').hidden = false;
}
