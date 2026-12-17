// A lesson is a blog post's code, opened with ?lesson=<id>. See lessons/ for the files.
import { $ } from './dom.js';

const FILES = ['world_config.py', 'planner.py', 'controller.py'];

export const requestedLesson = () => new URLSearchParams(location.search).get('lesson');

/** Returns {id, title, post, model, expect, files}, or null if there is no such lesson. */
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

export function showLesson({ title, expect, post }) {
  document.title = `${title} · SteerPy`;
  $('lessonTitle').textContent = title;
  $('lessonExpect').textContent = expect;
  $('lessonPost').href = post;
  $('lessonBar').hidden = false;
}

export function showMissingLesson(id) {
  $('lessonTitle').textContent = `There is no lesson named “${id}”.`;
  $('lessonExpect').textContent = 'This is your sandbox instead. Check the link, or open the lesson from its post.';
  $('lessonActions').hidden = true;
  $('lessonBar').hidden = false;
}

export function showLessonState(modified) {
  $('lessonState').textContent = modified ? 'Changed by you' : 'Same as the post';
  $('lessonState').classList.toggle('modified', modified);
}
