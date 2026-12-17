// Saved code: the sandbox's, and separately the code of each lesson.
import { READER_FILES, CAR_MODELS } from './reader-files.js';

// 'steerpy.v3.' holds readers' work from earlier versions: do not rename it
const key = (lessonId, name) => (lessonId ? `steerpy.lesson.${lessonId}.` : 'steerpy.v3.') + name;
const MODELS = 'car_models.py';      // one JSON object with the source of every car model

/** code: {files: {"planner.py": source, ...}, models: {kinematic: source, ...}}. Replaces what was saved. */
export function save({ files, models }, lessonId) {
  clear(lessonId);
  for (const { name } of READER_FILES) {
    if (name !== MODELS && files[name] !== undefined) localStorage.setItem(key(lessonId, name), files[name]);
  }
  if (Object.keys(models).length) localStorage.setItem(key(lessonId, MODELS), JSON.stringify(models));
}

/** Returns only what was saved, in the same form. */
export function load(lessonId) {
  const files = {};
  for (const { name } of READER_FILES) {
    const text = localStorage.getItem(key(lessonId, name));
    if (name !== MODELS && text !== null) files[name] = text;
  }
  // an emptied config has always meant "use the default"
  if (!files['car_config.py']?.trim()) delete files['car_config.py'];

  const models = {};
  try {
    const saved = JSON.parse(localStorage.getItem(key(lessonId, MODELS))) ?? {};
    for (const name of CAR_MODELS) {
      if (typeof saved[name] === 'string' && saved[name].trim()) models[name] = saved[name];
    }
  } catch { /* unreadable: use the built-in models */ }
  return { files, models };
}

export function clear(lessonId) {
  for (const { name } of READER_FILES) localStorage.removeItem(key(lessonId, name));
}
