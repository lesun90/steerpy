// The reader's code: what is in the editor, what is saved, and what Reset brings back.
import * as editor from './editor.js';
import * as storage from './storage.js';
import { log } from './console.js';
import { isOldDefault } from './default-track.js';
import { MODEL_FILE } from './reader-files.js';

export const workspace = {
  lesson: null,              // null in the sandbox
  original: null,            // {files, models, model}: what Reset brings back
  model: 'kinematic',        // the car model in use
  models: {},                // source of every car model, edited one at a time
  saved: true,               // the reader's changes are kept in this browser
};

/** original: see above. Opens it, with the reader's saved changes on top. saved: false leaves those alone. */
export function openWorkspace(original, lesson, { saved: keep = true } = {}) {
  workspace.lesson = lesson;
  workspace.original = original;
  workspace.saved = keep;
  const saved = keep ? storage.load(lesson?.id) : { files: {}, models: {} };
  const world = 'world_config.py';
  if (!lesson && saved.files[world] && isOldDefault(saved.files[world], original.files[world])) delete saved.files[world];
  restore({
    files: { ...original.files, ...saved.files },
    models: { ...original.models, ...saved.models },
    model: original.model,
  });
}

/** All code as {files, models, model}. Give it to restore() to come back to it. */
export function snapshot() {
  const { [MODEL_FILE]: model, ...files } = editor.allCode();
  workspace.models[workspace.model] = model;
  return { files, models: { ...workspace.models }, model: workspace.model };
}

export function restore({ files, models, model }) {
  workspace.models = { ...models };
  workspace.model = model;
  for (const [name, text] of Object.entries(files)) editor.setCode(name, text);
  editor.setCode(MODEL_FILE, models[model]);
}

/** The files as the simulator expects them. */
export function currentFiles() {
  snapshot();
  return editor.allCode();
}

export function chooseModel(name) {
  snapshot();
  workspace.model = name;
  editor.setCode(MODEL_FILE, workspace.models[name]);
}

/** The files and car models that differ from the original. */
export function changedCode() {
  const { files, models } = snapshot();
  const changed = (now, before) => Object.fromEntries(Object.entries(now).filter(([name, text]) => text !== before[name]));
  return { files: changed(files, workspace.original.files), models: changed(models, workspace.original.models) };
}

/** Names of the files that differ from the original. */
export function changedFiles() {
  const { files, models } = changedCode();
  return [...Object.keys(files), ...(Object.keys(models).length ? [MODEL_FILE] : [])];
}

/** An unchanged file is not saved, so it follows later corrections to the original. */
export function save() {
  trySaving(() => storage.save(changedCode(), workspace.lesson?.id));
}

/** Save one file and leave what is saved of the others. */
export function saveFile(name) {
  trySaving(() => storage.saveFile(name, changedCode().files[name], workspace.lesson?.id));
}

function trySaving(write) {
  if (!workspace.saved) return;
  try {
    write();
  } catch (error) {
    log('err', 'Your code could not be saved: ' + error.message);
  }
}
