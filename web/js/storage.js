// Saved code. These keys hold readers' work from earlier versions: do not rename them.
import { READER_FILES, CAR_MODELS } from './reader-files.js';

const key = name => `steerpy.v3.${name}`;
const MODELS_KEY = key('car_models.py');   // one JSON object with the source of every car model

/** files: {"planner.py": source, ...}; models: {kinematic: source, ...} */
export function save(files, models) {
  for (const { name } of READER_FILES) {
    if (name !== 'car_models.py') localStorage.setItem(key(name), files[name]);
  }
  localStorage.setItem(MODELS_KEY, JSON.stringify(models));
}

/** Returns only what was saved. */
export function load() {
  const files = {};
  for (const { name } of READER_FILES) {
    const text = localStorage.getItem(key(name));
    if (name !== 'car_models.py' && text !== null) files[name] = text;
  }
  // an emptied config has always meant "use the default"
  if (!files['car_config.py']?.trim()) delete files['car_config.py'];

  const models = {};
  try {
    const saved = JSON.parse(localStorage.getItem(MODELS_KEY)) ?? {};
    for (const name of CAR_MODELS) {
      if (typeof saved[name] === 'string' && saved[name].trim()) models[name] = saved[name];
    }
  } catch { /* unreadable: use the built-in models */ }
  return { files, models };
}
