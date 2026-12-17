// Runs Python off the page's thread. One request at a time, in order.
// Messages out: {id, reply}, {id, failure}, {busy: bool}, {progress: 0 to 1}, {log: [[type, text], ...]}
const VERSION = 'v0.29.3';
const BASES = [
  new URL(`../../assets/vendor/pyodide/${VERSION}/full/`, import.meta.url).href,
  `https://cdn.jsdelivr.net/pyodide/${VERSION}/full/`,
];
const RUNTIME_BYTES = 11.2e6;  // unpacked, of the files that loading Pyodide fetches
const LOG_EVERY_MS = 100;
const MAX_LOG_LINES = 200;   // per flush, so a print in a tight loop cannot flood the page

let pyodide = null;
let handle = null;
const imported = new Set();

let lines = [];
let skipped = 0;
let lastFlush = 0;

function log(type, text) {
  if (lines.length < MAX_LOG_LINES) lines.push([type, text]);
  else skipped++;
  // also flush from inside long-running code, so its output shows even if it never returns
  if (performance.now() - lastFlush > LOG_EVERY_MS) flushLog();
}

function flushLog() {
  lastFlush = performance.now();
  if (skipped) lines.push(['info', `(${skipped} more lines)`]);
  if (lines.length) postMessage({ log: lines });
  lines = [];
  skipped = 0;
}

/** Report how much of Python has arrived. Pyodide downloads its large files with fetch(). */
function countDownloads() {
  const download = self.fetch;
  let received = 0;
  self.fetch = async (...request) => {
    const response = await download(...request);
    if (!response.ok || !response.body) return response;
    const counter = new TransformStream({
      transform(chunk, controller) {
        received += chunk.length;
        postMessage({ progress: Math.min(1, received / RUNTIME_BYTES) });
        controller.enqueue(chunk);
      },
    });
    return new Response(response.body.pipeThrough(counter), { status: response.status, headers: response.headers });
  };
  return () => { self.fetch = download; };
}

async function loadRuntime() {
  let problem;
  for (const base of BASES) {
    try {
      const { loadPyodide } = await import(base + 'pyodide.mjs');
      return await loadPyodide({ indexURL: base });
    } catch (error) { problem = error; }
  }
  throw problem;
}

async function boot({ sources }) {
  const stopCounting = countDownloads();
  pyodide = await loadRuntime();
  stopCounting();
  pyodide.setStdout({ batched: text => log('info', text) });
  pyodide.setStderr({ batched: text => log('err', text) });
  for (const [path, text] of Object.entries(sources)) {
    const file = '/steerpy/' + path;
    pyodide.FS.mkdirTree(file.slice(0, file.lastIndexOf('/')));
    pyodide.FS.writeFile(file, text);
  }
  pyodide.runPython('import sys; sys.path.insert(0, "/steerpy")');
  handle = pyodide.runPython('from runtime.bridge import Bridge; Bridge().handle');
  return { python: pyodide.runPython('sys.version.split()[0]') };
}

/** Download and import what the reader's code imports. This does not count as their code's time. */
async function loadImports(code) {
  const find = pyodide.pyimport('pyodide.code').find_imports;
  const found = find(code);
  const names = found.toJs().filter(name => !imported.has(name));
  found.destroy();
  find.destroy();
  if (!names.length) return;

  postMessage({ busy: true });
  try {
    await pyodide.loadPackagesFromImports(code, {
      messageCallback: text => { if (/^Load(ing|ed) /.test(text)) { log('info', text); flushLog(); } },
      errorCallback: text => log('err', text),
    });
    for (const name of names) {
      imported.add(name);
      // a failure here shows up again, with its line number, when the reader's file runs
      try { pyodide.pyimport(name).destroy?.(); } catch { imported.delete(name); }
    }
  } catch (error) {
    log('err', 'Could not load a package: ' + error.message);
  } finally {
    postMessage({ busy: false });
  }
}

async function answer({ id, type, ...request }) {
  try {
    let reply;
    if (type === 'boot') {
      reply = await boot(request);
    } else {
      for (const code of [request.source, ...Object.values(request.files ?? {})]) {
        if (code) await loadImports(code);
      }
      reply = JSON.parse(handle(JSON.stringify({ type, ...request })));
      pyodide.runPython('sys.stdout.flush(); sys.stderr.flush()');
    }
    flushLog();
    postMessage({ id, reply });
  } catch (error) {
    flushLog();
    postMessage({ id, failure: error.message });
  }
}

let queue = Promise.resolve();
onmessage = ({ data }) => { queue = queue.then(() => answer(data)); };
