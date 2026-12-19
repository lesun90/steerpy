// Talks to the Python worker, and stops it when code takes too long.
export const TIME_LIMIT_MS = 2000;

/** The worker is gone, so the request will never be answered. */
export class Stopped extends Error {}

export class SimClient {
  /**
   * on.log(type, text): print() output. on.progress(share): how much of Python is downloaded, 0 to 1.
   * on.stopped(reason): 'timeout', or the message of a crash.
   */
  constructor(on) {
    this.on = on;
    this.worker = null;
    this.pending = new Map();
    this.nextId = 1;
    this.busy = false;      // loading Python or packages: no time limit
  }

  /** Start a fresh worker. Anything the old one was doing is dropped. */
  boot(sources) {
    this._end();
    const worker = new Worker(new URL('./sim-worker.js', import.meta.url), { type: 'module' });
    this.worker = worker;
    // a stopped worker's last message or error can still be on its way: it must not reach the new one
    worker.onmessage = ({ data }) => { if (this.worker === worker) this._receive(data); };
    worker.onerror = event => { if (this.worker === worker) this._stop(event.message || 'the Python worker failed to start'); };
    this.busy = true;
    return this.request('boot', { sources }).finally(() => { this.busy = false; this._watch(); });
  }

  request(type, payload = {}) {
    if (!this.worker) return Promise.reject(new Stopped());
    const id = this.nextId++;
    this.worker.postMessage({ id, type, ...payload });
    return new Promise((resolve, reject) => {
      this.pending.set(id, { resolve, reject });
      if (this.pending.size === 1) this._watch();
    });
  }

  _receive({ id, reply, failure, busy, log, progress }) {
    if (log) {
      // does not count as progress: an endless loop can print forever
      for (const [type, text] of log) this.on.log(type, text);
      return;
    }
    if (progress !== undefined) {
      this.on.progress(progress);
      return;
    }
    if (busy !== undefined) this.busy = busy;
    const waiting = this.pending.get(id);
    if (waiting) {
      this.pending.delete(id);
      if (failure) waiting.reject(new Error(failure));
      else waiting.resolve(reply);
    }
    this._watch();
  }

  /** Restart the countdown while a request is running. */
  _watch() {
    clearTimeout(this.timer);
    if (this.busy || !this.pending.size) return;
    const started = Date.now();
    this.timer = setTimeout(() => {
      // firing very late means the computer slept, and the worker slept too
      if (Date.now() - started > 2 * TIME_LIMIT_MS) this._watch();
      else this._stop('timeout');
    }, TIME_LIMIT_MS);
  }

  _stop(reason) {
    this._end();
    this.on.stopped(reason);
  }

  _end() {
    clearTimeout(this.timer);
    if (this.worker) {
      this.worker.onmessage = this.worker.onerror = null;
      this.worker.terminate();
    }
    this.worker = null;
    const waiting = [...this.pending.values()];
    this.pending.clear();
    for (const { reject } of waiting) reject(new Stopped());
  }
}
