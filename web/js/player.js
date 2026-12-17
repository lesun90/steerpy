// Runs the simulation: the clock, pause, applying code, and the data the screen draws.
import { SimClient, Stopped } from './sim-client.js';
import { log } from './console.js';

export const DT = 1 / 60;
const MAX_STEPS = 10;          // per request
const MAX_BEHIND_S = 0.1;      // when Python cannot keep up, run slower instead of catching up
const TRAIL_STEPS = 130;
const HISTORY_S = 120;
const SETTINGS = { accel_force: 12, friction: 0.16, lidar_beams: 72, lidar_range: 22 };

export class Player {
  /** on: {change(), error({file, line, message}), stopped(reason)} */
  constructor(on) {
    this.on = on;
    this.client = new SimClient(log, reason => this._stopped(reason));
    this.started = false;        // the worker holds a simulation
    this.paused = false;
    this.halted = false;         // paused by an error, not by the reader
    this.manual = null;          // [accel, steer] while the reader drives
    this.timeScale = 1;
    this.lidarOn = false;
    this.settings = { ...SETTINGS };

    this.state = null;           // the latest snapshot from Python
    this.world = null;
    this.limits = null;
    this.model = 'kinematic';
    this.trail = [];             // [x, y]
    this.history = [];           // [time, speed, steer angle]
    this.speed = 1;              // simulated time / time asked for

    this._due = 0;
    this._last = null;
    this._stepping = false;
    this._singleSteps = 0;
    this._window = { wanted: 0, simulated: 0 };
  }

  async boot(sources) {
    this.sources = sources;
    const { python } = await this.client.boot(sources);
    return python;
  }

  /**
   * Build the simulation from scratch: on page load, or after Python was stopped.
   * limits: those set in the settings drawer, or {} to use car_config.py.
   */
  async start(files, model, limits = this.limits ?? {}) {
    const reply = await this._ask('start', { files, model, settings: { ...this.settings, limits } });
    this.started = Boolean(reply);
    return this._applied(reply, true);
  }

  /** Apply one kind of file. Returns true when it worked. */
  async apply(kind, files, model) {
    if (!this.started) return kind === 'car_config' ? this.start(files, model, {}) : this.start(files, model);
    const pick = (...names) => Object.fromEntries(names.map(name => [name, files[name]]));
    const [type, payload] = {
      code: ['apply_code', { files: pick('planner.py', 'controller.py', 'simulate_one_step.py') }],
      world: ['restart', { files: pick('world_config.py') }],
      car_config: ['apply_car_config', { source: files['car_config.py'] }],
      model: ['apply_model', { model, source: files['car_models.py'] }],
      everything: ['restart', { files, model }],
    }[kind];
    return this._applied(await this._ask(type, payload), type === 'restart');
  }

  async _applied(reply, restarted) {
    if (!reply) return false;
    if (restarted && reply.world) {
      this.trail = [];
      this.history = [];
      this._due = 0;
    }
    if (reply.error) {
      this._halt();
      this.on.error(reply.error);
      return false;
    }
    if (this.halted) this.setPaused(false);
    await this._refreshLidar();
    return true;
  }

  /** Start over with these files and every setting back to normal. */
  async startFresh(files, model) {
    this.settings = { ...SETTINGS };
    this.timeScale = 1;
    this.setPaused(false);
    return this.start(files, model, {});
  }

  /** settings: any of accel_force, friction, lidar_beams, lidar_range, limits */
  async set(settings) {
    const { limits, ...simple } = settings;
    Object.assign(this.settings, simple);
    if (!this.started) return;
    await this._ask('settings', { settings });
    await this._refreshLidar();
  }

  setLidar(on) {
    this.lidarOn = on;
    return this._refreshLidar();
  }

  randomWorld(settings) {
    return this._ask('random_world', { settings });
  }

  setPaused(paused) {
    this.paused = paused;
    this.halted = false;
    this._singleSteps = 0;
    this.on.change();
  }

  stepOnce() {
    if (!this.paused) this.setPaused(true);
    this._singleSteps++;
  }

  /** Call once per displayed frame. */
  tick(now) {
    const elapsed = this._last === null ? 0 : Math.min(0.25, (now - this._last) / 1000);
    this._last = now;
    if (this.paused || !this.started) {
      this._due = 0;
      this._window = { wanted: 0, simulated: 0 };
      this.speed = 1;
      if (this.started && this._singleSteps && !this._stepping) {
        this._singleSteps--;
        this._step(1);
      }
      return;
    }
    this._due += elapsed * this.timeScale;
    this._measure(elapsed * this.timeScale);

    // rounding, not flooring: a 60 Hz screen then gets exactly one step per frame
    const steps = Math.min(MAX_STEPS, Math.round(this._due / DT));
    if (steps > 0 && !this._stepping) this._step(steps);
  }

  async _step(count) {
    this._stepping = true;
    const reply = await this._ask('step', { count, manual: this.manual, lidar: this.lidarOn });
    this._stepping = false;
    if (!reply) return;

    for (const [time, speed, steer, x, y] of reply.samples) {
      this.history.push([time, speed, steer]);
      this.trail.push([x, y]);
    }
    if (this.trail.length > TRAIL_STEPS) this.trail.splice(0, this.trail.length - TRAIL_STEPS);
    if (this.history.length > HISTORY_S / DT) this.history.splice(0, this.history.length - HISTORY_S / DT);
    const simulated = reply.samples.length * DT;
    this._window.simulated += simulated;
    this._due = Math.min(MAX_BEHIND_S, this._due - simulated);
    if (reply.error) {
      this._halt();
      this.on.error(reply.error);
    }
  }

  /** While paused, no step brings new beams after a change. */
  async _refreshLidar() {
    if (this.lidarOn && this.paused && this.started && !this._stepping) await this._step(0);
  }

  /** Send a request and keep what it says about the world. Returns null if there was no answer. */
  async _ask(type, payload) {
    try {
      const reply = await this.client.request(type, payload);
      for (const name of ['state', 'world', 'limits', 'model']) {
        if (reply[name] !== undefined) this[name] = reply[name];
      }
      if (reply.world) this.on.change();
      return reply;
    } catch (error) {
      if (!(error instanceof Stopped)) log('err', error.message);
      return null;
    }
  }

  _halt() {
    this.setPaused(true);
    this.halted = true;
  }

  /** The worker is gone. Load a fresh one; the next Run starts the simulation again. */
  _stopped(reason) {
    this.started = false;
    this._halt();
    this.on.stopped(reason);
    if (reason === 'timeout') this.boot(this.sources).catch(() => log('err', 'Python did not restart. Reload the page.'));
  }

  _measure(wanted) {
    this._window.wanted += wanted;
    if (this._window.wanted < 1) return;
    this.speed = Math.min(1, this._window.simulated / this._window.wanted);
    this._window = { wanted: 0, simulated: 0 };
  }
}
