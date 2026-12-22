// Runs the simulation: the clock, pause, applying code, and the data the screen draws.
import { SimClient, Stopped } from './sim-client.js';
import { MODEL_FILE } from './reader-files.js';
import { log } from './console.js';

export const DT = 1 / 100;
const MAX_STEPS = 16;          // per request
const MAX_BEHIND_S = 0.1;      // when Python cannot keep up, run slower instead of catching up
const MAX_FRAME_S = 0.25;
const TRAIL_EVERY = 10;        // steps
const TRAIL_POINTS = 700;
const POSES_S = 2;             // of the car's pose at every step, for drawing it between answers
const SETTINGS = { accel_force: 12, friction: 0.16, lidar_beams: 72, lidar_range: 22 };
const BEHAVIOR = ['planner.py', 'controller.py', 'simulate_one_step.py'];

export const HISTORY_S = 20;
const RECORD_S = 120;          // of each run, to compare the next one with
const GHOST_FROM_M = 1.5;     // closer than this to our car, the run before would only blur it
const SHORT_RUN_S = 1;         // too short to compare with, such as a second press of Restart run

export class Player {
  /** on: {change(), error({file, line, message}), stopped(reason), progress(share), world()} */
  constructor(on) {
    this.on = on;
    this.client = new SimClient({
      log,
      stopped: reason => this._stopped(reason),
      progress: share => on.progress(share),
    });
    this.started = false;        // the worker holds a simulation
    this.paused = false;
    this.problem = null;         // why it is stopped: 'error', 'timeout', 'crash', or null
    this.manual = null;          // [accel, steer] while the reader drives
    this.timeScale = 1;
    this.lidarOn = false;
    this.settings = { ...SETTINGS };
    this.customized = false;     // a setting was changed by hand

    this.state = null;           // the latest snapshot from Python
    this.world = null;
    this.ground = null;          // for drawing: {grid, features, scenery, patches: Map}
    this.limits = null;
    this.model = 'kinematic';
    this.trail = [];             // [x, y, heading], ten per second
    this.poses = [];             // [time, x, y, heading], every step of the last POSES_S seconds
    this.history = [];           // [time, speed, steer angle, target speed or null, x, y, heading]
    this.record = [];            // the same, from the start of this run
    this.before = null;          // the record of the run before this one
    this.trailBefore = [];       // and its trail
    this.ghost = false;          // show where that run was at this time of its own
    this.speed = 1;              // simulated time / time asked for
    this.stepMs = 0;             // what one step takes Python

    this._applied = null;        // {files, model} that the simulation is running
    this._due = 0;
    this._last = null;
    this._late = false;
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
   * limits: those set in Settings, or {} to use car_config.py.
   */
  async start(files, model, limits = this.limits ?? {}) {
    const reply = await this._ask('start', { files, model, settings: { ...this.settings, limits } });
    this.started = Boolean(reply);
    if (!reply) return false;
    this._newRun();
    if (!this._accept(reply)) {
      this._applied = null;      // SteerPy's own file runs in place of the broken one
      return false;
    }
    this._applied = { files: { ...files }, model };
    this.on.change();
    return true;
  }

  /**
   * Use this code from now on. The car stays where it is, unless the world changed or
   * restart is true: then everything starts over. Returns true when all of it worked.
   */
  async run(files, model, { restart = false } = {}) {
    if (!this.started || !this._applied) return this.start(files, model);
    const pick = names => Object.fromEntries(names.map(name => [name, files[name]]));
    const now = this._applied;
    const changed = name => files[name] !== now.files[name];

    if (changed('car_config.py')) {
      if (!this._accept(await this._ask('apply_car_config', { source: files['car_config.py'] }))) return false;
      Object.assign(now.files, pick(['car_config.py']));
    }
    if (restart || changed('world_config.py')) {
      if (!this._accept(await this._ask('restart', { files, model }))) return false;
      this._newRun();
      this._applied = { files: { ...files }, model };
      this.on.change();          // the Track card follows the world file that runs
      return true;
    }
    if (model !== now.model || changed(MODEL_FILE)) {
      if (!this._accept(await this._ask('apply_model', { model, source: files[MODEL_FILE] }))) return false;
      Object.assign(now.files, pick([MODEL_FILE]));
      now.model = model;
    }
    if (!this._accept(await this._ask('apply_code', { files: pick(BEHAVIOR) }))) return false;
    Object.assign(now.files, pick(BEHAVIOR));
    return true;
  }

  /** Start over with these files and every setting back to normal. */
  async startFresh(files, model) {
    this.settings = { ...SETTINGS };
    this.timeScale = 1;
    this.customized = false;
    this.setPaused(false);
    const worked = await this.start(files, model, {});
    this.forgetBefore();
    return worked;
  }

  /** settings: any of accel_force, friction, lidar_beams, lidar_range, limits */
  async set(settings) {
    const { limits, ...simple } = settings;
    Object.assign(this.settings, simple);
    this.customized = true;
    if (this.started) await this._ask('settings', { settings });
    await this._refreshLidar();
    this.on.change();
  }

  setTimeScale(scale) {
    this.timeScale = scale;
    this.customized = true;
    this.on.change();
  }

  setLidar(on) {
    this.lidarOn = on;
    return this._refreshLidar();
  }

  /** {source, summary}, or null */
  randomWorld(settings) { return this._ask('random_world', { settings }); }

  /** The text of a world file with other waypoints, terrain or obstacles. Null after an error. */
  async editWorld(source, changes) {
    const reply = await this._ask('edit_world', { source, ...changes });
    if (reply?.error) this.on.error(reply.error);
    return reply?.source ?? null;
  }

  /** {path, tightest_turn, car_turn} for these waypoints, or null */
  previewPath(waypoints) { return this._ask('preview_path', { waypoints }); }

  /** The text of a file that the simulation runs now, or undefined. */
  ranFile(name) { return this._applied?.files[name]; }

  /** { waypoints, obstacles } of a world file, or null. Obstacles are [x, y, length, width, heading]. */
  trackOf(source) { return this._ask('track', { source }); }

  /** Paused, and the step that was on its way has arrived: the state stays as it is. */
  get still() { return this.paused && !this._stepping && !this._singleSteps; }

  setPaused(paused) {
    this.paused = paused;
    this.problem = null;
    this._singleSteps = 0;
    this.on.change();
  }

  /** The run before at this time since its start, as {x, y, heading_deg, speed}, or null when there is none to show. */
  ghostAt(time) {
    const row = this.ghost && this.before?.[Math.round(time / DT) - 1];
    if (!row || Math.hypot(row[4] - this.state.x, row[5] - this.state.y) < GHOST_FROM_M) return null;
    return { x: row[4], y: row[5], heading_deg: row[6], speed: row[1] };
  }

  /** The next run has nothing to be compared with. */
  forgetBefore() {
    this.before = null;
    this.trailBefore = [];
  }

  stepOnce() {
    if (!this.paused) this.setPaused(true);
    this._singleSteps++;
  }

  /** Call once per displayed frame. */
  tick(now) {
    const passed = this._last === null ? 0 : (now - this._last) / 1000;
    const elapsed = Math.min(MAX_FRAME_S, passed);
    this._last = now;
    // one long frame means that the page was held up or hidden: do not catch up, or blame the reader's code
    const late = passed > MAX_FRAME_S;
    if (late && !this._late) this._restartClock();
    this._late = late;
    if (this.paused || !this.started) {
      this._restartClock();
      if (this.started && this._singleSteps && !this._stepping) {
        this._singleSteps--;
        this._step(1);
      }
      return;
    }
    this._due += elapsed * this.timeScale;
    this._measure(elapsed * this.timeScale);

    // rounding, not flooring: a 60 Hz screen then gets one or two steps per frame, never none
    const steps = Math.min(MAX_STEPS, Math.round(this._due / DT));
    if (steps > 0 && !this._stepping) this._step(steps);
  }

  /** Check an answer to applied code. Returns false when the code has a mistake. */
  _accept(reply) {
    if (!reply) return false;
    if (reply.error) {
      this._stop('error');
      this.on.error(reply.error);
      return false;
    }
    if (this.problem) this.setPaused(false);
    this._refreshLidar();
    return true;
  }

  _newRun() {
    if (this.record.length * DT >= SHORT_RUN_S) [this.before, this.trailBefore] = [this.record, this.trail];
    this.trail = [];
    this.poses = [];
    this.history = [];
    this.record = [];
    this._due = 0;
  }

  async _step(count) {
    this._stepping = true;
    this._asked = performance.now();
    const reply = await this._ask('step', { count, manual: this.manual, lidar: this.lidarOn });
    this._stepping = false;
    if (!reply) return;

    for (const [time, speed, steer, target, x, y, heading] of reply.samples) {
      const row = [time, speed, steer, target, x, y, heading];
      this.history.push(row);
      if (time <= RECORD_S) this.record.push(row);
      if (Math.round(time / DT) % TRAIL_EVERY === 0) this.trail.push([x, y, heading]);
      this.poses.push([time, x, y, heading]);
    }
    if (this.poses.length > POSES_S / DT) this.poses.splice(0, this.poses.length - POSES_S / DT);
    if (this.trail.length > TRAIL_POINTS) this.trail.splice(0, this.trail.length - TRAIL_POINTS);
    const extra = this.history.length - HISTORY_S / DT - 1;
    if (extra > 0) this.history.splice(0, extra);
    const simulated = reply.samples.length * DT;
    this._window.simulated += simulated;
    this._due = Math.min(MAX_BEHIND_S, this._due - simulated);
    if (simulated) this.stepMs = reply.step_ms;
    if (reply.error) {
      this._stop('error');
      this.on.error(reply.error);
    }
  }

  /** While paused, no step brings new beams after a change. */
  async _refreshLidar() {
    if (this.lidarOn && this.paused && this.started && !this._stepping) await this._step(0);
  }

  /** Send a request and keep what it says about the car and the world. Returns null if there was no answer. */
  async _ask(type, payload) {
    try {
      const reply = await this.client.request(type, payload);
      for (const name of ['state', 'limits', 'model']) {
        if (reply[name] !== undefined) this[name] = reply[name];
      }
      if (reply.world) this._setWorld(reply.world);
      if (reply.limits) this.on.change();
      return reply;
    } catch (error) {
      if (!(error instanceof Stopped)) log('err', error.message);
      return null;
    }
  }

  _setWorld(world) {
    const same = this.ground && JSON.stringify(world) === JSON.stringify(this.world);
    if (same) return;
    this.world = world;
    this.ground = null;
    this._loadGround(world);
  }

  /** Heights arrive in parts, between steps. */
  async _loadGround(world) {
    const ground = { patches: new Map() };
    for (let start = 0; start !== null;) {
      const reply = await this._ask('ground', { start });
      if (!reply || this.world !== world) return;
      if (reply.grid) Object.assign(ground, { grid: reply.grid, features: reply.features, scenery: reply.scenery });
      for (const [cell, heights] of reply.patches) ground.patches.set(cell, heights);
      start = reply.next;
    }
    this.ground = ground;
    this.on.world();
    this._restartClock();        // the time this took says nothing about the reader's code
  }

  _stop(problem) {
    this.setPaused(true);
    this.problem = problem;
    this.on.change();
  }

  /** The worker is gone. Load a fresh one; the next Run starts the simulation again. */
  _stopped(reason) {
    this.started = false;
    this._applied = null;
    this._stepping = false;
    this._stop(reason === 'timeout' ? 'timeout' : 'crash');
    this.on.stopped(reason);
    if (reason === 'timeout') this.boot(this.sources).catch(() => log('err', 'Python did not restart. Reload the page.'));
  }

  _restartClock() {
    this._due = 0;
    this._window = { wanted: 0, simulated: 0 };
    this.speed = 1;
  }

  _measure(wanted) {
    this._window.wanted += wanted;
    if (this._window.wanted < 1) return;
    this.speed = Math.min(1, this._window.simulated / this._window.wanted);
    // a step that is still running has no measured time yet
    if (this._stepping) this.stepMs = Math.max(this.stepMs, performance.now() - this._asked);
    this._window = { wanted: 0, simulated: 0 };
  }
}
