// When to show the car, between the simulation's answers. A slow planner makes Python answer in bursts,
// such as six steps at once, a few times a second: drawn as they come, the car and the camera behind it
// jump. This keeps its own clock instead, running smoothly at the simulation's pace about one burst
// behind it, and finds where the car was at that time among the steps.
const RADIANS = Math.PI / 180;
const SETTLE_S = 0.4;          // the clock is pulled toward where it should be this slowly
const AVERAGE_S = 0.6;         // the pace and the size of a burst, averaged over about this long
const JUMP_S = 0.3;            // further off than this at the simulation's pace, as after a restart or a long frame, it jumps
const MAX_AHEAD_S = 0.06;      // when a burst is late, the car goes on along its arc at most this long

export class ShownPose {
  constructor() { this.reset(); }

  /** pace: simulated seconds per second, as far as known: in a fast forward, starting from 1 it would fall behind and jump. */
  reset(pace = 1) {
    this.time = null;            // simulated seconds being shown
    this.latest = null;          // the simulated time of the last answer
    this.since = 0;              // seconds since it came
    this.burst = 0;              // simulated seconds per answer
    this.pace = pace;
  }

  /**
   * Call once per drawn frame. player: as Player has it, with poses [[time, x, y, heading_deg], ...];
   * seconds: since the last frame. Returns {x, y, heading_deg, behind}: behind is how many simulated
   * seconds the pose is before player.state.
   */
  update({ state, poses, paused, started, timeScale }, seconds) {
    const latest = state.time;
    if (this.time === null || paused || !started || !poses.length || Math.abs(latest - this.time) > JUMP_S * Math.max(1, timeScale) + this.burst) {
      this.reset(timeScale);
      this.time = this.latest = latest;
      return { x: state.x, y: state.y, heading_deg: state.heading_deg, behind: 0 };
    }
    if (latest !== this.latest) {
      const share = 1 - Math.exp(-Math.max(seconds, this.since) / AVERAGE_S);
      const burst = latest - this.latest;
      this.burst += (burst - this.burst) * share;
      if (this.since > 0) this.pace += (Math.min(4, burst / this.since) - this.pace) * share;
      this.latest = latest;
      this.since = 0;
    }
    this.since += seconds;

    // where the simulation is by now, guessed, less one burst: almost always between two steps it gave
    const goal = latest + this.since * this.pace - this.burst;
    this.time += seconds * this.pace;
    this.time += (goal - this.time) * (1 - Math.exp(-seconds / SETTLE_S));
    this.time = Math.min(this.time, latest + MAX_AHEAD_S);
    return { ...poseAt(poses, this.time, state), behind: latest - this.time };
  }
}

/**
 * The car's pose at this simulated time: between the two steps around it, or along its arc past the last.
 * When the steps do not end where the car is, as after the car was put somewhere else, where it is.
 */
function poseAt(poses, time, state) {
  const last = poses.length - 1;
  if (last < 0 || poses[last][0] !== state.time) return { x: state.x, y: state.y, heading_deg: state.heading_deg };
  let i = last;
  while (i > 0 && poses[i - 1][0] >= time) i--;
  const [t1, x1, y1, h1] = poses[i];
  if (i === last && time > t1 && last > 0) {
    const [t0, x0, y0, h0] = poses[last - 1];
    const dt = t1 - t0, ahead = time - t1;
    const turn = turnBetween(h0, h1) / dt, speed = Math.hypot(x1 - x0, y1 - y0) / dt;
    const forward = Math.sign(Math.cos(Math.atan2(y1 - y0, x1 - x0) - h1 * RADIANS)) || 1;
    const middle = (h1 + turn * ahead / 2) * RADIANS;
    return {
      x: x1 + forward * speed * ahead * Math.cos(middle),
      y: y1 + forward * speed * ahead * Math.sin(middle),
      heading_deg: h1 + turn * ahead,
    };
  }
  if (i === 0 || time >= t1) return { x: x1, y: y1, heading_deg: h1 };
  const [t0, x0, y0, h0] = poses[i - 1];
  const share = (time - t0) / (t1 - t0);
  return { x: x0 + (x1 - x0) * share, y: y0 + (y1 - y0) * share, heading_deg: h0 + turnBetween(h0, h1) * share };
}

/** From one heading to another, in degrees, the short way round. */
function turnBetween(from, to) { return ((to - from + 180) % 360 + 360) % 360 - 180; }
