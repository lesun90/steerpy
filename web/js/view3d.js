// Decides whether there is a 3D view, loads it, and keeps it fast enough. The page works without it.
import { $, choose } from './dom.js';
import { onDrag } from './gestures.js';
import { log } from './console.js';
import { PHONE_PX } from './floating.js';

const CHOICE = 'steerpy.show3d';
const SLOW_FRAME_MS = 21;          // about 48 frames per second
const CHECK_FRAMES = 45;
const CHECK_MS = 1500;             // on a slow computer 45 frames would take too long
const BENCH_STEP_BACK = 1.5;       // so that the car, in the middle, has room between the cards

const sum = numbers => numbers.reduce((total, number) => total + number, 0);

export class View3D {
  constructor(player) {
    this.player = player;
    this.scene = null;
    this.frameTimes = [];
    this.last = 0;
    this.sinceLast = Infinity;
    this.every = 1;                // draw each frame, or only every second, third...

    const canvas = $('scene');
    canvas.addEventListener('webglcontextlost', event => {
      event.preventDefault();
      this._unavailable('The 3D view stopped. The top view still works.');
    });
    canvas.addEventListener('webglcontextrestored', () => this._showHint());
    onDrag($('stage'), {
      move: (dx, dy) => this.look(dx, dy),
      zoom: factor => this.zoom(factor),
    });
    $('camera').addEventListener('click', event => {
      const { camera } = event.target.dataset;
      if (!camera) return;
      this.scene?.setView(camera);
      choose($('camera'), button => button === event.target);
    });
  }

  /** The reader's choice in Settings. */
  get wanted() { return localStorage.getItem(CHOICE) !== 'off'; }

  setWanted(wanted) {
    if (wanted) localStorage.removeItem(CHOICE);
    else localStorage.setItem(CHOICE, 'off');
    this.load();
  }

  async load() {
    if (!this.wanted) {
      this._unavailable('The 3D view is off. Turn it on in Settings.');
      return;
    }
    if (!this.scene) {
      try {
        const { Scene3D } = await import('./scene3d.js');
        this.scene = new Scene3D($('scene'));
        if ($('app').dataset.look === 'bench' && innerWidth >= PHONE_PX) this.scene.stepBack = BENCH_STEP_BACK;
      } catch (error) {
        log('err', 'No 3D view: ' + error.message);
        this._unavailable('3D is not available here. The top view still works.');
        return;
      }
    }
    this.worldChanged();
    this._showHint();
  }

  worldChanged() {
    const { world, ground } = this.player;
    if (this.scene && ground) this.scene.setWorld(world, ground);
  }

  look(dx, dy) { this.scene?.look(dx, dy); }
  zoom(factor) { this.scene?.zoom(factor); }

  get visible() { return Boolean(this.scene) && !$('scene').hidden && $('bigView').hidden && $('scene').clientWidth > 0; }

  /** Call once per frame. */
  draw(now) {
    const passed = now - this.last;
    this.last = now;
    if (!this.visible || !this.player.state) return;
    this._keepFast(passed);
    if (++this.sinceLast < this.every) return;
    this.sinceLast = 0;
    const stage = $('stage').getBoundingClientRect(), canvas = $('scene').getBoundingClientRect();
    this.scene.draw(this.player, {
      left: stage.left - canvas.left, top: stage.top - canvas.top, width: stage.width, height: stage.height,
    });
  }

  /** Give up detail, and only then frames, when drawing takes too long. */
  _keepFast(passed) {
    this.frameTimes.push(passed);
    const times = this.frameTimes;
    if (times.length < CHECK_FRAMES && (times.length < 5 || sum(times) < CHECK_MS)) return;
    this.frameTimes = [];
    // the median: one long pause, as when the world is built or the tab was hidden, does not count
    if (times.sort((a, b) => a - b)[times.length >> 1] < SLOW_FRAME_MS) return;
    if (!this.scene.lowerQuality() && this.every < 4) this.every++;
  }

  _unavailable(text) {
    $('scene').hidden = true;
    $('stage').classList.add('flat');
    $('viewHint').textContent = text;
    for (const button of $('camera').children) button.disabled = true;
  }

  _showHint() {
    $('scene').hidden = false;
    $('stage').classList.remove('flat');
    $('viewHint').textContent = 'Drag to look around, scroll to zoom';
    for (const button of $('camera').children) button.disabled = false;
  }
}
