// The small top view, which follows the car. Drag to look around, scroll or pinch to zoom; let go and it
// glides back to the car, at the zoom chosen. A double click goes back to the usual zoom. A post can ask for the
// whole road instead: then it stands still, and only zooms out for a car that leaves the picture.
import { $, clamp } from './dom.js';
import { drawTopView, fitCamera } from './topview.js';
import { onDrag } from './gestures.js';

const SHOWS_M = 24;             // across the shorter side, at the usual zoom
const ZOOM = [0.2, 6];          // from 5 times as much ground to 6 times closer
const BACK_S = 0.12;            // gliding back: the time to cover about two thirds of the way
const ROAD_BORDER_M = 10;       // around the whole road
const AHEAD_SHARE = 0.25;       // the middle of the view is this share of SHOWS_M ahead of the car

export class FollowView {
  constructor(player) {
    this.player = player;
    this.canvas = $('topCanvas');
    this.offset = [0, 0];        // meters from the car to the middle of the view
    this.zoom = 1;
    this.wholeRoad = false;
    this.held = false;           // a pointer is down
    this.scale = 0;              // pixels per meter, at the last frame
    this.last = 0;
    this.calm = matchMedia('(prefers-reduced-motion: reduce)');
    const area = this.canvas.parentElement;
    onDrag(area, {
      start: () => { this.held = true; },
      end: () => { this.held = false; },
      move: (dx, dy) => {
        if (!this.scale) return;
        this.offset[0] -= dx / this.scale;
        this.offset[1] += dy / this.scale;
      },
      zoom: (factor, x, y) => this._zoom(factor, x, y),
    });
    area.addEventListener('dblclick', () => { this.zoom = 1; });
  }

  /** Call once per frame. now: milliseconds, as requestAnimationFrame gives it. */
  draw(now) {
    const { state } = this.player;
    const seconds = this.last ? Math.min(0.25, (now - this.last) / 1000) : 0;
    this.last = now;
    if (!this.held) {
      const keep = this.calm.matches ? 0 : Math.exp(-seconds / BACK_S);
      this.offset = this.offset.map(meters => (Math.abs(meters * keep) * this.scale < 0.3 ? 0 : meters * keep));
    }
    const camera = this.wholeRoad ? this._roadCamera() : this._carCamera(state);
    this.scale = camera.scale;
    drawTopView(this.canvas, this.player, { ...camera, x: camera.x + this.offset[0], y: camera.y + this.offset[1] });
  }

  /** The middle a little ahead of the car, the way it heads: what the planner sees is there. */
  _carCamera({ x, y, heading_deg }) {
    const ahead = AHEAD_SHARE * SHOWS_M / this.zoom, heading = heading_deg * Math.PI / 180;
    return {
      x: x + ahead * Math.cos(heading),
      y: y + ahead * Math.sin(heading),
      scale: Math.min(this.canvas.clientWidth, this.canvas.clientHeight) / SHOWS_M * this.zoom,
    };
  }

  /** All of the road, and all that the car drove. */
  _roadCamera() {
    const { state, world, trail } = this.player;
    const camera = fitCamera([...world.path, ...trail, [state.x, state.y]], this.canvas.clientWidth, this.canvas.clientHeight, ROAD_BORDER_M);
    return { ...camera, scale: camera.scale * this.zoom };
  }

  /**
   * Scrolling zooms on the car. Pinching, or scrolling while dragging, keeps the ground under the
   * pointer in place, until the view glides back.
   */
  _zoom(factor, x, y) {
    const [before, zoom] = [this.scale, this.zoom];
    this.zoom = clamp(zoom * factor, ...ZOOM);
    if (!this.held || !before) return;
    const after = before * this.zoom / zoom;
    const box = this.canvas.getBoundingClientRect();
    const [px, py] = [x - box.left - box.width / 2, y - box.top - box.height / 2];
    this.offset[0] += px / before - px / after;
    this.offset[1] -= py / before - py / after;
    this.scale = after;
  }
}
