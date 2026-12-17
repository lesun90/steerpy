// The camera over the world: zoom, pan, follow, and where the mouse points.
import { $, clamp } from './dom.js';

const PX_PER_M = 10;
const ZOOM_MIN = 0.5;
const ZOOM_MAX = 2.5;
const ZOOM_STEP = 0.1;

const canvas = $('sim');

export const view = {
  width: 0, height: 0,          // of the canvas, in CSS pixels
  zoom: 1,
  panX: 0, panY: 0,             // pixels
  follow: false,
  carX: 0, carY: 0,
  mouse: null,                  // {x, y} in pixels, or null when outside

  get pxPerM() { return PX_PER_M * this.zoom; },

  /** Where the world's (0, 0) is on the canvas. */
  get origin() {
    const x = this.width / 2 + this.panX, y = this.height / 2 + this.panY;
    return this.follow ? { x: x - this.carX * this.pxPerM, y: y + this.carY * this.pxPerM } : { x, y };
  },

  get mouseWorld() {
    if (!this.mouse) return null;
    const { x, y } = this.origin;
    return { x: (this.mouse.x - x) / this.pxPerM, y: (y - this.mouse.y) / this.pxPerM };
  },

  setZoom(zoom) {
    this.zoom = clamp(Math.round(zoom / ZOOM_STEP) * ZOOM_STEP, ZOOM_MIN, ZOOM_MAX);
    $('zoomScale').value = $('zoomScaleVal').textContent = this.zoom.toFixed(1);
  },

  stepZoom(direction) { this.setZoom(this.zoom + direction * ZOOM_STEP); },

  setFollow(follow) {
    // leaving follow mode keeps the camera where it is
    this.panX = follow ? 0 : -this.carX * this.pxPerM;
    this.panY = follow ? 0 : this.carY * this.pxPerM;
    this.follow = follow;
    const button = $('btnViewMode');
    button.innerHTML = follow ? '🚗 <span>View: Follow</span>' : '🧭 <span>View: Free</span>';
    button.title = follow ? 'Switch to free view' : 'Switch to car follow view';
  },
};

export function initView() {
  new ResizeObserver(() => {
    const { width, height } = canvas.getBoundingClientRect();
    view.width = width;
    view.height = height;
    canvas.width = Math.floor(width * devicePixelRatio);
    canvas.height = Math.floor(height * devicePixelRatio);
  }).observe(canvas);

  canvas.addEventListener('wheel', event => {
    event.preventDefault();
    view.stepZoom(event.deltaY < 0 ? 1 : -1);
  }, { passive: false });

  let panning = false;
  canvas.addEventListener('mousedown', event => {
    if (event.button !== 0 || view.follow) return;
    panning = true;
    event.preventDefault();
  });
  window.addEventListener('mousemove', event => {
    const { left, top } = canvas.getBoundingClientRect();
    const x = event.clientX - left, y = event.clientY - top;
    view.mouse = x >= 0 && y >= 0 && x <= view.width && y <= view.height ? { x, y } : null;
    if (panning) {
      view.panX += event.movementX;
      view.panY += event.movementY;
    }
  });
  canvas.addEventListener('mouseleave', () => { view.mouse = null; });
  window.addEventListener('mouseup', () => { panning = false; });
  window.addEventListener('blur', () => { panning = false; view.mouse = null; });

  $('btnViewMode').addEventListener('click', () => view.setFollow(!view.follow));
  $('btnZoomIn').addEventListener('click', () => view.stepZoom(1));
  $('btnZoomOut').addEventListener('click', () => view.stepZoom(-1));
  $('zoomScale').addEventListener('change', event => view.setZoom(Number(event.target.value) || view.zoom));
}
