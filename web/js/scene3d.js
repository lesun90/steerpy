// The 3D picture: renderer, light, camera, and what moves with the car. Loaded only when 3D is wanted.
import * as THREE from 'three';
import { HAZE, makeLandscape, makeSky } from './landscape3d.js';
import { makeCar } from './car3d.js';
import { makeMovers } from './movers3d.js';
import { Ground } from './ground.js';
import { ShownPose } from './shown-pose.js';
import { drivenPart, isPlanned, mixSpeedColor, speedChange } from './planned.js';

const RADIANS = Math.PI / 180;
const FIELD_OF_VIEW = 32;
const LOOK_AHEAD_M = 2;           // the camera aims this far past the car, at the usual zoom
// how long the camera takes to swing round after the car: about how far behind it stays in a steady turn
const TURN_LAG_S = 0.35;
const HEIGHT_LAG_S = 0.13, CALM_HEIGHT_LAG_S = 0.8;   // the camera rises and sinks with the body this slowly
const MAX_FRAME_S = 0.1;
const VIEWS = {                    // seen from: degrees around the car, degrees up, meters away
  chase: { around: 144, up: 13, away: 12.5 },
  side: { around: 90, up: 5, away: 10 },
};
// from best to fastest: pixels per CSS pixel, and the size of the shadow picture
const QUALITY = [[2, 2048], [1.25, 1024], [1, 1024], [0.75, 0], [0.5, 0]];
const PLANNED_POINTS = 400;         // of the planner's line, at most
const PLANNED_HALF_M = 0.3;         // half the width of its strip on the ground
const PLANNED_FADE_M = 1.5;         // it fades out over its last meters
const PLANNED_OPACITY = 0.85;
const PLANNED_STEADY = [0.16, 0.56, 0.96];   // blue where the speed holds, as on the page; green and red from planned.js
const PUFFS = 36;
const DUST_FULL_MPS = 5, DUST_MAX = 2;     // the dust grows with the speed: its usual size at 5 m/s, at most twice that
const TRACK_POINTS = 300;
const WHEEL_SIDE_M = 0.86, REAR_M = 1.4, MARK_M = 0.11;

/** Throws when the browser has no WebGL. */
export class Scene3D {
  constructor(canvas) {
    this.canvas = canvas;
    this.calm = matchMedia('(prefers-reduced-motion: reduce)');
    this.renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
    this.renderer.shadowMap.type = THREE.PCFShadowMap;
    this.renderer.toneMapping = THREE.NeutralToneMapping;
    this.maxTexture = Math.min(innerWidth < 700 ? 2048 : 4096, this.renderer.capabilities.maxTextureSize);

    this.scene = new THREE.Scene();
    this.scene.fog = new THREE.Fog(HAZE, 45, 420);
    this.scene.add(new THREE.HemisphereLight(0xdcebf5, 0xcfa587, 1.95));
    this.sun = new THREE.DirectionalLight(0xffeacb, 2.5);
    this.sun.shadow.radius = 4;
    this.sun.shadow.normalBias = 0.03;
    Object.assign(this.sun.shadow.camera, { left: -12, right: 12, top: 12, bottom: -12, near: 1, far: 60 });
    this.sky = makeSky();
    this.car = makeCar();
    this.ghost = null;             // made when a run before is shown for the first time
    this.scene.add(this.sun, this.sun.target, this.sky, this.car.root);
    this._addPlannedStrip();
    this._addDust();
    this._addTracks();

    this.eye = new THREE.PerspectiveCamera(FIELD_OF_VIEW, 1, 0.1, 1200);
    this.eye.up.set(0, 0, 1);
    this.target = new THREE.Vector3();
    this.heading = null;           // the camera follows the car's heading with a delay
    this.turning = 0;              // and how fast it turns, in degrees per second
    this.height = 0;
    this.last = 0;                 // when the last frame was drawn, in milliseconds
    this.shown = new ShownPose();  // the car between the simulation's answers
    this.view = { ...VIEWS.chase, zoom: 1 };
    this.stepBack = 1;             // times the usual distance: more, where cards stand over the picture
    this.level = 0;
    this._useQuality();
  }

  setView(name) { this.view = { ...VIEWS[name], zoom: 1 }; }

  look(dx, dy) {
    this.view.around -= dx * 0.35;
    this.view.up = THREE.MathUtils.clamp(this.view.up + dy * 0.25, 2, 86);
  }

  zoom(factor) { this.view.zoom = THREE.MathUtils.clamp(this.view.zoom / factor, 0.45, 5); }

  /** One step faster and plainer. Returns false when there is nothing left to give up. */
  lowerQuality() {
    if (this.level === QUALITY.length - 1) return false;
    this.level++;
    this._useQuality();
    return true;
  }

  _useQuality() {
    const [pixels, shadow] = QUALITY[this.level];
    this.renderer.setPixelRatio(Math.min(pixels, devicePixelRatio));
    this.renderer.shadowMap.enabled = this.sun.castShadow = shadow > 0;
    if (shadow) {
      this.sun.shadow.mapSize.set(shadow, shadow);
      this.sun.shadow.map?.dispose();
      this.sun.shadow.map = null;
    }
    this.size = null;
    this.scene.traverse(({ material }) => { if (material) material.needsUpdate = true; });
  }

  setWorld(world, data) {
    if (this.landscape) {
      this.scene.remove(this.landscape.group, this.movers.group);
      this.landscape.dispose();
      this.movers.dispose();
    }
    this.ground = new Ground(data);
    this.world = world;
    this.landscape = makeLandscape(world, this.ground, data, {
      textureSize: this.maxTexture,
      anisotropy: Math.min(8, this.renderer.capabilities.getMaxAnisotropy()),
    });
    this.movers = makeMovers(world, this.ground);
    this.scene.add(this.landscape.group, this.movers.group);
    this.heading = null;
    this.shown.reset();
    this.size = null;
    this.trailEnd = null;
    this.plannedKey = null;
  }

  /** frame: where the car should appear, as {left, top, width, height} inside the canvas, in CSS pixels. */
  draw(player, frame) {
    const { limits, trail } = player;
    const { clientWidth: width, clientHeight: height } = this.canvas;
    if (!this.landscape || !width || !frame.width) return;
    if (this.size !== `${width} ${height}`) {
      this.size = `${width} ${height}`;
      this.renderer.setSize(width, height, false);
      this.landscape.lineMaterial.resolution.set(width, height);
    }
    const now = performance.now();
    const seconds = this.last ? Math.min(MAX_FRAME_S, (now - this.last) / 1000) : 0;
    this.last = now;
    // the car and the movers a moment back, so that they move smoothly when Python answers in bursts
    const { behind, ...pose } = this.shown.update(player, seconds);
    const state = { ...player.state, ...pose };
    this.car.update(state, limits);
    this._placeGhost(player.ghostAt(player.state.time - behind), state, limits);
    this.movers.update(state.movers.map(([x, y, heading, speed, walked]) => {
      const back = speed * behind;
      return [x - back * Math.cos(heading * RADIANS), y - back * Math.sin(heading * RADIANS), heading, speed, walked - back];
    }));
    this._placeCamera(state, frame, width, height, seconds);
    this._placePlannedStrip(state);
    this._placeTracks(trail);
    this._placeDust(state, trail);
    this.renderer.render(this.scene, this.eye);
  }

  /** seconds: since the last frame. */
  _placeCamera(state, frame, width, height, seconds) {
    const { eye, target, view } = this;
    if (this.heading === null) [this.heading, this.turning] = [state.heading_deg, 0];
    // a spring, not a fixed share of the gap each frame: the steps arrive unevenly, and the camera's
    // turning then still speeds up and slows down smoothly, which matters most in a curve
    const gap = ((state.heading_deg - this.heading + 180) % 360 + 360) % 360 - 180;
    [this.heading, this.turning] = follow(this.heading, this.turning, this.heading + gap, TURN_LAG_S, seconds);
    // without the bouncing of the body; with reduced motion, almost level
    const keep = Math.exp(-seconds / (this.calm.matches ? CALM_HEIGHT_LAG_S : HEIGHT_LAG_S));
    this.height = state.body.height + (this.height - state.body.height) * keep;

    const around = (this.heading + view.around) * RADIANS, up = view.up * RADIANS;
    const away = view.away * view.zoom * this.stepBack * Math.max(1, 1.15 * Math.min(1.5, frame.height / frame.width));
    // aim a little past the car, straight away from the camera: the car stays in the middle from left to
    // right and sits lower in the picture, with more of the road ahead above it
    const ahead = LOOK_AHEAD_M * view.zoom * this.stepBack;
    target.set(state.x - ahead * Math.cos(around), state.y - ahead * Math.sin(around), this.height + 1.25);
    eye.position.set(
      target.x + away * Math.cos(up) * Math.cos(around),
      target.y + away * Math.cos(up) * Math.sin(around),
      target.z + away * Math.sin(up),
    );
    eye.position.z = Math.max(eye.position.z, this.ground.height(eye.position.x, eye.position.y) + 0.35);
    eye.lookAt(target);

    // the canvas is larger than the free space between the panels: center the car in that space
    eye.aspect = width / height;
    eye.fov = 2 * Math.atan(Math.tan(FIELD_OF_VIEW / 2 * RADIANS) * height / frame.height) / RADIANS;
    eye.setViewOffset(width, height, width / 2 - frame.left - frame.width / 2, height / 2 - frame.top - frame.height / 2, width, height);

    this.sky.position.set(eye.position.x, eye.position.y, 0);
    this.sun.position.set(state.x - 13, state.y + 11, this.height + 17);
    this.sun.target.position.set(state.x, state.y, this.height);
  }

  /** The run before, driving along at its own time. at: from Player.ghostAt(). */
  _placeGhost(at, state, limits) {
    if (at && !this.ghost) {
      this.ghost = makeCar(true);
      this.scene.add(this.ghost.root);
    }
    if (!this.ghost) return;
    this.ghost.root.visible = Boolean(at);
    if (!at) return;
    // it sits on its springs as our car does, on the ground where it is
    this.ghost.update({ ...state, ...at, front_wheels_deg: [0, 0, 0, 0], wheel_spin: at.speed * state.time / 0.42 }, limits);
    this.ghost.root.position.z = this.ground.height(at.x, at.y) - this.ground.height(state.x, state.y);
  }

  _instances(geometry, material, count) {
    const mesh = new THREE.InstancedMesh(geometry, material, count);
    mesh.frustumCulled = false;
    this.scene.add(mesh);
    return mesh;
  }

  // ---- the planner's line, as a strip on the ground

  _addPlannedStrip() {
    const vertices = PLANNED_POINTS * 6;
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute('position', new THREE.BufferAttribute(new Float32Array(vertices * 3), 3));
    geometry.setAttribute('color', new THREE.BufferAttribute(new Float32Array(vertices * 4), 4));
    geometry.setDrawRange(0, 0);
    // its colors as they are: no tone mapping, which would dull them
    const look = new THREE.MeshBasicMaterial({ vertexColors: true, transparent: true, depthWrite: false, side: THREE.DoubleSide, toneMapped: false });
    this.planned = new THREE.Mesh(geometry, look);
    this.planned.frustumCulled = false;
    this.planned.renderOrder = 1;                  // over the tire marks
    this.scene.add(this.planned);
  }

  /**
   * A strip along the planner's line, its color running from red (slowing down) through blue to green
   * (speeding up). It ends where the plan stands still for good.
   */
  _placePlannedStrip({ lines }) {
    const points = drivenPart((lines.find(isPlanned)?.points ?? []).slice(0, PLANNED_POINTS));
    const key = points.length && `${points.length} ${points[0]} ${points.at(-1)}`;
    if (this.plannedKey === key) return;          // the planner changes its line ten times a second
    this.plannedKey = key;
    let along = 0;
    // each point gets two edges, across the direction from the point before to the point after
    const edges = points.map(([x, y], i) => {
      const [x0, y0] = points[Math.max(0, i - 1)], [x1, y1] = points[Math.min(points.length - 1, i + 1)];
      const length = Math.hypot(x1 - x0, y1 - y0) || 1;
      const across = [-(y1 - y0) / length * PLANNED_HALF_M, (x1 - x0) / length * PLANNED_HALF_M];
      if (i) along += Math.hypot(x - points[i - 1][0], y - points[i - 1][1]);
      return { along, sides: [-1, 1].map(side => {
        const ex = x + side * across[0], ey = y + side * across[1];
        return [ex, ey, this.ground.height(ex, ey) + 0.05];
      }) };
    });
    // the same colors as the top view: given as on the page, kept by three.js without the conversion
    const linear = ([r, g, b]) => new THREE.Color().setRGB(r, g, b, THREE.SRGBColorSpace).toArray();
    const colors = points.map((_, i) => [
      ...linear(mixSpeedColor(PLANNED_STEADY, speedChange(points, i))),
      PLANNED_OPACITY * Math.min(1, (along - edges[i].along) / PLANNED_FADE_M),
    ]);
    const { position, color } = this.planned.geometry.attributes;
    let at = 0;
    for (let i = 1; i < points.length; i++) {
      const [a, b] = edges[i - 1].sides, [c, d] = edges[i].sides;
      for (const [[x, y, z], k] of [[a, i - 1], [b, i - 1], [c, i], [c, i], [b, i - 1], [d, i]]) {
        position.setXYZ(at, x, y, z);
        color.setXYZW(at++, ...colors[k]);
      }
    }
    this.planned.geometry.setDrawRange(0, at);
    position.needsUpdate = color.needsUpdate = true;
  }

  // ---- dust behind the rear wheels

  _addDust() {
    const look = new THREE.MeshStandardMaterial({ color: 0xead2b8, flatShading: true, roughness: 0.95, transparent: true, opacity: 0.42, depthWrite: false });
    this.puffs = this._instances(new THREE.IcosahedronGeometry(1, 1), look, PUFFS);
  }

  _placeDust({ speed, time }, trail) {
    const amount = Math.min(DUST_MAX, Math.abs(speed) / DUST_FULL_MPS);      // 0 standing still, 1 at 5 m/s
    this.puffs.visible = !this.calm.matches && amount > 0.1 && trail.length > 12;
    if (!this.puffs.visible) return;
    const matrix = new THREE.Matrix4(), turn = new THREE.Quaternion(), angles = new THREE.Euler();
    const position = new THREE.Vector3(), scale = new THREE.Vector3();
    const grow = this.world.terrain === 'bumpy' ? 1.3 : 0.9;
    for (let i = 0; i < PUFFS; i++) {
      const age = (time * 0.9 + i * 0.618) % 1;
      const [x0, y0, heading] = trail[trail.length - 1 - Math.floor(age * 10)];
      const c = Math.cos(heading * RADIANS), s = Math.sin(heading * RADIANS);
      const side = (i % 2 ? 1 : -1) * WHEEL_SIDE_M + Math.sin(i * 12.9) * 0.25;
      const x = x0 - 1.75 * c - side * s, y = y0 - 1.75 * s + side * c;
      const size = (0.07 + 0.24 * age) * Math.min(1, (1 - age) * 2.5) * grow * amount;
      position.set(x, y, this.ground.height(x, y) + 0.1 + age * 0.5 * Math.min(1.5, amount));
      this.puffs.setMatrixAt(i, matrix.compose(position, turn.setFromEuler(angles.set(i, age * 2, 0)), scale.set(size, size, size * 0.85)));
    }
    this.puffs.instanceMatrix.needsUpdate = true;
  }

  // ---- tire marks

  _addTracks() {
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute('position', new THREE.BufferAttribute(new Float32Array(TRACK_POINTS * 36), 3));
    geometry.setDrawRange(0, 0);
    const look = new THREE.MeshBasicMaterial({ color: 0x7a5239, transparent: true, opacity: 0.42, depthWrite: false, side: THREE.DoubleSide });
    this.tracks = new THREE.Mesh(geometry, look);
    this.tracks.frustumCulled = false;
    this.scene.add(this.tracks);
  }

  _placeTracks(trail) {
    if (this.trailEnd === trail.at(-1)) return;      // the trail grows ten times per second, not every frame
    this.trailEnd = trail.at(-1);
    const { position } = this.tracks.geometry.attributes;
    const edges = trail.slice(-TRACK_POINTS).map(([x0, y0, heading]) => {
      const c = Math.cos(heading * RADIANS), s = Math.sin(heading * RADIANS);
      return [-WHEEL_SIDE_M - MARK_M, -WHEEL_SIDE_M + MARK_M, WHEEL_SIDE_M - MARK_M, WHEEL_SIDE_M + MARK_M].map(side => {
        const x = x0 - REAR_M * c - side * s, y = y0 - REAR_M * s + side * c;
        return [x, y, this.ground.height(x, y) + 0.025];
      });
    });
    let at = 0;
    for (let i = 1; i < edges.length; i++) {
      for (const k of [0, 2]) {
        const [a, b, c, d] = [edges[i - 1][k], edges[i - 1][k + 1], edges[i][k], edges[i][k + 1]];
        for (const [x, y, z] of [a, b, c, c, b, d]) position.setXYZ(at++, x, y, z);
      }
    }
    this.tracks.geometry.setDrawRange(0, at);
    position.needsUpdate = true;
  }
}

/**
 * One frame of a critically damped spring: value moves toward goal, staying about lag seconds behind it
 * when the goal moves steadily, and never overshoots. Returns [value, rate].
 */
function follow(value, rate, goal, lag, seconds) {
  const stiffness = 2 / lag, x = stiffness * seconds;
  const fade = 1 / (1 + x + 0.48 * x * x + 0.235 * x * x * x);   // about exp(-x)
  const away = value - goal, push = (rate + stiffness * away) * seconds;
  return [goal + (away + push) * fade, (rate - stiffness * push) * fade];
}
