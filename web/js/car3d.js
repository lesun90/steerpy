// A boxy low-poly 4x4 with solid axles and open coil springs. Python says where everything is.
import * as THREE from 'three';
import { mergeGeometries } from 'three/addons/utils/BufferGeometryUtils.js';

// the size this model was drawn at; another car_config.py stretches it
const WHEELBASE = 2.8;
const WIDTH = 2;
const TRACK = 0.43;               // wheel to center line, as a share of the width (see suspension.py)
const WHEEL_RADIUS = 0.42;
const WHEEL_WIDTH = 0.32;
const TRAVEL = 0.24;              // how far a wheel moves before the spring would leave the body
const RADIANS = Math.PI / 180;

const material = (color, options = {}) => new THREE.MeshStandardMaterial({ color, flatShading: true, roughness: 0.78, ...options });
const vector = (x, y, z) => new THREE.Vector3(x, y, z);

function solid(geometry, look) {
  const mesh = new THREE.Mesh(geometry, look);
  mesh.castShadow = mesh.receiveShadow = true;
  return mesh;
}

/** One mesh per material instead of one per part: far less work for a phone. */
function fuse(group) {
  const parts = new Map();
  group.updateMatrixWorld(true);
  group.traverse(({ isMesh, geometry, material: look, matrixWorld }) => {
    if (!isMesh) return;
    const baked = geometry.index ? geometry.toNonIndexed() : geometry.clone();
    baked.deleteAttribute('uv');
    parts.set(look, [...(parts.get(look) ?? []), baked.applyMatrix4(matrixWorld)]);
  });
  const fused = new THREE.Group();
  for (const [look, geometries] of parts) fused.add(solid(mergeGeometries(geometries), look));
  return fused;
}

/** A side profile, pulled out to `width`. A small bevel lets the edges catch the sun. */
function profile(points, width, look, bevel = 0.035) {
  const geometry = new THREE.ExtrudeGeometry(new THREE.Shape(points.map(point => new THREE.Vector2(...point))), {
    depth: width - 2 * bevel, bevelEnabled: bevel > 0, bevelSize: bevel, bevelOffset: -bevel, bevelThickness: bevel, bevelSegments: 1,
  });
  geometry.rotateX(Math.PI / 2);
  geometry.translate(0, width / 2 - bevel, 0);
  return solid(geometry, look);
}

function box([x, y, z], [length, width, height], look, bevel = 0.02) {
  const a = length / 2, b = height / 2;
  const mesh = profile([[-a, -b], [-a, b], [a, b], [a, -b]], width, look, Math.min(bevel, length / 3, height / 3, width / 3));
  mesh.position.set(x, y, z);
  return mesh;
}

/** A rod of length 1 along z, for link() to stretch. */
function rod(radius, look) {
  const geometry = new THREE.CylinderGeometry(radius, radius, 1, 8);
  geometry.rotateX(Math.PI / 2);
  geometry.translate(0, 0, 0.5);
  return solid(geometry, look);
}

function quad(a, b, c, d, look) {
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute('position', new THREE.Float32BufferAttribute([...a, ...b, ...c, ...a, ...c, ...d], 3));
  geometry.computeVertexNormals();
  return new THREE.Mesh(geometry, look);
}

function lamp([x, y, z], radius, looks) {
  const group = new THREE.Group();
  for (const [size, depth, look] of [[radius * 1.22, 0.07, looks.black], [radius, 0.09, looks.lamp]]) {
    const geometry = new THREE.CylinderGeometry(size, size, depth, 12);
    geometry.rotateZ(Math.PI / 2);
    group.add(solid(geometry, look));
  }
  group.position.set(x, y, z);
  return group;
}

function makeWheel(looks) {
  const wheel = new THREE.Group();
  const tire = [new THREE.CylinderGeometry(WHEEL_RADIUS - 0.05, WHEEL_RADIUS - 0.05, WHEEL_WIDTH, 18)];
  for (let i = 0; i < 12; i++) {
    for (const side of [-1, 1]) {
      const block = new THREE.BoxGeometry(0.12, WHEEL_WIDTH * 0.46, 0.08);
      block.translate(0, side * WHEEL_WIDTH * 0.27, WHEEL_RADIUS - 0.045);
      block.rotateY((i + (side > 0 ? 0.5 : 0)) * Math.PI / 6);
      tire.push(block);
    }
  }
  wheel.add(solid(mergeGeometries(tire.map(part => part.toNonIndexed())), looks.tire));
  for (const side of [-1, 1]) {
    const rim = new THREE.CylinderGeometry(0.21, 0.23, 0.02, 12);
    const hub = new THREE.CylinderGeometry(0.075, 0.075, 0.05, 6);
    rim.translate(0, side * WHEEL_WIDTH / 2, 0);
    hub.translate(0, side * (WHEEL_WIDTH / 2 + 0.015), 0);
    const holes = Array.from({ length: 5 }, (_, i) => {
      const hole = new THREE.BoxGeometry(0.07, 0.02, 0.09);
      hole.translate(0, side * (WHEEL_WIDTH / 2 + 0.008), 0.145);
      hole.rotateY(i * Math.PI * 2 / 5);
      return hole.toNonIndexed();
    });
    wheel.add(solid(rim, looks.rim), solid(hub, looks.steel), solid(mergeGeometries(holes), looks.black));
  }
  return fuse(wheel);
}

function makeBody(looks) {
  const { paint, black, glass, tail } = looks;
  const body = new THREE.Group();
  // the lower body, with both wheel arches cut out
  body.add(profile([
    [-2.0, 0.84], [-2.0, 1.36], [0.72, 1.36], [1.98, 1.29], [2.0, 0.86], [1.94, 0.86], [1.74, 1.14], [1.06, 1.14],
    [0.8, 0.74], [-0.8, 0.74], [-1.06, 1.14], [-1.74, 1.14], [-1.94, 0.84],
  ], 1.5, paint));
  body.add(box([0, 0, 0.9], [3.5, 0.72, 0.3], black));
  body.add(profile([[-1.98, 1.34], [-1.92, 2.0], [0.22, 2.0], [0.62, 1.34]], 1.4, paint));      // cabin
  body.add(box([-0.84, 0, 2.02], [2.2, 1.46, 0.07], black), box([1.3, 0, 1.345], [1.0, 0.8, 0.05], paint));

  for (const side of [-1, 1]) {
    const y = side * 0.706;
    for (const [a, b, c, d] of [[-0.28, 0.46, 0.19, -0.28], [-1.06, -0.4, -0.4, -1.06], [-1.84, -1.18, -1.18, -1.8]]) {
      body.add(quad([a, y, 1.43], [b, y, 1.43], [c, y, 1.9], [d, y, 1.9], glass));
    }
    for (const x of [1.4, -1.4]) {
      const flare = [[-0.62, 0.8], [-0.4, 1.2], [0.4, 1.2], [0.62, 0.8], [0.54, 0.8], [0.34, 1.13], [-0.34, 1.13], [-0.54, 0.8]];
      const mesh = profile(flare.map(([a, b]) => [a + x, b]), 0.24, black, 0.015);
      mesh.position.y = side * 0.82;
      body.add(mesh);
    }
    body.add(
      box([0, side * 0.8, 0.76], [1.56, 0.16, 0.08], black),             // sill
      lamp([2.02, side * 0.5, 1.1], 0.12, looks),
      box([-2.02, side * 0.62, 1.12], [0.05, 0.12, 0.22], tail),
      box([0.5, side * 0.8, 1.5], [0.08, 0.16, 0.14], black),            // mirror
      box([-0.84, side * 0.64, 2.16], [2.1, 0.05, 0.05], black, 0.01),   // roof rack
    );
    for (const x of [-1.8, -0.84, 0.12]) body.add(box([x, side * 0.64, 2.1], [0.06, 0.05, 0.12], black, 0.01));
  }
  body.add(quad([0.585, -0.58, 1.43], [0.585, 0.58, 1.43], [0.295, 0.56, 1.91], [0.295, -0.56, 1.91], glass));
  body.add(quad([-1.985, -0.5, 1.5], [-1.985, 0.5, 1.5], [-1.945, 0.5, 1.9], [-1.945, -0.5, 1.9], glass));
  for (const x of [-1.88, -1.36, -0.84, -0.32, 0.2]) body.add(box([x, 0, 2.16], [0.05, 1.3, 0.05], black, 0.01));
  for (const y of [-0.45, -0.15, 0.15, 0.45]) body.add(lamp([0.27, y, 2.2], 0.085, looks));
  // grille and bumpers
  body.add(box([2.0, 0, 1.1], [0.05, 0.66, 0.24], black), box([2.12, 0, 0.84], [0.2, 1.5, 0.17], black), box([-2.1, 0, 0.84], [0.18, 1.5, 0.15], black));

  const spare = makeWheel(looks);
  spare.rotation.z = Math.PI / 2;
  spare.scale.set(0.86, 0.8, 0.86);
  spare.position.set(-2.2, 0, 1.32);
  body.add(spare);
  return fuse(body);
}

class Helix extends THREE.Curve {
  getPoint(t) {
    const angle = t * Math.PI * 10;
    return vector(Math.cos(angle) * 0.085, Math.sin(angle) * 0.085, t);
  }
}

const UP = vector(0, 0, 1);
const along = vector(0, 0, 0);

/** Stretch a part of length 1 from one point to another. */
function link(part, from, to) {
  along.subVectors(to, from);
  const length = along.length();
  part.position.copy(from);
  part.quaternion.setFromUnitVectors(UP, along.multiplyScalar(1 / length));
  part.scale.z = length;
}

/** pale: the ghost of a run before, see-through and without a shadow. */
export function makeCar(pale = false) {
  const looks = {
    paint: material(0xc9502e, { roughness: 0.55 }),
    black: material(0x25272b),
    tire: material(0x1d1f22, { roughness: 0.95 }),
    rim: material(0x55585d, { roughness: 0.5 }),
    glass: material(0x2c3b47, { roughness: 0.25, side: THREE.DoubleSide }),
    spring: material(0xf2b632, { roughness: 0.5 }),
    steel: material(0xa9adb0, { roughness: 0.4 }),
    lamp: material(0xfff3d2, { emissive: 0xffe2a0, emissiveIntensity: 0.55 }),
    tail: material(0xf08a24, { emissive: 0xd8481a, emissiveIntensity: 0.4 }),
  };
  if (pale) {
    for (const look of Object.values(looks)) {
      look.color.lerp(new THREE.Color(0xffffff), 0.55);
      look.emissive.set(0x000000);
      Object.assign(look, { transparent: true, opacity: 0.42, depthWrite: true });
    }
  }
  const root = new THREE.Group(), body = makeBody(looks);
  root.add(body);

  const coil = new THREE.TubeGeometry(new Helix(), 90, 0.022, 5);
  // front left, front right, rear left, rear right: the order Python uses
  const wheels = [[1, 1], [1, -1], [-1, 1], [-1, -1]].map(([front, left]) => {
    const steer = new THREE.Group(), spin = makeWheel(looks);
    steer.add(spin);
    const shock = rod(0.04, looks.steel), spring = solid(coil, looks.spring), arm = rod(0.035, looks.black);
    root.add(steer, shock, spring, arm);
    return { front, left, steer, spin, shock, spring, arm, height: 0 };
  });
  const axles = [0, 2].map(first => {
    const tube = rod(0.055, looks.black), gears = solid(new THREE.IcosahedronGeometry(0.15, 0), looks.black);
    root.add(tube, gears);
    return { pair: wheels.slice(first, first + 2), tube, gears };
  });

  const onBody = (x, y, z) => vector(x, y, z).applyMatrix4(body.matrix);

  /** state and limits: as Python sent them. */
  function update(state, { wheelbase, width }) {
    const x = wheelbase / 2, y = width * TRACK;
    root.position.set(state.x, state.y, 0);
    root.rotation.z = state.heading_deg * RADIANS;
    body.position.z = state.body.height;
    body.rotation.set(state.body.roll_deg * RADIANS, -state.body.pitch_deg * RADIANS, 0, 'ZYX');
    body.scale.set(wheelbase / WHEELBASE, width / WIDTH, 1);
    body.updateMatrix();

    wheels.forEach((wheel, i) => {
      const { front, left, steer, spin, shock, spring, arm } = wheel;
      // points on the body are in the size the model was drawn at
      const bodyX = front * WHEELBASE / 2, bodyY = left * WIDTH * TRACK;
      const rest = onBody(bodyX, bodyY, WHEEL_RADIUS).z;
      const z = wheel.height = Math.max(rest - TRAVEL, Math.min(rest + TRAVEL, state.wheel_ground[i] + WHEEL_RADIUS));
      steer.position.set(front * x, left * y, z);
      steer.rotation.z = front > 0 ? -state.front_wheels_deg[i] * RADIANS : 0;
      spin.rotation.y = state.wheel_spin;
      const top = onBody(bodyX - front * 0.12, left * 0.56, 1.2);
      const bottom = vector(front * x, left * y * 0.674, z);
      link(shock, bottom, top);
      link(spring, bottom.clone().lerp(top, 0.14), top);
      link(arm, vector(front * x, left * y * 0.488, z - 0.03), onBody(bodyX - front * 0.85, left * 0.36, 0.8));
    });
    for (const { pair: [a, b], tube, gears } of axles) {
      link(tube, vector(a.front * x, y, a.height), vector(b.front * x, -y, b.height));
      gears.position.set(a.front * x, 0, (a.height + b.height) / 2);
    }
  }
  if (pale) root.traverse(part => { part.castShadow = part.receiveShadow = false; });
  return { root, update };
}
