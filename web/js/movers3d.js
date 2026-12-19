// The moving obstacles in the 3D view: another car (a low sedan, so that it does not look like the ego
// car) and pedestrians who walk. Each stays inside its rectangle, which is what the car crashes into.
import * as THREE from 'three';
import { MOVER_COLORS, legSwing, pick } from './mover-looks.js';

const RADIANS = Math.PI / 180;
const CAR = { length: 4.5, width: 1.9 };     // the size the sedan is drawn at; others stretch it
const WHEEL_RADIUS = 0.33;
const PERSON = { length: 0.5, width: 0.7 };  // and the pedestrian
const HIP_M = 0.88, SHOULDER_M = 1.42;
const LEG_SWING = 0.45, ARM_SWING = 0.4;      // radians, at full stride

const material = (color, options = {}) => new THREE.MeshStandardMaterial({ color, flatShading: true, roughness: 0.7, ...options });

/** All moving obstacles of a world. update(movers) puts them where state.movers says. */
export function makeMovers(world, ground) {
  const group = new THREE.Group();
  const looks = new Map();
  const look = (color, options) => {
    const key = color + JSON.stringify(options ?? {});
    if (!looks.has(key)) looks.set(key, material(color, options));
    return looks.get(key);
  };
  const parts = world.moving_obstacles.map((mover, n) => {
    const part = mover.kind === 'pedestrian' ? makePerson(look, n) : makeSedan(look, n);
    part.root.scale.set(mover.length / part.size.length, mover.width / part.size.width, 1);
    part.root.visible = false;
    group.add(part.root);
    return part;
  });

  /** movers: [x, y, heading_deg, speed, walked] each. Until the simulation of this world says where they are, they hide. */
  function update(movers) {
    parts.forEach((part, i) => { part.root.visible = Boolean(movers[i]); });
    movers.forEach(([x, y, heading, speed, walked], i) => {
      const part = parts[i];
      if (!part) return;
      part.root.position.set(x, y, ground.height(x, y));
      part.root.rotation.z = heading * RADIANS;
      part.move(walked, speed);
    });
  }

  function dispose() {
    group.traverse(({ geometry }) => geometry?.dispose());
    for (const each of looks.values()) each.dispose();
  }
  return { group, update, dispose };
}

function solid(geometry, look) {
  const mesh = new THREE.Mesh(geometry, look);
  mesh.castShadow = mesh.receiveShadow = true;
  return mesh;
}

/** A side profile [[x, z], ...], pulled out across to `width`, centered on y = 0. */
function profile(points, width, look) {
  const geometry = new THREE.ExtrudeGeometry(new THREE.Shape(points.map(([x, z]) => new THREE.Vector2(x, z))), {
    depth: width, bevelEnabled: false,
  });
  geometry.rotateX(Math.PI / 2);
  geometry.translate(0, width / 2, 0);
  return solid(geometry, look);
}

function box([x, y, z], [l, w, h], look) {
  const mesh = solid(new THREE.BoxGeometry(l, w, h), look);
  mesh.position.set(x, y, z);
  return mesh;
}

function makeSedan(look, n) {
  const paint = look(pick(MOVER_COLORS.car, n), { roughness: 0.45 });
  const black = look('#25272b'), glass = look('#2c3b47', { roughness: 0.2 });
  const root = new THREE.Group();
  root.add(profile([[-2.2, 0.3], [2.2, 0.3], [2.25, 0.62], [2.05, 0.8], [0.95, 0.88], [-1.7, 0.92], [-2.25, 0.86]], 1.8, paint));
  root.add(profile([[0.95, 0.87], [0.38, 1.36], [-0.95, 1.4], [-1.7, 0.91]], 1.56, glass));
  root.add(profile([[0.3, 1.34], [0.42, 1.37], [-0.9, 1.43], [-1.0, 1.4]], 1.6, paint));     // roof
  for (const side of [-1, 1]) {
    root.add(box([2.24, side * 0.6, 0.62], [0.04, 0.3, 0.12], look('#fff3d2', { emissive: '#ffe2a0', emissiveIntensity: 0.5 })));
    root.add(box([-2.24, side * 0.62, 0.72], [0.04, 0.32, 0.12], look('#c4322a', { emissive: '#a01810', emissiveIntensity: 0.4 })));
  }
  root.add(box([2.2, 0, 0.36], [0.14, 1.82, 0.14], black), box([-2.2, 0, 0.36], [0.14, 1.82, 0.14], black));

  const tire = new THREE.CylinderGeometry(WHEEL_RADIUS, WHEEL_RADIUS, 0.24, 14);
  const rim = new THREE.CylinderGeometry(0.17, 0.17, 0.26, 8);
  const wheels = [];
  for (const along of [1.38, -1.38]) {
    for (const side of [-1, 1]) {
      const wheel = new THREE.Group();
      wheel.add(solid(tire, black), solid(rim, look('#9a9da1', { roughness: 0.4 })));
      wheel.position.set(along, side * 0.8, WHEEL_RADIUS);
      root.add(wheel);
      wheels.push(wheel);
    }
  }
  return {
    root, size: CAR,
    move(walked) { for (const wheel of wheels) wheel.rotation.y = walked / WHEEL_RADIUS; },
  };
}

function makePerson(look, n) {
  const skin = look(pick(MOVER_COLORS.skin, n * 2 + 1));
  const shirt = look(pick(MOVER_COLORS.shirt, n)), trousers = look(pick(MOVER_COLORS.trousers, n));
  const root = new THREE.Group();
  // the body, facing +x, 0.7 m across at the shoulders
  root.add(box([0, 0, (HIP_M + SHOULDER_M + 0.06) / 2], [0.24, 0.44, SHOULDER_M + 0.06 - HIP_M], shirt));
  root.add(box([0, 0, HIP_M - 0.03], [0.22, 0.38, 0.1], trousers));
  const head = solid(new THREE.IcosahedronGeometry(0.115, 1), skin);
  head.position.set(0.01, 0, 1.63);
  const hair = solid(new THREE.SphereGeometry(0.122, 10, 6, 0, 2 * Math.PI, 0, Math.PI / 2), look(MOVER_COLORS.hair));
  hair.position.set(-0.01, 0, 1.65);
  root.add(head, hair);

  /** A limb that hangs from a joint at height z and swings about it. */
  const limb = (y, z, length, thickness, cloth, hand) => {
    const joint = new THREE.Group();
    joint.position.set(0, y, z);
    joint.add(solid(new THREE.BoxGeometry(thickness, thickness, length).translate(0, 0, -length / 2), cloth));
    const end = box([hand ? 0 : 0.05, 0, -length - 0.04], hand ? [0.08, 0.08, 0.1] : [0.24, 0.11, 0.07], hand ? skin : look('#2a2b29'));
    joint.add(end);
    root.add(joint);
    return joint;
  };
  const legs = [-1, 1].map(side => limb(side * 0.11, HIP_M, HIP_M - 0.08, 0.15, trousers, false));
  const arms = [-1, 1].map(side => limb(side * 0.29, SHOULDER_M, 0.6, 0.1, shirt, true));
  return {
    root, size: PERSON,
    move(walked, speed) {
      const swing = legSwing(walked, speed);
      legs.forEach((leg, i) => { leg.rotation.y = (i ? -1 : 1) * swing * LEG_SWING; });
      arms.forEach((arm, i) => { arm.rotation.y = (i ? 1 : -1) * swing * ARM_SWING; });
    },
  };
}
