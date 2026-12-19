// The obstacles in the 3D view, in the look that world_config.py's obstacle_type names (see obstacle-looks.js).
// Every look stays inside the obstacle's rectangle, which is what the car crashes into.
import * as THREE from 'three';
import { mergeGeometries } from 'three/addons/utils/BufferGeometryUtils.js';
import { COLORS, DEFAULT_TYPE, PIECES, cells, drumColor } from './obstacle-looks.js';

const SINK_M = 0.05;      // a little into the ground, so that a slope shows no gap below

const material = (color, options = {}) => new THREE.MeshStandardMaterial({ color, flatShading: true, roughness: 0.95, ...options });
const makeRandom = seed => () => (seed = (seed * 16807) % 2147483647) / 2147483647;

/** All obstacles of a world, as a group: one mesh per color for each obstacle, which is little work to draw. */
export function makeObstacles({ obstacles, obstacle_type }, ground) {
  const build = LOOKS[obstacle_type] ?? LOOKS[DEFAULT_TYPE];
  const looks = new Looks();
  const group = new THREE.Group();
  obstacles.forEach(({ x, y, length, width, heading_deg }, n) => {
    const pile = new Pile(looks);
    build(pile, length, width, makeRandom(11 + n));
    const block = pile.build();
    block.position.set(x, y, ground.height(x, y) - SINK_M);
    block.rotation.z = heading_deg * Math.PI / 180;
    group.add(block);
  });
  return group;
}

/** The materials of one world, shared by its obstacles. */
class Looks {
  constructor() { this.made = new Map(); }

  get(color, options) {
    const key = color + JSON.stringify(options ?? {});
    if (!this.made.has(key)) this.made.set(key, material(color, options));
    return this.made.get(key);
  }

  get hazard() {
    this._hazard ??= new THREE.MeshStandardMaterial({ map: hazardTexture(), roughness: 0.8, flatShading: true });
    return this._hazard;
  }
}

/** The parts of one obstacle, in its own frame: x along its length, z up from the ground. */
class Pile {
  constructor(looks) {
    this.looks = looks;
    this.parts = new Map();
  }

  add(geometry, look, [x, y, z], turn = 0) {
    geometry.rotateZ(turn).translate(x, y, z);
    const baked = geometry.index ? geometry.toNonIndexed() : geometry;
    if (!look.map) baked.deleteAttribute('uv');
    if (!this.parts.has(look)) this.parts.set(look, []);
    this.parts.get(look).push(baked);
  }

  /** A box standing on z. */
  box(color, [x, y, z], [l, w, h], turn = 0) {
    this.add(new THREE.BoxGeometry(l, w, h).translate(0, 0, h / 2), this.looks.get(color), [x, y, z], turn);
  }

  build() {
    const block = new THREE.Group();
    for (const [look, geometries] of this.parts) {
      const mesh = new THREE.Mesh(mergeGeometries(geometries), look);
      mesh.castShadow = mesh.receiveShadow = true;
      block.add(mesh);
      for (const geometry of geometries) geometry.dispose();
    }
    return block;
  }
}

const LOOKS = {
  crates(pile, length, width, random) {
    for (const c of cells(length, width, PIECES.crates)) {
      const h = Math.min(1, Math.min(c.l, c.w) * 0.95);
      crate(pile, [c.x, c.y, 0], [c.l - 0.05, c.w - 0.05, h]);
      if (random() < 0.4) {
        const side = Math.min(c.l, c.w) * 0.72;
        crate(pile, [c.x + (random() - 0.5) * 0.1, c.y, h], [side, side, Math.min(h, side)], random() * 0.3);
      }
    }
  },

  concrete(pile, length, width) {
    for (const c of cells(length, width, PIECES.concrete)) {
      const h = 0.85, b = c.w / 2, l = c.l - 0.06;
      pile.add(alongX([[-b, 0], [b, 0], [b, 0.1], [b * 0.72, 0.3], [b * 0.36, h], [-b * 0.36, h], [-b * 0.72, 0.3], [-b, 0.1]], l, 0.02),
        pile.looks.get(COLORS.concrete), [c.x, c.y, 0]);
      const stripes = Math.max(1, Math.round(l / 0.5)), step = l / stripes;
      for (let k = 0; k < stripes; k++) {
        pile.box(k % 2 ? COLORS.white : COLORS.red, [c.x - l / 2 + (k + 0.5) * step, c.y, h], [step, b * 0.74, 0.07]);
      }
    }
  },

  plastic(pile, length, width) {
    for (const c of cells(length, width, PIECES.plastic)) {
      const h = 0.8, b = c.w / 2;
      const profile = [[-b, 0], [b, 0], [b, 0.12], [b * 0.62, 0.22], [b * 0.62, 0.55], [b * 0.4, h],
        [-b * 0.4, h], [-b * 0.62, 0.55], [-b * 0.62, 0.22], [-b, 0.12]];
      const color = (c.i + c.j) % 2 ? COLORS.white : COLORS.orange;
      pile.add(alongX(profile, c.l - 0.05, 0.03), pile.looks.get(color, { roughness: 0.55 }), [c.x, c.y, 0]);
    }
  },

  hay(pile, length, width) {
    const bottom = cells(length, width, PIECES.hay), h = 0.42;
    for (const c of bottom) bale(pile, [c.x, c.y, 0], [c.l - 0.04, c.w - 0.04, h]);
    // a second layer on every other row, over the joints, so it does not hang over the ends
    for (const c of bottom) if (c.i > 0 && c.j % 2 === 0) bale(pile, [c.x - c.l / 2, c.y, h], [c.l - 0.04, c.w - 0.04, h]);
  },

  tires(pile, length, width) {
    const layers = 3;
    cells(length, width, PIECES.tires).forEach((c, n) => {
      const r = Math.min(c.l, c.w) / 2 * 0.97, tube = r * 0.36;
      for (let k = 0; k < layers; k++) {
        const color = k < layers - 1 ? COLORS.tire : n % 2 ? COLORS.red : COLORS.white;
        const tire = new THREE.TorusGeometry(r - tube, tube, 6, 14).scale(1, 1, 1.25);
        pile.add(tire, pile.looks.get(color, { roughness: 0.9 }), [c.x, c.y, tube * 1.25 + k * tube * 2.4]);
      }
    });
  },

  drums(pile, length, width) {
    const h = 0.9;
    for (const c of cells(length, width, PIECES.drums)) {
      const r = Math.min(c.l, c.w) / 2 * 0.94;
      const drum = new THREE.CylinderGeometry(r, r, h, 12).rotateX(Math.PI / 2);
      pile.add(drum, pile.looks.get(drumColor(c), { roughness: 0.6 }), [c.x, c.y, h / 2]);
      for (const z of [0.3, 0.6]) {
        const rib = new THREE.CylinderGeometry(r * 1.03, r * 1.03, 0.04, 12).rotateX(Math.PI / 2);
        pile.add(rib, pile.looks.get(COLORS.rib, { roughness: 0.6 }), [c.x, c.y, z]);
      }
    }
  },

  striped(pile, length, width) {
    // the block reaches into the ground, as the old one did, and stands above the band
    pile.box(COLORS.pale, [0, 0, -0.3], [length, width, 1.15]);
    const band = new THREE.BoxGeometry(length + 0.04, width + 0.04, 0.3);
    const { position, uv } = band.attributes;
    for (let i = 0; i < uv.count; i++) {
      // stripes 0.6 m apart however long the side is
      uv.setXY(i, (position.getX(i) + position.getY(i)) * 1.6, position.getZ(i) * 3 + 0.5);
    }
    pile.add(band, pile.looks.hazard, [0, 0, 0.68]);
  },
};

function crate(pile, [x, y, z], [l, w, h], turn = 0) {
  const f = Math.min(0.07, l / 6, w / 6, h / 6);
  const at = (dx, dy, dz) => [x + dx * Math.cos(turn) - dy * Math.sin(turn), y + dx * Math.sin(turn) + dy * Math.cos(turn), z + dz];
  pile.box(COLORS.wood, at(0, 0, 0.01), [l - 0.04, w - 0.04, h - 0.02], turn);
  for (const side of [-1, 1]) {
    for (const level of [0, h - f]) {
      pile.box(COLORS.woodEdge, at(0, side * (w - f) / 2, level), [l, f, f], turn);
      pile.box(COLORS.woodEdge, at(side * (l - f) / 2, 0, level), [f, w, f], turn);
    }
    for (const other of [-1, 1]) pile.box(COLORS.woodEdge, at(side * (l - f) / 2, other * (w - f) / 2, 0), [f, f, h], turn);
  }
}

function bale(pile, [x, y, z], [l, w, h]) {
  pile.add(roundedBox(l, w, h, Math.min(0.06, l / 4, w / 4, h / 4)), pile.looks.get(COLORS.hay, { roughness: 1 }), [x, y, z + h / 2]);
  for (const f of [-0.25, 0.25]) pile.box(COLORS.twine, [x + f * l, y, z - 0.005], [0.035, w + 0.012, h + 0.012]);
}

/** A cross-section [[y, z], ...] pulled out along x over `length`, centered on x = 0. */
function alongX(profile, length, bevel) {
  const shape = new THREE.Shape(profile.map(([y, z]) => new THREE.Vector2(y, z)));
  const geometry = new THREE.ExtrudeGeometry(shape, {
    depth: length - 2 * bevel, bevelEnabled: true, bevelSize: bevel, bevelThickness: bevel, bevelOffset: -bevel, bevelSegments: 1,
  });
  geometry.translate(0, 0, -(length - 2 * bevel) / 2);
  // the shape's x becomes y, its y becomes z, and the extrusion's z becomes x
  return geometry.applyMatrix4(new THREE.Matrix4().set(0, 0, 1, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 1));
}

/** A box with rounded edges, centered on the origin. */
function roundedBox(l, w, h, r) {
  const a = l / 2 - r, c = h / 2 - r;
  const shape = new THREE.Shape();
  shape.moveTo(-a, -h / 2);
  shape.lineTo(a, -h / 2);
  shape.quadraticCurveTo(l / 2, -h / 2, l / 2, -c);
  shape.lineTo(l / 2, c);
  shape.quadraticCurveTo(l / 2, h / 2, a, h / 2);
  shape.lineTo(-a, h / 2);
  shape.quadraticCurveTo(-l / 2, h / 2, -l / 2, c);
  shape.lineTo(-l / 2, -c);
  shape.quadraticCurveTo(-l / 2, -h / 2, -a, -h / 2);
  const geometry = new THREE.ExtrudeGeometry(shape, {
    depth: w - 2 * r, bevelEnabled: true, bevelSize: r, bevelThickness: r, bevelOffset: -r * 0.99, bevelSegments: 2, curveSegments: 2,
  });
  geometry.translate(0, 0, -(w - 2 * r) / 2);
  return geometry.rotateX(Math.PI / 2);
}

/** Black and yellow diagonal stripes that repeat. */
function hazardTexture() {
  const canvas = document.createElement('canvas');
  canvas.width = canvas.height = 64;
  const ctx = canvas.getContext('2d');
  ctx.fillStyle = COLORS.hazard;
  ctx.fillRect(0, 0, 64, 64);
  ctx.fillStyle = COLORS.ink;
  for (const corner of [[[0, 0], [32, 0], [0, 32]], [[64, 0], [64, 32], [32, 64], [0, 64]]]) {
    ctx.beginPath();
    for (const [x, y] of corner) ctx.lineTo(x, y);
    ctx.fill();
  }
  const texture = new THREE.CanvasTexture(canvas);
  texture.colorSpace = THREE.SRGBColorSpace;
  texture.wrapS = texture.wrapT = THREE.RepeatWrapping;
  return texture;
}
