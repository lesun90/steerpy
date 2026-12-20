// The low-poly desert: sky, mesas, ground with the road and crosswalks, path line, rocks, cacti and obstacles.
// Everything here is for looks. Heights come from Python through Ground.
import * as THREE from 'three';
import { mergeGeometries } from 'three/addons/utils/BufferGeometryUtils.js';
import { Line2 } from 'three/addons/lines/Line2.js';
import { LineGeometry } from 'three/addons/lines/LineGeometry.js';
import { LineMaterial } from 'three/addons/lines/LineMaterial.js';
import { makeObstacles } from './obstacles3d.js';
import { ZEBRA_BAR_M, zebraBars } from './zebra.js';

export const HAZE = 0xe6d3bf;
const SKY = 0x86b3cc;
const RIM_M = [60, 170, 420];     // the ground continues this far past the grid, towards the horizon
const MAX_PIXELS_PER_M = 24;
const UP = new THREE.Vector3(0, 0, 1);
const ROCK_COLORS = [0xb57658, 0xc48c6b, 0xa5684c, 0xcb9c7b];

const material = (color, options = {}) => new THREE.MeshStandardMaterial({ color, flatShading: true, roughness: 0.95, ...options });
/** The same sequence every time, so the desert does not change between visits. */
const makeRandom = seed => () => (seed = (seed * 16807) % 2147483647) / 2147483647;

function paint(geometry, hex) {
  const color = new THREE.Color(hex), { count } = geometry.attributes.position;
  const colors = new Float32Array(count * 3);
  for (let i = 0; i < count; i++) color.toArray(colors, i * 3);
  geometry.setAttribute('color', new THREE.BufferAttribute(colors, 3));
  return geometry;
}

export function makeSky() {
  const geometry = new THREE.SphereGeometry(650, 24, 16);
  geometry.rotateX(Math.PI / 2);
  const { position } = geometry.attributes;
  const low = new THREE.Color(HAZE), high = new THREE.Color(SKY), color = new THREE.Color(), colors = [];
  for (let i = 0; i < position.count; i++) {
    color.lerpColors(low, high, THREE.MathUtils.clamp(position.getZ(i) / 650 * 3.2, 0, 1)).toArray(colors, i * 3);
  }
  geometry.setAttribute('color', new THREE.Float32BufferAttribute(colors, 3));
  return new THREE.Mesh(geometry, new THREE.MeshBasicMaterial({
    vertexColors: true, side: THREE.BackSide, fog: false, depthWrite: false, toneMapped: false,
  }));
}

/** Banded hills in a ring that starts `clear` meters from the middle. */
function makeMesas(clear) {
  const random = makeRandom(11), parts = [];
  const bands = [0xb87558, 0xcf9a77, 0xbf8163, 0xd8ab8a, 0xb06c51];
  for (let i = 0; i < 26; i++) {
    const angle = i / 26 * Math.PI * 2 + random() * 0.16;
    const distance = clear + random() * 190, radius = 14 + random() * 26, height = 12 + random() * 30;
    const sides = 8 + Math.floor(random() * 4);
    const outline = Array.from({ length: sides }, (_, k) => [k / sides * Math.PI * 2, 0.72 + random() * 0.42]);
    const [x, y] = [Math.cos(angle) * distance, Math.sin(angle) * distance];
    const layers = 3 + Math.floor(random() * 3), thickness = (height + 4) / layers;
    for (let layer = 0; layer < layers; layer++) {
      const size = radius * (1 - layer * 0.085);
      const shape = new THREE.Shape(outline.map(([t, r]) => new THREE.Vector2(Math.cos(t) * r * size, Math.sin(t) * r * size * 0.8)));
      const geometry = new THREE.ExtrudeGeometry(shape, { depth: thickness, bevelEnabled: false });
      geometry.translate(x, y, -4 + layer * thickness);
      parts.push(paint(geometry, bands[(layer + i) % bands.length]));
    }
    const foot = new THREE.ConeGeometry(radius * 1.55, 9, sides, 1);
    foot.rotateX(Math.PI / 2);
    foot.translate(x, y, 1);
    parts.push(paint(foot.toNonIndexed(), 0xcfa27c));
  }
  return new THREE.Mesh(mergeGeometries(parts), material(0xffffff, { vertexColors: true }));
}

function cactusGeometry() {
  const trunk = (radius, height, x, z) => {
    const geometry = new THREE.CylinderGeometry(radius * 0.86, radius, height, 7);
    geometry.rotateX(Math.PI / 2);
    return geometry.translate(x, 0, z + height / 2).toNonIndexed();
  };
  const branch = (radius, length, x, z) => {
    const geometry = new THREE.CylinderGeometry(radius, radius, length, 7);
    geometry.rotateZ(Math.PI / 2);
    return geometry.translate(x, 0, z).toNonIndexed();
  };
  return mergeGeometries([
    trunk(0.2, 2.5, 0, 0), branch(0.12, 0.6, 0.36, 1.05), trunk(0.13, 0.85, 0.62, 0.98),
    branch(0.11, 0.5, -0.32, 1.45), trunk(0.12, 0.6, -0.54, 1.38),
  ]);
}

function rockGeometry() {
  const geometry = new THREE.IcosahedronGeometry(1, 1), { position } = geometry.attributes;
  for (let i = 0; i < position.count; i++) {
    const x = position.getX(i), y = position.getY(i), z = position.getZ(i);
    const dent = 1 + 0.2 * Math.sin(x * 7 + y * 5) * Math.cos(z * 6 + x * 3);
    position.setXYZ(i, x * dent, y * dent, z * dent);
  }
  geometry.computeVertexNormals();
  return geometry;
}

/** One mesh for the whole grid, its fine patches, and a rim out to the horizon. */
function groundGeometry(ground) {
  const { x0, y0, spacing, columns, rows } = ground.grid;
  const { steps, patches } = ground;
  const places = (start, count) => [
    ...RIM_M.map(far => start - far).reverse(),
    ...Array.from({ length: count }, (_, i) => start + i * spacing),
    ...RIM_M.map(far => start + (count - 1) * spacing + far),
  ];
  const xs = places(x0, columns), ys = places(y0, rows);
  const [width, height] = [(columns - 1) * spacing, (rows - 1) * spacing];
  const positions = [], normals = [], uvs = [], triangles = [];
  const normal = new THREE.Vector3();
  const REACH = 0.4;              // slope is measured this far around a point
  const flatness = (x, y) => {    // 1 on the grid, 0 at the horizon
    const outside = Math.max(x0 - x, x - x0 - width, y0 - y, y - y0 - height, 0);
    return 1 - Math.min(1, outside / RIM_M[1]);
  };
  const add = (x, y, z = ground.height(x, y) * flatness(x, y)) => {
    normal.set(
      ground.height(x - REACH, y) - ground.height(x + REACH, y),
      ground.height(x, y - REACH) - ground.height(x, y + REACH),
      2 * REACH,
    ).normalize();
    positions.push(x, y, z);
    normals.push(normal.x, normal.y, normal.z);
    uvs.push((x - x0) / width, (y - y0) / height);
    return positions.length / 3 - 1;
  };
  const square = (a, b, c, d) => triangles.push(a, b, d, a, d, c);

  for (const y of ys) for (const x of xs) add(x, y);
  const rim = RIM_M.length;
  for (let j = 0; j < ys.length - 1; j++) {
    for (let i = 0; i < xs.length - 1; i++) {
      const corner = j * xs.length + i;
      const cell = (j - rim) * columns + (i - rim);
      const inside = i >= rim && i < rim + columns - 1 && j >= rim && j < rim + rows - 1;
      if (!inside || !patches.has(cell)) square(corner, corner + 1, corner + xs.length, corner + xs.length + 1);
      else addPatch(cell, i - rim, j - rim);
    }
  }

  function addPatch(cell, column, row) {
    const heights = patches.get(cell);
    const coarse = ground.grid.heights;
    const corners = [coarse[cell], coarse[cell + 1], coarse[cell + columns], coarse[cell + columns + 1]];
    // where the next cell is coarse, the edge has to be straight, or a gap would show
    const open = { left: !patches.has(cell - 1), right: !patches.has(cell + 1), below: !patches.has(cell - columns), above: !patches.has(cell + columns) };
    const first = positions.length / 3;
    for (let q = 0; q <= steps; q++) {
      for (let p = 0; p <= steps; p++) {
        const a = p / steps, b = q / steps;
        const straight = (p === 0 && open.left) || (p === steps && open.right) || (q === 0 && open.below) || (q === steps && open.above);
        const z = straight
          ? (corners[0] * (1 - a) + corners[1] * a) * (1 - b) + (corners[2] * (1 - a) + corners[3] * a) * b
          : heights[q * (steps + 1) + p];
        add(x0 + (column + a) * spacing, y0 + (row + b) * spacing, z);
      }
    }
    for (let q = 0; q < steps; q++) {
      for (let p = 0; p < steps; p++) {
        const at = first + q * (steps + 1) + p;
        square(at, at + 1, at + steps + 1, at + steps + 2);
      }
    }
  }

  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
  geometry.setAttribute('normal', new THREE.Float32BufferAttribute(normals, 3));
  geometry.setAttribute('uv', new THREE.Float32BufferAttribute(uvs, 2));
  geometry.setIndex(triangles);
  return geometry;
}

/** Sand with the road, its side roads and crosswalks painted on it, seen from above. Bumps are paler, so that they can be seen coming. */
function groundPicture(world, { x0, y0, spacing, columns, rows }, features, maxSize) {
  const width = (columns - 1) * spacing, height = (rows - 1) * spacing;
  const scale = Math.min(MAX_PIXELS_PER_M, maxSize / Math.max(width, height));
  const canvas = document.createElement('canvas');
  canvas.width = Math.round(width * scale);
  canvas.height = Math.round(height * scale);
  const ctx = canvas.getContext('2d');
  ctx.fillStyle = '#d9af88';
  ctx.fillRect(0, 0, canvas.width, canvas.height);
  ctx.setTransform(scale, 0, 0, -scale, -x0 * scale, (y0 + height) * scale);
  ctx.lineJoin = 'round';

  const random = makeRandom(3);
  for (let i = 0; i < width * height / 105; i++) {
    const size = 2 + random() * 6;
    // not at the border, whose color continues to the horizon
    const x = x0 + size + random() * (width - 2 * size), y = y0 + size + random() * (height - 2 * size);
    const color = random() > 0.5 ? '232,196,158' : '200,152,114';
    const spot = ctx.createRadialGradient(x, y, 0, x, y, size);
    spot.addColorStop(0, `rgba(${color},.5)`);
    spot.addColorStop(1, `rgba(${color},0)`);
    ctx.fillStyle = spot;
    ctx.fillRect(x - size, y - size, 2 * size, 2 * size);
  }

  // the road and its side roads as one shape, so that where they cross is not painted twice
  const road = new Path2D();
  for (const [x, y] of world.path) road.lineTo(x, y);
  if (world.closed) road.closePath();
  for (const side of world.side_roads ?? []) {
    road.moveTo(...side[0]);
    for (const [x, y] of side.slice(1)) road.lineTo(x, y);
  }
  const stroke = (color, lineWidth) => { ctx.strokeStyle = color; ctx.lineWidth = lineWidth; ctx.stroke(road); };
  stroke('rgba(240,214,182,.45)', world.width + 2.2);
  // several thin strokes soften the edge, so it does not look like stairs up close
  for (let i = 5; i >= 0; i--) stroke('rgba(246,224,192,.4)', world.width + 0.6 + i * 0.12);
  for (let i = 5; i >= 0; i--) stroke(world.terrain === 'bumpy' ? 'rgba(184,138,104,.45)' : 'rgba(194,150,116,.45)', world.width + i * 0.09 - 0.2);
  stroke('rgba(216,178,142,.35)', world.width * 0.5);

  // paint, a little worn, so that it sits in the sand like the road
  ctx.fillStyle = 'rgba(250,244,232,.88)';
  for (const { x, y, length, width, heading_deg } of world.crosswalks ?? []) {
    const bar = Math.min(ZEBRA_BAR_M, length);
    ctx.save();
    ctx.translate(x, y);
    ctx.rotate(heading_deg * Math.PI / 180);
    for (const at of zebraBars(length)) ctx.fillRect(at - bar / 2, -width / 2, bar, width);
    ctx.restore();
  }

  for (const [x, y, , radius, isRock] of features) {
    if (isRock) continue;
    const size = radius * 1.3;
    const top = ctx.createRadialGradient(x, y, 0, x, y, size);
    top.addColorStop(0, 'rgba(250,226,192,.95)');
    top.addColorStop(0.55, 'rgba(240,208,170,.7)');
    top.addColorStop(1, 'rgba(226,186,148,0)');
    ctx.fillStyle = top;
    ctx.fillRect(x - size, y - size, 2 * size, 2 * size);
  }
  return canvas;
}

/**
 * Everything that belongs to one world. Returns {group, lineMaterial, dispose()}.
 * features: the bumps and rocks of bumpy ground, [[x, y, height, radius, isRock], ...]
 */
export function makeLandscape(world, ground, features, { textureSize, anisotropy }) {
  const group = new THREE.Group();
  const { x0, y0, spacing, columns, rows } = ground.grid;
  const width = (columns - 1) * spacing, height = (rows - 1) * spacing;

  const texture = new THREE.CanvasTexture(groundPicture(world, ground.grid, features, textureSize));
  texture.colorSpace = THREE.SRGBColorSpace;
  texture.anisotropy = anisotropy;
  const sand = new THREE.Mesh(groundGeometry(ground), new THREE.MeshStandardMaterial({
    map: texture, roughness: 1, polygonOffset: true, polygonOffsetFactor: 2, polygonOffsetUnits: 6,
  }));
  sand.receiveShadow = true;
  group.add(sand);

  const mesas = makeMesas(Math.hypot(width, height) / 2 + 45);
  mesas.position.set(x0 + width / 2, y0 + height / 2, 0);
  group.add(mesas);

  const lineMaterial = new LineMaterial({ color: 0x064a52, linewidth: 3.4, dashed: true, dashSize: 1.1, gapSize: 0.7 });
  group.add(makePathLine(world, ground, lineMaterial));
  group.add(makeObstacles(world, ground));
  addNature(group, world, ground, features.filter(([, , , , isRock]) => isRock));

  return {
    group,
    lineMaterial,
    dispose() {
      group.traverse(({ geometry, material: look }) => { geometry?.dispose(); look?.map?.dispose(); look?.dispose(); });
    },
  };
}

function makePathLine({ path, closed }, ground, lineMaterial) {
  const points = [];
  const ends = closed ? path.length : path.length - 1;
  const add = (x, y) => points.push(x, y, ground.height(x, y) + 0.06);
  for (let i = 0; i < ends; i++) {
    const [ax, ay] = path[i], [bx, by] = path[(i + 1) % path.length];
    add(ax, ay);
    add((ax + bx) / 2, (ay + by) / 2);
  }
  add(...path[ends % path.length]);
  const geometry = new LineGeometry();
  geometry.setPositions(points);
  const line = new Line2(geometry, lineMaterial);
  line.computeLineDistances();
  line.frustumCulled = false;
  return line;
}

function addNature(group, world, ground, roadRocks) {
  const { x0, y0, spacing, columns, rows } = ground.grid;
  const width = (columns - 1) * spacing, height = (rows - 1) * spacing;
  const random = makeRandom(7);
  const anywhere = () => [x0 + 5 + random() * (width - 10), y0 + 5 + random() * (height - 10)];
  // the side roads too, a point every meter or so
  const sidePoints = (world.side_roads ?? []).flatMap(side => side.slice(1).flatMap(([bx, by], i) => {
    const [ax, ay] = side[i], count = Math.ceil(Math.hypot(bx - ax, by - ay));
    return Array.from({ length: count + 1 }, (_, k) => [ax + (bx - ax) * k / count, ay + (by - ay) * k / count]);
  }));
  const roadPoints = [...world.path, ...sidePoints];
  const fromRoad = (x, y) => Math.min(...roadPoints.map(point => Math.hypot(point[0] - x, point[1] - y))) - world.width / 2;

  const rocks = [], cacti = [];
  const rock = (x, y, size, z, angle, flat) => rocks.push({ at: [x, y, z], angle, size: [size, size * 0.85, size * flat] });
  const share = width * height / 28000;      // so that a larger world is not emptier
  for (let i = 0; i < Math.min(600, 110 * share); i++) {
    const [x, y] = anywhere(), size = 0.3 + random() ** 2.4 * 2.1, angle = random() * 6;
    if (fromRoad(x, y) > size + (size > 0.6 ? 6 : 1)) rock(x, y, size, ground.height(x, y) + size * 0.1, angle, 0.7);
  }
  for (const [x, y, , radius] of roadRocks) rock(x, y, radius * 0.6, ground.height(x, y) - radius * 0.2, x + y, 0.55);
  for (let i = 0; i < Math.min(200, 110 * share); i++) {
    const [x, y] = anywhere(), size = 0.7 + random() * 0.8, angle = random() * 6;
    if (fromRoad(x, y) > 4) cacti.push({ at: [x, y, ground.height(x, y) - 0.1], angle, size: [size, size, size] });
  }

  const color = new THREE.Color();
  const rockMesh = scatter(rockGeometry(), material(0xffffff), rocks);
  rocks.forEach((_, i) => rockMesh.setColorAt(i, color.setHex(ROCK_COLORS[i % ROCK_COLORS.length])));
  group.add(rockMesh, scatter(cactusGeometry(), material(0x6f8f4e), cacti));
}

function scatter(geometry, look, places) {
  const mesh = new THREE.InstancedMesh(geometry, look, Math.max(1, places.length));
  const matrix = new THREE.Matrix4(), turn = new THREE.Quaternion(), position = new THREE.Vector3(), scale = new THREE.Vector3();
  places.forEach(({ at, angle, size }, i) => {
    mesh.setMatrixAt(i, matrix.compose(position.set(...at), turn.setFromAxisAngle(UP, angle), scale.set(...size)));
  });
  mesh.count = places.length;
  mesh.castShadow = mesh.receiveShadow = true;
  return mesh;
}
