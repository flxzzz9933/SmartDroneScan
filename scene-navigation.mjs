const SCHEMA = 'smartdronescan-navigation-v1';
const MAX_GRID_AXIS = 64;
const MAX_RANGE = 16;
const LEVEL_BUCKET_SIZE = 0.10;
const FLOOR_TOLERANCE = 0.14;
const MAX_RASTER_CHECKS = 12_000_000;
export const MAX_NAVIGATION_TRIANGLES = 2_000_000;

const validatedScenes = new WeakSet();
const CARDINAL = [[-1, 0], [1, 0], [0, -1], [0, 1]];

function readSize({ width, height }) {
  if (![width, height].every((size) => Number.isInteger(size) && size >= 1 && size <= MAX_GRID_AXIS)) {
    throw new RangeError(`Navigation grid width and height must be integers from 1 to ${MAX_GRID_AXIS}.`);
  }
  return { width, height };
}

function readPoint(point, width, height, name) {
  const { x, y } = point ?? {};
  if (!Number.isInteger(x) || !Number.isInteger(y) || x < 0 || x >= width || y < 0 || y >= height) {
    throw new RangeError(`Navigation ${name} must be an in-bounds cell with integer x and y.`);
  }
  return Object.freeze({ x, y });
}

export function validateSceneDescriptor(input) {
  if (!input || typeof input !== 'object') throw new TypeError('Expected a navigation scene object.');
  if (validatedScenes.has(input)) return input;
  const { width, height } = readSize(input);
  const { id, name, description = '', cameraRange } = input;
  if (typeof id !== 'string' || !id.trim() || typeof name !== 'string' || !name.trim() ||
      typeof description !== 'string') {
    throw new TypeError('Navigation scene requires a nonempty id and name and an optional description.');
  }
  if (!Number.isFinite(cameraRange) || cameraRange <= 0 || cameraRange > MAX_RANGE) {
    throw new RangeError(`Navigation cameraRange must be positive and at most ${MAX_RANGE} cells.`);
  }
  if (!Array.isArray(input.obstacles) || input.obstacles.length >= width * height) {
    throw new RangeError('Navigation obstacles must be an array that leaves at least one free cell.');
  }
  const occupied = new Set();
  const obstacles = Array.from(input.obstacles, (point) => {
    const cell = readPoint(point, width, height, 'obstacle');
    const index = cell.y * width + cell.x;
    if (occupied.has(index)) throw new RangeError('Navigation obstacle cells must be unique.');
    occupied.add(index);
    return cell;
  });
  const start = readPoint(input.start, width, height, 'start');
  if (occupied.has(start.y * width + start.x)) throw new RangeError('Navigation start must be free.');
  const scene = Object.freeze({
    id, name, description, width, height, cameraRange, start, obstacles: Object.freeze(obstacles),
  });
  validatedScenes.add(scene);
  return scene;
}

function readTransform(input) {
  const { originX, originZ, cellSize, floorY, flightY } = input ?? {};
  if (![originX, originZ, cellSize, floorY, flightY].every(Number.isFinite) ||
      cellSize <= 0 || flightY <= floorY) {
    throw new RangeError('Navigation transform requires finite originX, originZ, floorY, positive cellSize, and flightY above floorY.');
  }
  return Object.freeze({ originX, originZ, cellSize, floorY, flightY });
}

export function parseSceneNavigation(raw, { id, name } = {}) {
  const input = typeof raw === 'string' ? JSON.parse(raw) : raw;
  if (input?.schema !== SCHEMA) throw new TypeError(`Navigation JSON schema must be "${SCHEMA}".`);
  return {
    scene: validateSceneDescriptor({
      ...input,
      id: id ?? input.id ?? 'custom',
      name: name ?? input.name ?? 'Imported scene',
      description: input.description ?? 'Imported navigation grid.',
    }),
    transform: readTransform(input.transform),
  };
}

function validateTriangles(vertices) {
  if ((!Array.isArray(vertices) && !ArrayBuffer.isView(vertices)) ||
      !vertices.length || vertices.length % 9 !== 0) {
    throw new TypeError('Expected flat world-space XYZ triangles with nine coordinates per triangle.');
  }
  if (vertices.length / 9 > MAX_NAVIGATION_TRIANGLES) {
    throw new RangeError(`Model has more than ${MAX_NAVIGATION_TRIANGLES} navigation triangles. Supply navigation JSON for this model.`);
  }
  for (const coordinate of vertices) {
    if (!Number.isFinite(coordinate)) throw new TypeError('Triangle coordinates must be finite.');
  }
}

function projectedFloorArea(v, i) {
  const abx = v[i + 3] - v[i];
  const aby = v[i + 4] - v[i + 1];
  const abz = v[i + 5] - v[i + 2];
  const acx = v[i + 6] - v[i];
  const acy = v[i + 7] - v[i + 1];
  const acz = v[i + 8] - v[i + 2];
  const normalY = abz * acx - abx * acz;
  const vertical = Math.hypot(aby * acz - abz * acy, abx * acy - aby * acx);
  // Reject narrow or nearly vertical faces even if their heights are similar.
  const horizontal = Math.abs(normalY);
  return horizontal > 1e-10 && vertical <= horizontal * 0.55 ? normalY / 2 : 0;
}

function triangleY(v, i) {
  return (v[i + 1] + v[i + 4] + v[i + 7]) / 3;
}

function floorTriangles(vertices, floorY) {
  const candidates = [];
  const levels = new Map();
  for (let i = 0; i < vertices.length; i += 9) {
    const minY = Math.min(vertices[i + 1], vertices[i + 4], vertices[i + 7]);
    const maxY = Math.max(vertices[i + 1], vertices[i + 4], vertices[i + 7]);
    if (maxY - minY > FLOOR_TOLERANCE ||
        (floorY !== undefined && (minY < floorY - FLOOR_TOLERANCE || maxY > floorY + FLOOR_TOLERANCE))) continue;
    const signedArea = projectedFloorArea(vertices, i);
    const area = Math.abs(signedArea);
    if (area === 0) continue;
    candidates.push(i);
    if (floorY === undefined) {
      const y = triangleY(vertices, i);
      const key = Math.round(y / LEVEL_BUCKET_SIZE);
      const level = levels.get(key) ?? { area: 0, heightSum: 0, upArea: 0, upHeightSum: 0 };
      level.area += area;
      level.heightSum += area * y;
      if (signedArea > 0) {
        level.upArea += area;
        level.upHeightSum += area * y;
      }
      levels.set(key, level);
    }
  }
  if (candidates.length === 0) {
    throw new RangeError('No near-horizontal floor faces found. Check the model up axis or supply navigation JSON.');
  }
  if (floorY === undefined) {
    let largest = 0;
    let largestUp = 0;
    for (const { area, upArea } of levels.values()) {
      largest = Math.max(largest, area);
      largestUp = Math.max(largestUp, upArea);
    }
    // Upward triangles identify the top of a closed slab. Fall back to unsigned
    // area for single-sided or inconsistently wound floor meshes.
    const useUpward = largestUp >= largest * 0.12;
    let selected = Infinity;
    for (const [key, { area, upArea }] of levels) {
      const substantial = useUpward ? upArea >= largestUp * 0.18 : area >= largest * 0.18;
      if (substantial && key < selected) selected = key;
    }
    const level = levels.get(selected);
    floorY = useUpward ? level.upHeightSum / level.upArea : level.heightSum / level.area;
  }
  const offsets = candidates.filter((i) =>
    Math.abs(vertices[i + 1] - floorY) <= FLOOR_TOLERANCE &&
    Math.abs(vertices[i + 4] - floorY) <= FLOOR_TOLERANCE &&
    Math.abs(vertices[i + 7] - floorY) <= FLOOR_TOLERANCE);
  return { floorY, offsets };
}

function floorBounds(vertices, offsets) {
  let minX = Infinity, minZ = Infinity, maxX = -Infinity, maxZ = -Infinity;
  for (const i of offsets) {
    for (let offset = i; offset < i + 9; offset += 3) {
      minX = Math.min(minX, vertices[offset]);
      minZ = Math.min(minZ, vertices[offset + 2]);
      maxX = Math.max(maxX, vertices[offset]);
      maxZ = Math.max(maxZ, vertices[offset + 2]);
    }
  }
  if (!(minX < maxX && minZ < maxZ)) throw new RangeError('The selected floor has no usable footprint.');
  return { minX, minZ, maxX, maxZ };
}

function triangleVertices(v, i) {
  return [[v[i], v[i + 1], v[i + 2]], [v[i + 3], v[i + 4], v[i + 5]], [v[i + 6], v[i + 7], v[i + 8]]];
}

function clipHeight(polygon, height, keepAbove) {
  const clipped = [];
  for (let i = 0; i < polygon.length; i += 1) {
    const a = polygon[i];
    const b = polygon[(i + 1) % polygon.length];
    const keepA = keepAbove ? a[1] >= height : a[1] <= height;
    const keepB = keepAbove ? b[1] >= height : b[1] <= height;
    if (keepA) clipped.push(a);
    if (keepA !== keepB) {
      const t = (height - a[1]) / (b[1] - a[1]);
      clipped.push([a[0] + t * (b[0] - a[0]), height, a[2] + t * (b[2] - a[2])]);
    }
  }
  return clipped;
}

function localPolygon(polygon, { originX, originZ, cellSize }) {
  return polygon.map(([x, , z]) => [(x - originX) / cellSize, (z - originZ) / cellSize]);
}

function polygonAxes(polygon) {
  const axes = [];
  for (let i = 0; i < polygon.length; i += 1) {
    const [x, z] = polygon[i];
    const [nextX, nextZ] = polygon[(i + 1) % polygon.length];
    const axisX = z - nextZ;
    const axisZ = nextX - x;
    const norm = Math.hypot(axisX, axisZ);
    if (norm < 1e-10) continue;
    const nx = axisX / norm;
    const nz = axisZ / norm;
    let min = Infinity;
    let max = -Infinity;
    for (const [u, v] of polygon) {
      const value = u * nx + v * nz;
      min = Math.min(min, value);
      max = Math.max(max, value);
    }
    axes.push({ nx, nz, min, max, radius: (Math.abs(nx) + Math.abs(nz)) / 2 });
  }
  return axes;
}

function rasterize(polygon, mask, width, height, coverWholeCell, budget) {
  const margin = coverWholeCell ? 0.5 : 0;
  const epsilon = 1e-8;
  let minX = Infinity, minZ = Infinity, maxX = -Infinity, maxZ = -Infinity;
  for (const [x, z] of polygon) {
    minX = Math.min(minX, x);
    minZ = Math.min(minZ, z);
    maxX = Math.max(maxX, x);
    maxZ = Math.max(maxZ, z);
  }
  const x0 = Math.max(0, Math.ceil(minX - 0.5 - margin - epsilon));
  const x1 = Math.min(width - 1, Math.floor(maxX - 0.5 + margin + epsilon));
  const z0 = Math.max(0, Math.ceil(minZ - 0.5 - margin - epsilon));
  const z1 = Math.min(height - 1, Math.floor(maxZ - 0.5 + margin + epsilon));
  if (x1 < x0 || z1 < z0) return;
  budget.checks += (x1 - x0 + 1) * (z1 - z0 + 1);
  if (budget.checks > MAX_RASTER_CHECKS) {
    throw new RangeError('Geometry exceeds the navigation rasterization budget. Choose a coarser grid or supply navigation JSON.');
  }
  const axes = polygonAxes(polygon);
  for (let z = z0; z <= z1; z += 1) {
    for (let x = x0; x <= x1; x += 1) {
      const index = z * width + x;
      if (mask[index]) continue;
      const hits = axes.every(({ nx, nz, min, max, radius }) => {
        const projection = (x + 0.5) * nx + (z + 0.5) * nz;
        const padding = coverWholeCell ? radius + epsilon : epsilon;
        return projection + padding >= min && projection - padding <= max;
      });
      if (hits) mask[index] = 1;
    }
  }
}

function connectedFloor(floor, walls, width, height) {
  const seen = new Uint8Array(floor.length);
  let largest = [];
  for (let index = 0; index < floor.length; index += 1) {
    if (seen[index] || !floor[index] || walls[index]) continue;
    const component = [index];
    seen[index] = 1;
    for (const cell of component) {
      const x = cell % width;
      const y = Math.floor(cell / width);
      for (const [dx, dy] of CARDINAL) {
        const nx = x + dx;
        const ny = y + dy;
        if (nx < 0 || nx >= width || ny < 0 || ny >= height) continue;
        const neighbor = ny * width + nx;
        if (seen[neighbor] || !floor[neighbor] || walls[neighbor]) continue;
        component.push(neighbor);
        seen[neighbor] = 1;
      }
    }
    if (component.length > largest.length) largest = component;
  }
  return largest;
}

function navigationCells(floor, walls, width, height) {
  const largest = connectedFloor(floor, walls, width, height);
  if (largest.length === 0) {
    throw new RangeError('No navigable supported floor cells at this flight height. Try a different grid or supply navigation JSON.');
  }
  const usable = new Set(largest);
  const obstacles = [];
  let start;
  let distanceToCenter = Infinity;
  for (let index = 0; index < floor.length; index += 1) {
    const point = { x: index % width, y: Math.floor(index / width) };
    if (!usable.has(index)) {
      obstacles.push(point);
      continue;
    }
    const distance = Math.abs(point.x - (width - 1) / 2) + Math.abs(point.y - (height - 1) / 2);
    if (distance < distanceToCenter) {
      start = point;
      distanceToCenter = distance;
    }
  }
  return { obstacles, start };
}

export function deriveSceneNavigation(vertices, {
  id = 'custom', name = 'Imported scene', cellSize, floorY, flightHeight = 1.0, cameraRange,
} = {}) {
  validateTriangles(vertices);
  if (!Number.isFinite(flightHeight) || flightHeight <= 0 ||
      (floorY !== undefined && !Number.isFinite(floorY)) ||
      (cellSize !== undefined && (!Number.isFinite(cellSize) || cellSize <= 0))) {
    throw new RangeError('Floor height must be finite, and flight height and cell size must be positive.');
  }
  const surface = floorTriangles(vertices, floorY);
  const { minX, minZ, maxX, maxZ } = floorBounds(vertices, surface.offsets);
  const spanX = maxX - minX;
  const spanZ = maxZ - minZ;
  cellSize ??= Math.max(0.25, spanX / MAX_GRID_AXIS, spanZ / MAX_GRID_AXIS);
  const { width, height } = readSize({
    width: Math.max(1, Math.ceil(spanX / cellSize - 1e-9)),
    height: Math.max(1, Math.ceil(spanZ / cellSize - 1e-9)),
  });
  const flightY = surface.floorY + flightHeight;
  const transform = readTransform({ originX: minX, originZ: minZ, cellSize, floorY: surface.floorY, flightY });
  const floor = new Uint8Array(width * height);
  const walls = new Uint8Array(width * height);
  const work = { checks: 0 };
  for (const i of surface.offsets) {
    rasterize(localPolygon(triangleVertices(vertices, i), transform), floor, width, height, false, work);
  }
  const slabHalfHeight = Math.min(0.15, flightHeight * 0.4);
  const lower = flightY - slabHalfHeight;
  const upper = flightY + slabHalfHeight;
  for (let i = 0; i < vertices.length; i += 9) {
    if (Math.max(vertices[i + 1], vertices[i + 4], vertices[i + 7]) < lower ||
        Math.min(vertices[i + 1], vertices[i + 4], vertices[i + 7]) > upper) continue;
    const slab = clipHeight(clipHeight(triangleVertices(vertices, i), lower, true), upper, false);
    if (slab.length === 0) continue;
    rasterize(localPolygon(slab, transform), walls, width, height, true, work);
  }
  const { obstacles, start } = navigationCells(floor, walls, width, height);
  const scene = validateSceneDescriptor({
    id, name,
    description: 'Single navigation layer derived from floor support and obstacles near flight height.',
    width, height, obstacles, start,
    cameraRange: cameraRange ?? Math.min(MAX_RANGE, Math.max(1, Math.round(1 / cellSize))),
  });
  return { scene, transform, support: floor };
}
