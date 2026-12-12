import { TriangleIndex } from './spatial-geometry.mjs';

export const FLIGHT_SCHEMA = 'smartdronescan-flight-v1';
export const REPLAY_SCHEMA = 'smartdronescan-flight-replay-v1';
export const CAMERA_WIDTH = 320;
export const CAMERA_HEIGHT = 180;
export const HORIZONTAL_FOV = 74 * Math.PI / 180;
export const BODY_RADIUS = .10;
export const PITCH_LIMIT = 80 * Math.PI / 180;
export const MAX_MOVES = 300;
const FLIGHT_DOMAIN_VERSION = 'supported-footprint-v1';
const MAX_DISTANCE = 8;
const TRANSLATION_RATE = 1.35;
const YAW_RATE = Math.PI * .85;
const GIMBAL_RATE = Math.PI * .8;
const DEPTH_WIDTH = 16;
const DEPTH_HEIGHT = 9;
const DEPTH_RANGE = 12;
const coordinates = ['x', 'y', 'z'];
const vector = (point) => coordinates.map((axis) => point[axis]);
const point = ([x, y, z]) => ({ x, y, z });
const finite = (value) => typeof value === 'number' && Number.isFinite(value);
export const wrapAngle = (angle) => Math.atan2(Math.sin(angle), Math.cos(angle));

export function cameraBasis(pose) {
  const yaw = pose.bodyYaw + pose.cameraYaw;
  const sinYaw = Math.sin(yaw);
  const cosYaw = Math.cos(yaw);
  const sinPitch = Math.sin(pose.cameraPitch);
  const cosPitch = Math.cos(pose.cameraPitch);
  return {
    position: pose.position,
    forward: { x: cosYaw * cosPitch, y: sinPitch, z: sinYaw * cosPitch },
    right: { x: -sinYaw, y: 0, z: cosYaw },
    up: { x: -cosYaw * sinPitch, y: cosPitch, z: -sinYaw * sinPitch },
  };
}

export function cameraIntrinsics(width = CAMERA_WIDTH, height = CAMERA_HEIGHT) {
  const focalLength = width / (2 * Math.tan(HORIZONTAL_FOV / 2));
  return { width, height, fx: focalLength, fy: focalLength, cx: (width - 1) / 2, cy: (height - 1) / 2 };
}

function distance(a, b) {
  return Math.hypot(a.x - b.x, a.y - b.y, a.z - b.z);
}

export function relativeViewpoint(pose, { forward = 0, right = 0, up = 0, bodyTurn = 0, cameraTurn = 0, cameraTilt = 0 }) {
  const cosine = Math.cos(pose.bodyYaw);
  const sine = Math.sin(pose.bodyYaw);
  return {
    position: {
      x: pose.position.x + forward * cosine - right * sine,
      y: pose.position.y + up,
      z: pose.position.z + forward * sine + right * cosine,
    },
    bodyYaw: wrapAngle(pose.bodyYaw + bodyTurn),
    cameraYaw: wrapAngle(pose.cameraYaw + cameraTurn),
    cameraPitch: Math.max(-PITCH_LIMIT, Math.min(PITCH_LIMIT, pose.cameraPitch + cameraTilt)),
  };
}

export function poseDuring({ from, to, start, end }, time) {
  if (time <= start) return from;
  if (time >= end) return to;
  const progress = (time - start) / (end - start);
  const angle = (field) => wrapAngle(from[field] + wrapAngle(to[field] - from[field]) * progress);
  return {
    position: point(coordinates.map((axis) => from.position[axis] + (to.position[axis] - from.position[axis]) * progress)),
    bodyYaw: angle('bodyYaw'), cameraYaw: angle('cameraYaw'),
    cameraPitch: from.cameraPitch + (to.cameraPitch - from.cameraPitch) * progress,
  };
}

export function worldFromGrid(transform, { x, y }, height = transform.flightY) {
  return { x: transform.originX + (x + .5) * transform.cellSize, y: height, z: transform.originZ + (y + .5) * transform.cellSize };
}

export function gridFromWorld(transform, { x, z }) {
  return { x: (x - transform.originX) / transform.cellSize, y: (z - transform.originZ) / transform.cellSize };
}

export function studioObstacleHeight(x, z) {
  return (x * 7 + z * 3) % 4 < 2 ? 1.15 : 1.9;
}

export function syntheticScene(scene) {
  const vertices = [];
  const quad = (a, b, c, d) => vertices.push(...a, ...b, ...c, ...a, ...c, ...d);
  const box = (x0, y0, z0, x1, y1, z1) => {
    const a = [x0, y0, z0], b = [x1, y0, z0], c = [x1, y0, z1], d = [x0, y0, z1];
    const e = [x0, y1, z0], f = [x1, y1, z0], g = [x1, y1, z1], h = [x0, y1, z1];
    quad(a, b, c, d); quad(e, h, g, f); quad(a, e, f, b);
    quad(b, f, g, c); quad(c, g, h, d); quad(d, h, e, a);
  };
  const { width, height } = scene;
  box(0, -.08, 0, width, 0, height);
  box(-.08, 0, -.08, 0, 3.2, height + .08);
  box(width, 0, -.08, width + .08, 3.2, height + .08);
  box(0, 0, -.08, width, 3.2, 0);
  box(0, 0, height, width, 3.2, height + .08);
  for (const { x, y } of scene.obstacles) box(x, 0, y, x + 1, studioObstacleHeight(x, y), y + 1);
  const bounds = { min: { x: 0, y: 0, z: 0 }, max: { x: width, y: 3.2, z: height } };
  const transform = { originX: 0, originZ: 0, cellSize: 1, floorY: 0, flightY: .9 };
  return { vertices: new Float32Array(vertices), bounds, transform };
}

function intersectsCell(start, end, x0, z0, x1, z1) {
  let enter = 0;
  let leave = 1;
  for (const [axis, min, max] of [['x', x0, x1], ['z', z0, z1]]) {
    const from = start[axis];
    const delta = end[axis] - from;
    if (delta === 0) {
      if (from < min || from > max) return false;
      continue;
    }
    const a = (min - from) / delta;
    const b = (max - from) / delta;
    enter = Math.max(enter, Math.min(a, b));
    leave = Math.min(leave, Math.max(a, b));
    if (enter > leave) return false;
  }
  return true;
}

function supportedPath(scene, transform, support, index, requireCeiling) {
  const { originX, originZ, cellSize } = transform;
  const { width, height } = scene;
  const min = { x: originX, z: originZ };
  const max = { x: originX + cellSize * width, z: originZ + cellSize * height };
  const valid = (start, end) => {
    const minX = Math.min(start.x, end.x) - BODY_RADIUS;
    const minZ = Math.min(start.z, end.z) - BODY_RADIUS;
    const maxX = Math.max(start.x, end.x) + BODY_RADIUS;
    const maxZ = Math.max(start.z, end.z) + BODY_RADIUS;
    if (minX < min.x || maxX > max.x || minZ < min.z || maxZ > max.z) return false;
    if (support) {
      const cellX = (x) => Math.min(width - 1, Math.floor((x - originX) / cellSize));
      const cellZ = (z) => Math.min(height - 1, Math.floor((z - originZ) / cellSize));
      for (let z = cellZ(minZ); z <= cellZ(maxZ); z += 1) {
        for (let x = cellX(minX); x <= cellX(maxX); x += 1) {
          if (support[z * width + x]) continue;
          const x0 = originX + x * cellSize;
          const z0 = originZ + z * cellSize;
          if (intersectsCell(start, end, x0 - BODY_RADIUS, z0 - BODY_RADIUS,
            x0 + cellSize + BODY_RADIUS, z0 + cellSize + BODY_RADIUS)) return false;
        }
      }
    }
    if (!requireCeiling) return true;
    const samples = Math.max(1, Math.ceil(distance(start, end) / .10));
    for (let step = 0; step <= samples; step += 1) {
      const at = coordinates.map((axis) => start[axis] + (end[axis] - start[axis]) * step / samples);
      const down = index.ray(at, [0, -1, 0], DEPTH_RANGE);
      const up = index.ray(at, [0, 1, 0], DEPTH_RANGE);
      if (down === null || up === null || down < BODY_RADIUS || up < BODY_RADIUS) return false;
    }
    return true;
  };
  return { valid, info: { version: FLIGHT_DOMAIN_VERSION, min, max, requireCeiling } };
}

export function createFlightWorld(scene, transform, bounds, vertices, { support, requireCeiling = false } = {}) {
  const index = new TriangleIndex(vertices);
  const inBounds = (position) => coordinates.every((axis) =>
    position[axis] >= bounds.min[axis] + BODY_RADIUS && position[axis] <= bounds.max[axis] - BODY_RADIUS);
  const collides = (start, end) => index.blocked(vector(start), vector(end), BODY_RADIUS);
  const domain = supportedPath(scene, transform, support, index, requireCeiling);
  const occupied = new Set(scene.obstacles.map(({ x, y }) => y * scene.width + x));
  const cells = [scene.start];
  const queued = new Set([scene.start.y * scene.width + scene.start.x]);
  let legacyStart;
  for (const cell of cells) {
    for (const [dx, dy] of [[1, 0], [-1, 0], [0, 1], [0, -1]]) {
      const x = cell.x + dx;
      const y = cell.y + dy;
      const key = y * scene.width + x;
      if (x >= 0 && y >= 0 && x < scene.width && y < scene.height && !queued.has(key) && !occupied.has(key)) {
        cells.push({ x, y });
        queued.add(key);
      }
    }
    for (const climb of [0, .16, -.16, .32, -.32, .48, -.48]) {
      const start = worldFromGrid(transform, cell, transform.flightY + climb);
      if (inBounds(start) && !collides(start, start)) {
        const headings = Array.from({ length: 8 }, (_, i) => i * Math.PI / 4 - Math.PI / 2);
        const rays = headings.map((yaw) => ({
          yaw, range: index.ray(vector(start), [Math.cos(yaw), 0, Math.sin(yaw)], DEPTH_RANGE),
        }));
        const facing = (heading) => ({ position: start, bodyYaw: wrapAngle(heading.yaw), cameraYaw: 0, cameraPitch: -.08 });
        legacyStart ??= facing(rays.reduce((best, ray) => (ray.range ?? DEPTH_RANGE) > (best.range ?? DEPTH_RANGE) ? ray : best));
        if (domain.valid(start, start)) {
          const look = rays.reduce((best, ray) => (ray.range ?? 0) > (best.range ?? 0) ? ray : best);
          return { bounds, index, inBounds, collides, legacyStart, start: facing(look), flightDomain: domain.info, inFlightDomain: domain.valid };
        }
      }
    }
  }
  throw new Error('No clear starting position for a 10 cm drone near the navigation grid.');
}

export function sampleDepth(index, pose, width = DEPTH_WIDTH, height = DEPTH_HEIGHT) {
  const camera = cameraBasis(pose);
  const origin = vector(camera.position);
  const forward = vector(camera.forward);
  const right = vector(camera.right);
  const up = vector(camera.up);
  const intrinsics = cameraIntrinsics(width, height);
  const values = [];
  const points = [];
  for (let y = 0; y < height; y += 1) {
    for (let x = 0; x < width; x += 1) {
      const u = (x - intrinsics.cx) / intrinsics.fx;
      const v = (intrinsics.cy - y) / intrinsics.fy;
      const direction = forward.map((axis, i) => axis + u * right[i] + v * up[i]);
      const depth = index.ray(origin, direction, DEPTH_RANGE);
      values.push(depth === null ? null : Math.round(depth * 1000) / 1000);
      if (depth !== null) points.push(point(origin.map((axis, i) => axis + direction[i] * depth)));
    }
  }
  return { points, depth: { ...intrinsics, units: 'meters', convention: 'optical-z', maxDepth: DEPTH_RANGE, values } };
}

export class SpatialFlight {
  constructor(world, scene, runId) {
    this.world = world;
    this.scene = { ...scene, bounds: world.bounds, bodyRadius: BODY_RADIUS, ...(world.flightDomain && { flightDomain: world.flightDomain }) };
    this.runId = runId;
    this.start = world.start;
    this.pose = this.start;
    this.timeSeconds = 0;
    this.segments = [];
    this.commandHistory = [];
  }

  plan(command, commandId = null) {
    if (this.segment) return { reason: 'A flight command is already in progress.' };
    if (this.segments.length >= MAX_MOVES) return { reason: 'This run has reached its 300-command limit.' };
    const { position, bodyYaw, cameraYaw = this.pose.cameraYaw, cameraPitch = this.pose.cameraPitch } = command;
    if (!position || !coordinates.every((axis) => finite(position[axis])) ||
      ![bodyYaw, cameraYaw, cameraPitch].every(finite)) return { reason: 'Provide finite XYZ, body yaw and any optional camera angles.' };
    if (Math.abs(bodyYaw) > Math.PI || Math.abs(cameraYaw) > Math.PI || Math.abs(cameraPitch) > PITCH_LIMIT) {
      return { reason: 'Yaw must be within ±π radians and camera pitch within ±80°.' };
    }
    const to = { position: { x: position.x, y: position.y, z: position.z }, bodyYaw, cameraYaw, cameraPitch };
    const travel = distance(this.pose.position, position);
    if (travel > MAX_DISTANCE) return { reason: 'The maximum travel per command is 8 m.' };
    if (!this.world.inBounds(position)) return { reason: 'The target is outside the flight bounds for the drone radius.' };
    if (this.world.collides(this.pose.position, position)) return { reason: 'The straight-line path intersects scene geometry at the drone radius.' };
    if (this.world.inFlightDomain && !this.world.inFlightDomain(this.pose.position, position)) {
      return { reason: 'The swept drone would leave the mapped flight area.' };
    }
    const seconds = Math.max(.2, travel / TRANSLATION_RATE,
      Math.abs(wrapAngle(bodyYaw - this.pose.bodyYaw)) / YAW_RATE,
      Math.abs(wrapAngle(cameraYaw - this.pose.cameraYaw)) / GIMBAL_RATE,
      Math.abs(cameraPitch - this.pose.cameraPitch) / GIMBAL_RATE);
    return { segment: { from: this.pose, to, start: this.timeSeconds, end: this.timeSeconds + seconds, commandId } };
  }

  begin(command, commandId) {
    const plan = this.plan(command, commandId);
    if (plan.segment) this.segment = plan.segment;
    return plan;
  }

  advance(seconds) {
    if (!this.segment) return false;
    const nextTime = Math.min(this.segment.end, this.timeSeconds + Math.max(0, seconds));
    this.pose = poseDuring(this.segment, nextTime);
    this.timeSeconds = nextTime;
    if (nextTime < this.segment.end) return false;
    this.segments.push(this.segment);
    this.segment = null;
    return true;
  }

  replay() {
    return {
      schema: REPLAY_SCHEMA, runId: this.runId, scene: this.scene, initialPose: this.start,
      recordedThroughSeconds: this.recordedThroughSeconds ?? this.timeSeconds,
      segments: this.segments, commandHistory: this.commandHistory, metrics: this.metrics ?? [],
    };
  }

  recordCommand(commandId, status, source, reason) {
    this.commandHistory.push({ commandId, status, source, timeSeconds: this.timeSeconds, ...(reason ? { reason } : {}) });
    if (this.commandHistory.length > MAX_MOVES * 2) this.commandHistory.shift();
  }
}

export function restoreReplay(raw, world, scene) {
  if (raw?.schema !== REPLAY_SCHEMA || raw.scene?.id !== scene.id || raw.scene?.fingerprint !== scene.fingerprint) {
    throw new Error('Open the scene used to record this flight before loading its replay.');
  }
  if (!Array.isArray(raw.segments) || raw.segments.length > MAX_MOVES || typeof raw.runId !== 'string') throw new Error('Invalid flight recording.');
  const legacy = !raw.scene.flightDomain && world.legacyStart;
  const level = world.start.cameraYaw === 0 && world.start.cameraPitch === 0;
  const recordedWorld = legacy ? {
    ...world, start: level ? { ...world.legacyStart, cameraYaw: 0, cameraPitch: 0 } : world.legacyStart,
    flightDomain: null, inFlightDomain: null,
  } : world;
  const flight = new SpatialFlight(recordedWorld, scene, raw.runId);
  const initial = raw.initialPose;
  if (!initial?.position || !coordinates.every((axis) => initial.position[axis] === flight.start.position[axis]) ||
    !['bodyYaw', 'cameraYaw', 'cameraPitch'].every((field) => initial[field] === flight.start[field])) {
    throw new Error('The navigation settings do not match this replay’s initial pose.');
  }
  for (const record of raw.segments) {
    if (!record?.to) throw new Error('A recorded command is missing its target pose.');
    const { reason, segment } = flight.begin(record.to, typeof record.commandId === 'string' ? record.commandId : null);
    if (reason) throw new Error(`Invalid recorded command: ${reason}`);
    if (!finite(record.start) || !finite(record.end) || Math.abs(record.start - segment.start) > 1e-6 || Math.abs(record.end - segment.end) > 1e-6) {
      throw new Error('A recorded timestamp does not match the simulator clock.');
    }
    flight.advance(segment.end - segment.start + 1);
  }
  if (Array.isArray(raw.commandHistory)) {
    const recordedThrough = raw.recordedThroughSeconds ?? flight.timeSeconds;
    if (!finite(recordedThrough) || recordedThrough < flight.timeSeconds) throw new Error('Invalid recording duration.');
    flight.recordedThroughSeconds = recordedThrough;
    for (const { commandId, status, source, timeSeconds, reason } of raw.commandHistory.slice(-MAX_MOVES * 2)) {
      if (typeof commandId !== 'string' || commandId.length > 80 || !['arrived', 'rejected'].includes(status) ||
        !['model', 'workbench'].includes(source) || !finite(timeSeconds) || timeSeconds < 0 || timeSeconds > recordedThrough ||
        (reason !== undefined && (typeof reason !== 'string' || reason.length > 200))) throw new Error('Invalid recorded command status.');
      flight.commandHistory.push({ commandId, status, source, timeSeconds, ...(reason ? { reason } : {}) });
    }
  }
  return flight;
}
