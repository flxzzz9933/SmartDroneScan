import { relativeViewpoint, cameraBasis, wrapAngle } from './spatial-flight.mjs';

export const EXAMPLE_NAME = 'Online NBV';
export const EXAMPLE_VIEWPOINTS = 12;
export const RECIPE_NAME = 'Waypoint recipe · browser client';
export const DEFAULT_RECIPE = [
  { forward: .24, right: .08, up: .06, bodyTurn: 8, cameraTurn: 12, cameraTilt: 6 },
  { forward: .16, right: -.10, up: -.04, bodyTurn: -12, cameraTurn: -20, cameraTilt: -14 },
  { forward: -.20, right: .05, up: .04, bodyTurn: 10, cameraTurn: 8, cameraTilt: 10 },
];

const axes = ['x', 'y', 'z'];
const norm = (a, b) => Math.hypot(a.x - b.x, a.y - b.y, a.z - b.z);
const voxel = (x, y, z, size) => [Math.floor(x / size), Math.floor(y / size), Math.floor(z / size)].join(',');
const key = (p) => voxel(p.x, p.y, p.z, .25);
const ray = ({ forward, right, up }, u, v) => ({
  x: forward.x + u * right.x + v * up.x,
  y: forward.y + u * right.y + v * up.y,
  z: forward.z + u * right.z + v * up.z,
});
const along = (p, d, t) => ({ x: p.x + d.x * t, y: p.y + d.y * t, z: p.z + d.z * t });

export class ObservationMetrics {
  seen = new Set();
  rows = [];

  record(pose, timeSeconds, points) {
    const before = this.seen.size;
    for (const p of points) this.seen.add(voxel(p.x, p.y, p.z, .15));
    const distanceM = this.last ? this.rows.at(-1).distanceM + norm(this.last, pose.position) : 0;
    this.last = pose.position;
    const row = { observationId: this.rows.length, timeSeconds, distanceM, depthHits: points.length,
      newVoxels: this.seen.size - before, observedVoxels: this.seen.size, voxelSizeM: .15 };
    this.rows.push(row);
    return row;
  }
}

// The planner only sees the public state. Geometry checks belong to the flight executor.
export class OnlineNBV {
  free = new Set();
  hits = new Set();
  visits = [];

  observe({ camera, pose, observationId }) {
    if (observationId === this.lastObservation) return;
    this.lastObservation = observationId;
    this.visits.push(pose.position);
    const d = camera.depth;
    d.values.forEach((depth, index) => {
      if (depth === null) return;
      const direction = ray(camera, (index % d.width - d.cx) / d.fx, (d.cy - Math.floor(index / d.width)) / d.fy);
      for (let t = .08; t < depth - .12; t += .12) this.free.add(key(along(pose.position, direction, t)));
      this.hits.add(key(along(pose.position, direction, depth)));
    });
  }

  // Count distinct unknown voxels along a sparse future frustum, stopping at known surfaces.
  gain(target, bounds) {
    const basis = cameraBasis(target);
    const unknown = new Set();
    for (const u of [-.62, -.31, 0, .31, .62]) {
      for (const v of [-.32, 0, .32]) {
        const direction = ray(basis, u, v);
        for (let i = 1; i <= 14; i++) {
          const p = along(target.position, direction, .22 * i);
          if (axes.some((a) => p[a] < bounds.min[a] || p[a] > bounds.max[a])) break;
          const cell = key(p);
          if (this.hits.has(cell)) break;
          if (!this.free.has(cell)) unknown.add(cell);
        }
      }
    }
    return unknown.size;
  }

  rank(state) {
    this.observe(state);
    const { camera, pose, scene, runId, observationId, metrics } = state;
    const { bounds, bodyRadius } = scene;
    const gimbal = state.gimbalEnabled !== false;
    const d = camera.depth;
    const candidates = [];
    // Prefer wider sweeps after an observation with little new surface.
    const exploring = metrics && metrics.newVoxels < .55 * metrics.depthHits;
    const yaws = exploring ? [-1.16, -.62, 0, .62, 1.16] : [-.84, -.4, 0, .4, .84];
    const aim = (position, heading, motionScore) => {
      let best;
      for (const yaw of yaws) {
        for (const pitch of gimbal ? [-.42, -.18, .08, .34] : [0]) {
          const target = { runId, observationId, position, bodyYaw: wrapAngle(heading + (gimbal ? 0 : yaw)),
            cameraYaw: gimbal ? yaw : 0, cameraPitch: pitch };
          const gain = this.gain(target, bounds);
          const score = gain + motionScore - 7 * Math.abs(yaw) - 6 * Math.abs(pitch - pose.cameraPitch);
          if (!best || score > best.score) best = { target, gain, score };
        }
      }
      candidates.push(best);
    };
    for (const y of [1, 4, 7]) {
      for (const x of [1, 4, 7, 10, 14]) {
        const index = y * d.width + x;
        const clearance = Math.min(...[0, -1, 1, -d.width, d.width].map((delta) => d.values[index + delta] ?? 0));
        const direction = ray(camera, (x - d.cx) / d.fx, (d.cy - y) / d.fy);
        for (const stride of [.82, .39]) {
          const step = Math.min(stride, clearance - .32);
          if (step < .16 || (stride === .39 && clearance <= .71)) continue;
          const position = along(pose.position, direction, step);
          if (axes.some((a) => position[a] < bounds.min[a] + bodyRadius || position[a] > bounds.max[a] - bodyRadius)) continue;
          const novelty = Math.min(...this.visits.map((p) => norm(p, position)));
          const room = Math.min(3, clearance - step);
          const verticalMargin = Math.min(position.y - bounds.min.y, bounds.max.y - position.y);
          const score = 38 * novelty + 10 * room - 65 * Math.max(0, .55 - verticalMargin);
          aim(position, Math.atan2(direction.z, direction.x), score);
        }
      }
    }
    candidates.sort((a, b) => b.score - a.score);
    // If every translation fails validation, scan a different sector before trying again.
    aim(pose.position, wrapAngle(pose.bodyYaw + pose.cameraYaw + 1.48), 0);
    return candidates;
  }
}

export function parseWaypointRecipe(source) {
  const recipe = JSON.parse(source);
  if (!Array.isArray(recipe) || recipe.length < 1 || recipe.length > 12) {
    throw new Error('Enter a JSON list of one to twelve moves.');
  }
  const limits = { forward: 1, right: 1, up: 1, bodyTurn: 180, cameraTurn: 180, cameraTilt: 80 };
  return recipe.map((move, index) => {
    if (!move || Array.isArray(move) || typeof move !== 'object' ||
      !Object.entries(move).every(([key, value]) => Object.hasOwn(limits, key) && Number.isFinite(value) && Math.abs(value) <= limits[key])) {
      throw new Error(`Move ${index + 1} uses an invalid field or amount. Use metres (±1) and degrees (tilt ±80, yaw ±180).`);
    }
    return Object.fromEntries(Object.entries(move).map(([key, value]) => [key, limits[key] === 1 ? value : value * Math.PI / 180]));
  });
}

export function recipeViewpoint(state, move) {
  return { ...relativeViewpoint(state.pose, move), runId: state.runId, observationId: state.observationId };
}

export async function runExampleAlgorithm({ endpoint, runId, signal, checkConnection, progress, validate, preview,
  recipe = null, planner, steps = EXAMPLE_VIEWPOINTS, offset = 0 }) {
  async function request(path, payload, requestSignal = signal) {
    const timeout = AbortSignal.timeout(5500);
    const response = await fetch(endpoint + path, {
      signal: requestSignal ? AbortSignal.any([requestSignal, timeout]) : timeout,
      ...(payload && { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(payload) }),
    });
    const data = await response.json().catch(() => null);
    if (!response.ok || !data) {
      const error = new Error(data?.error || 'Open this address from the local SmartDroneScan server.');
      error.status = response.status;
      throw error;
    }
    return data;
  }

  async function waitForState(predicate, waitingForConnection = false) {
    const deadline = performance.now() + 22000;
    while (performance.now() < deadline) {
      signal.throwIfAborted();
      checkConnection();
      const state = await request('state').catch((error) => {
        if (!waitingForConnection || error.status !== 404) throw error;
      });
      const currentRun = state?.connected && state.runId === runId && state.controlMode === 'external';
      if (currentRun && predicate(state)) return state;
      if (!waitingForConnection && !currentRun) throw new Error('The workbench changed scenes, ended this run, or disconnected.');
      await new Promise((resolve) => setTimeout(resolve, 180));
    }
    throw new Error(waitingForConnection
      ? 'The local bridge could not start this flight. Check the workbench address and try again.'
      : 'The workbench stopped updating. Keep this flight tab visible and try again.');
  }

  await waitForState(() => true, true);
  signal.throwIfAborted();
  // Read the attachment reply even if the user stops during the request so the lease can be released.
  const name = recipe ? RECIPE_NAME : EXAMPLE_NAME;
  const attachment = await request('strategy/attach', { runId, name }, null);
  const lease = { runId, strategyId: attachment.id, strategyToken: attachment.strategyToken };
  const heartbeat = setInterval(() => request('strategy/heartbeat', lease).catch(() => {}), 2500);
  let moved = 0;

  try {
    progress({ status: 'connected' });
    for (let turn = 0; turn < steps; turn += 1) {
      const state = await waitForState((item) => item.readyForCommand);
      let arrived = false;
      let reason;
      const targets = recipe ? [{ target: recipeViewpoint(state, recipe[turn]) }] : planner.rank(state);
      for (const { target, gain } of targets) {
        signal.throwIfAborted();
        reason = validate?.(target);
        if (reason) continue;
        preview?.(target, offset + turn + 1, gain, targets.length);
        await new Promise((resolve) => setTimeout(resolve, 260));
        signal.throwIfAborted();
        const { commandId } = await request('commands', { ...target, ...lease });
        progress({ status: 'received', turn: offset + turn + 1 });
        const result = await waitForState(({ lastCommand }) => (
          lastCommand?.commandId === commandId && ['arrived', 'rejected'].includes(lastCommand.status)
        ));
        if (result.lastCommand.status === 'arrived') {
          if (axes.some((axis) => Math.abs(result.pose.position[axis] - state.pose.position[axis]) > 1e-6)) moved += 1;
          progress({ status: 'arrived', turn: offset + turn + 1 });
          arrived = true;
          break;
        }
        reason = result.lastCommand.reason;
        progress({ status: 'retry', reason, turn: offset + turn + 1 });
      }
      if (!arrived) throw new Error(reason || 'The scene had no usable viewpoints for the example.');
    }
    return { moved, steps };
  } finally {
    clearInterval(heartbeat);
    await request('strategy/release', lease, null).catch(() => {});
  }
}
