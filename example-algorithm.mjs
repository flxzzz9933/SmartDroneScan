import { PITCH_LIMIT, relativeViewpoint, wrapAngle } from './spatial-flight.mjs';

export const EXAMPLE_NAME = 'Depth survey · browser example';
export const EXAMPLE_VIEWPOINTS = 6;
export const RECIPE_NAME = 'Waypoint recipe · browser client';
export const DEFAULT_RECIPE = [
  { forward: .24, right: .08, up: .06, bodyTurn: 8, cameraTurn: 12, cameraTilt: 6 },
  { forward: .16, right: -.10, up: -.04, bodyTurn: -12, cameraTurn: -20, cameraTilt: -14 },
  { forward: -.20, right: .05, up: .04, bodyTurn: 10, cameraTurn: 8, cameraTilt: 10 },
];

const axes = ['x', 'y', 'z'];
const neighbors = [[0, 0], [1, 0], [-1, 0], [0, 1], [0, -1]];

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

export function exampleViewpoints(state, turn, trail = []) {
  const { runId, observationId, pose, camera, scene } = state;
  const { depth } = camera;
  const { min, max } = scene.bounds;
  const gimbal = state.gimbalEnabled !== false;
  const direction = turn % 2 === 0 ? 1 : -1;
  const angles = {
    runId, observationId, bodyYaw: wrapAngle(pose.bodyYaw + (gimbal ? .09 : .28) * direction),
    cameraYaw: gimbal ? wrapAngle(pose.cameraYaw + .24 * direction) : 0,
    cameraPitch: gimbal ? Math.max(-PITCH_LIMIT, Math.min(PITCH_LIMIT, -.14 + .24 * direction)) : 0,
  };
  if (turn >= 3 && trail.length >= 4) {
    const position = trail[EXAMPLE_VIEWPOINTS - turn - 1];
    const yaw = Math.atan2(position.z - pose.position.z, position.x - pose.position.x);
    return [{ ...angles, position, bodyYaw: wrapAngle(yaw) }];
  }
  const candidates = [];
  for (let y = 1; y < depth.height - 1; y += 1) {
    for (let x = 1; x < depth.width - 1; x += 1) {
      const seen = neighbors.map(([dx, dy]) => depth.values[(y + dy) * depth.width + x + dx]);
      if (seen.some((distance) => distance === null)) continue;
      const clearance = Math.min(...seen);
      const u = (x - depth.cx) / depth.fx;
      const v = (depth.cy - y) / depth.fy;
      for (const distance of [.45, .24]) {
        const step = Math.min(distance, clearance - .28);
        if (step < .14) continue;
        const position = Object.fromEntries(axes.map((axis) => [
          axis, pose.position[axis] + step * (camera.forward[axis] + u * camera.right[axis] + v * camera.up[axis]),
        ]));
        if (!axes.every((axis) => min[axis] + scene.bodyRadius <= position[axis] && position[axis] <= max[axis] - scene.bodyRadius)) continue;
        const score = step - .24 * Math.abs(u - .16 * direction) - .18 * Math.abs(v);
        candidates.push({ position, score });
      }
    }
  }
  const moves = [];
  candidates.sort((a, b) => b.score - a.score);
  for (const { position } of candidates) {
    if (moves.some((move) => Math.hypot(...axes.map((axis) => move.position[axis] - position[axis])) < .075)) continue;
    moves.push({ ...angles, position });
    if (moves.length === 9) break;
  }
  return [...moves, {
    ...angles, position: pose.position,
    bodyYaw: gimbal ? angles.bodyYaw : wrapAngle(pose.bodyYaw + .65 * direction),
    cameraYaw: gimbal ? wrapAngle(pose.cameraYaw + .65 * direction) : 0,
  }];
}

export async function runExampleAlgorithm({ endpoint, runId, signal, checkConnection, progress, validate, preview,
  recipe = null }) {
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
  const trail = [];
  const steps = recipe?.length ?? EXAMPLE_VIEWPOINTS;
  try {
    progress({ status: 'connected' });
    for (let turn = 0; turn < steps; turn += 1) {
      const state = await waitForState((item) => item.readyForCommand);
      if (!trail.length) trail.push(state.pose.position);
      let arrived = false;
      let reason;
      const targets = recipe ? [recipeViewpoint(state, recipe[turn])] : exampleViewpoints(state, turn, trail);
      for (const target of targets) {
        signal.throwIfAborted();
        reason = validate?.(target);
        if (reason) continue;
        preview?.(target, turn + 1);
        await new Promise((resolve) => setTimeout(resolve, 260));
        signal.throwIfAborted();
        const { commandId } = await request('commands', { ...target, ...lease });
        progress({ status: 'received', turn: turn + 1 });
        const result = await waitForState(({ lastCommand }) => (
          lastCommand?.commandId === commandId && ['arrived', 'rejected'].includes(lastCommand.status)
        ));
        if (result.lastCommand.status === 'arrived') {
          if (axes.some((axis) => Math.abs(result.pose.position[axis] - state.pose.position[axis]) > 1e-6)) moved += 1;
          progress({ status: 'arrived', turn: turn + 1 });
          trail.push(result.pose.position);
          arrived = true;
          break;
        }
        reason = result.lastCommand.reason;
        progress({ status: 'retry', reason, turn: turn + 1 });
      }
      if (!arrived) throw new Error(reason || 'The scene had no usable viewpoints for the example.');
    }
    return { moved, steps };
  } finally {
    clearInterval(heartbeat);
    await request('strategy/release', lease, null).catch(() => {});
  }
}
