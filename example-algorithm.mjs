import { PITCH_LIMIT, wrapAngle } from './spatial-flight.mjs';

export const EXAMPLE_NAME = 'Depth survey · browser example';
export const EXAMPLE_VIEWPOINTS = 6;

const axes = ['x', 'y', 'z'];
const neighbors = [[0, 0], [1, 0], [-1, 0], [0, 1], [0, -1]];

export function exampleViewpoints(state, turn) {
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
  const candidates = [];
  for (let y = 1; y < depth.height - 1; y += 1) {
    for (let x = 1; x < depth.width - 1; x += 1) {
      const clearance = Math.min(...neighbors.map(([dx, dy]) => depth.values[(y + dy) * depth.width + x + dx] ?? depth.maxDepth));
      const step = Math.min(.45, clearance - .28);
      if (step < .14) continue;
      const u = (x - depth.cx) / depth.fx;
      const v = (depth.cy - y) / depth.fy;
      const position = Object.fromEntries(axes.map((axis) => [
        axis, pose.position[axis] + step * (camera.forward[axis] + u * camera.right[axis] + v * camera.up[axis]),
      ]));
      if (!axes.every((axis) => min[axis] + scene.bodyRadius <= position[axis] && position[axis] <= max[axis] - scene.bodyRadius)) continue;
      const score = step - .24 * Math.abs(u - .16 * direction) - .18 * Math.abs(v);
      candidates.push({ position, score });
    }
  }
  const moves = candidates.sort((a, b) => b.score - a.score).slice(0, 3).map(({ position }) => ({ ...angles, position }));
  return [...moves, {
    ...angles, position: pose.position,
    bodyYaw: gimbal ? angles.bodyYaw : wrapAngle(pose.bodyYaw + .65 * direction),
    cameraYaw: gimbal ? wrapAngle(pose.cameraYaw + .65 * direction) : 0,
  }];
}

export async function runExampleAlgorithm({ endpoint, runId, signal, checkConnection, progress }) {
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
  const attachment = await request('strategy/attach', { runId, name: EXAMPLE_NAME }, null);
  const lease = { runId, strategyId: attachment.id, strategyToken: attachment.strategyToken };
  const heartbeat = setInterval(() => request('strategy/heartbeat', lease).catch(() => {}), 2500);
  let moved = 0;
  try {
    progress({ status: 'connected' });
    for (let turn = 0; turn < EXAMPLE_VIEWPOINTS; turn += 1) {
      const state = await waitForState((item) => item.readyForCommand);
      let arrived = false;
      let reason;
      for (const target of exampleViewpoints(state, turn)) {
        signal.throwIfAborted();
        const { commandId } = await request('commands', { ...target, ...lease });
        progress({ status: 'received', turn: turn + 1 });
        const result = await waitForState(({ lastCommand }) => (
          lastCommand?.commandId === commandId && ['arrived', 'rejected'].includes(lastCommand.status)
        ));
        if (result.lastCommand.status === 'arrived') {
          if (axes.some((axis) => Math.abs(result.pose.position[axis] - state.pose.position[axis]) > 1e-6)) moved += 1;
          progress({ status: 'arrived', turn: turn + 1 });
          arrived = true;
          break;
        }
        reason = result.lastCommand.reason;
        progress({ status: 'retry', reason, turn: turn + 1 });
      }
      if (!arrived) throw new Error(reason || 'The scene had no usable viewpoints for the example.');
    }
    return { moved };
  } finally {
    clearInterval(heartbeat);
    await request('strategy/release', lease, null).catch(() => {});
  }
}
