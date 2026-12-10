import assert from 'node:assert/strict';
import test from 'node:test';
import {
  MAX_STEPS, ROUTE_PLANNERS, SCENES, VIEW_POLICIES, simulate,
} from '../simulator.mjs';

const key = ({ x, y }) => `${x},${y}`;
const manhattan = (a, b) => Math.abs(a.x - b.x) + Math.abs(a.y - b.y);

function shortestDistances(scene, start) {
  const blocked = new Set(scene.obstacles.map(key));
  const search = [{ position: start, distance: 0 }];
  const distances = new Map([[key(start), 0]]);
  for (const { position, distance } of search) {
    const { x, y } = position;
    const neighbors = [{ x, y: y - 1 }, { x: x - 1, y }, { x, y: y + 1 }, { x: x + 1, y }];
    for (const next of neighbors) {
      if (next.x < 0 || next.y < 0 || next.x >= scene.width || next.y >= scene.height) continue;
      const cell = key(next);
      if (blocked.has(cell) || distances.has(cell)) continue;
      distances.set(cell, distance + 1);
      search.push({ position: next, distance: distance + 1 });
    }
  }
  return distances;
}

function verifyRun(run) {
  const { scene, budget, frames, metrics } = run;
  const seen = new Set();
  const blocked = new Set(scene.obstacles.map(key));
  const totalCells = scene.width * scene.height - blocked.size;
  const isFree = ({ x, y }) => (
    x >= 0 && x < scene.width && y >= 0 && y < scene.height && !blocked.has(key({ x, y }))
  );
  assert.deepEqual(frames[0].position, scene.start);

  for (const [i, frame] of frames.entries()) {
    assert.equal(frame.step, i);
    assert.equal(frame.distance, i);
    assert.ok(isFree(frame.position));
    assert.ok(frame.visible.some((position) => key(position) === key(frame.position)));
    for (const position of frame.visible) {
      const dx = frame.position.x - position.x;
      const dy = frame.position.y - position.y;
      assert.ok(isFree(position));
      assert.ok(dx * dx + dy * dy <= scene.cameraRange * scene.cameraRange);
      seen.add(key(position));
    }
    assert.deepEqual(new Set(frame.observed.map(key)), seen);
    assert.equal(frame.observed.length, seen.size);
    assert.equal(frame.coverage, seen.size / totalCells);
    assert.deepEqual(frame.path[0], frame.position);

    if (frame.waypoint) {
      assert.deepEqual(frame.path.at(-1), frame.waypoint);
      assert.ok(frame.path.length > 1);
    } else {
      assert.equal(frame.path.length, 1);
    }
    frame.path.forEach((point, j) => {
      assert.ok(isFree(point));
      if (j > 0) assert.equal(manhattan(point, frame.path[j - 1]), 1);
    });

    const prev = frames[i - 1];
    if (prev) {
      assert.ok(prev.waypoint);
      assert.deepEqual(frame.position, prev.path[1]);
      assert.equal(manhattan(frame.position, prev.position), 1);
      assert.ok(frame.expanded >= prev.expanded);
      assert.equal(frame.waypoints, prev.waypoints + Number(key(frame.position) === key(prev.waypoint)));
    } else {
      assert.equal(frame.waypoints, 0);
    }

    if (frame.waypoint && (!prev || frame.expanded > prev.expanded)) {
      const optimum = shortestDistances(scene, frame.position).get(key(frame.waypoint));
      assert.equal(frame.path.length - 1, optimum);
      assert.ok(frame.expanded - (prev?.expanded ?? 0) >= frame.path.length);
    }
  }

  const last = frames.at(-1);
  assert.equal(metrics.totalCells, totalCells);
  assert.equal(metrics.observedCells, seen.size);
  assert.equal(metrics.coverage, last.coverage);
  assert.equal(metrics.distance, last.distance);
  assert.equal(metrics.steps, last.step);
  assert.equal(metrics.expanded, last.expanded);
  assert.equal(metrics.waypoints, last.waypoints);
  assert.ok(metrics.steps <= budget);
  if (run.termination === 'budget') assert.equal(metrics.steps, budget);
  if (run.termination === 'complete') assert.equal(metrics.coverage, 1);
}

test('all 18 combinations produce legal, shortest routes and consistent coverage', () => {
  for (const scene of SCENES) {
    const { id: sceneId, start, width, height, obstacles } = scene;
    assert.equal(shortestDistances(scene, start).size, width * height - obstacles.length);
    for (const { id: viewPolicy } of VIEW_POLICIES) {
      for (const { id: routePlanner } of ROUTE_PLANNERS) {
        verifyRun(simulate({ sceneId, viewPolicy, routePlanner, steps: 32 }));
      }
    }
  }
});

test('initial scan respects Euclidean range, solid obstacles, and blocked corners', () => {
  const run = simulate({ sceneId: 'studio', steps: 0 });
  const visible = new Set(run.frames[0].visible.map(key));
  assert.deepEqual(run.frames[0].position, { x: 1, y: 12 });
  assert.ok(visible.has('1,8'));
  assert.ok(visible.has('2,10'));
  assert.ok(!visible.has('1,7'));
  assert.ok(!visible.has('3,11')); // Occupied cell.
  assert.ok(!visible.has('4,10')); // Free cell behind a block.
  assert.ok(!visible.has('3,10')); // The sight line touches a block corner.
  assert.equal(run.termination, 'budget');
  assert.equal(run.frames.length, 1);
  assert.equal(run.metrics.expanded, 0);
  assert.equal(run.metrics.distance, 0);
  assert.equal(run.frames[0].waypoint, null);
  verifyRun(run);
});

test('view policies make different initial choices under identical scene and route planner', () => {
  const runs = VIEW_POLICIES.map(({ id }) => (
    simulate({ sceneId: 'studio', viewPolicy: id, routePlanner: 'astar', steps: 32 })
  ));
  assert.equal(new Set(runs.map((run) => key(run.frames[0].waypoint))).size, VIEW_POLICIES.length);
  assert.equal(new Set(runs.map((run) => run.metrics.observedCells)).size, VIEW_POLICIES.length);
  for (const run of runs) {
    assert.deepEqual(run.scene, runs[0].scene);
    assert.deepEqual(run.frames[0].visible, runs[0].frames[0].visible);
    assert.equal(run.budget, runs[0].budget);
    assert.equal(run.metrics.steps, runs[0].metrics.steps);
  }
});

test('route planners agree on a shortest obstacle detour, with distinct search work', () => {
  const options = { sceneId: 'offices', viewPolicy: 'gain', steps: 1 };
  const astar = simulate({ ...options, routePlanner: 'astar' });
  const bfs = simulate({ ...options, routePlanner: 'bfs' });
  const first = astar.frames[0];
  const sharedGoal = first.waypoint;
  assert.deepEqual(bfs.frames[0].waypoint, sharedGoal);
  assert.equal(first.path.length, bfs.frames[0].path.length);
  assert.ok(first.path.length - 1 > manhattan(first.position, sharedGoal));
  assert.ok(astar.metrics.expanded < bfs.metrics.expanded);
  verifyRun(astar);
  verifyRun(bfs);
});

test('runs are deterministic, budget preserves the replay prefix, and full coverage stops early', () => {
  const options = { sceneId: 'studio', viewPolicy: 'balanced', routePlanner: 'astar' };
  const short = simulate({ ...options, steps: 10 });
  const full = simulate({ ...options, steps: MAX_STEPS });
  assert.deepEqual(simulate({ ...options, steps: 10 }), short);
  assert.deepEqual(short.frames.slice(0, -1), full.frames.slice(0, short.metrics.steps));
  assert.deepEqual(short.frames.at(-1).position, full.frames[short.metrics.steps].position);
  assert.equal(full.termination, 'complete');
  assert.ok(full.metrics.steps < MAX_STEPS);
  assert.equal(full.frames.at(-1).waypoint, null);
  verifyRun(full);
});

test('invalid IDs and budget values are rejected', () => {
  assert.throws(() => simulate({ sceneId: 'invalid' }), /Unknown scene/);
  assert.throws(() => simulate({ viewPolicy: 'invalid' }), /Unknown viewpoint policy/);
  assert.throws(() => simulate({ routePlanner: 'invalid' }), /Unknown route planner/);
  for (const steps of [-1, 2.5, MAX_STEPS + 1, NaN, '20']) {
    assert.throws(() => simulate({ steps }), /Steps must be an integer/);
  }
});

test('a call can select custom policies and planners through the public grid adapters', () => {
  const viewPolicy = {
    id: 'test-view', name: 'Test view', description: 'Choose a cell above the start.',
    select({ scene, position, observed, candidates, step }) {
      assert.equal(scene.id, 'studio');
      assert.deepEqual(position, scene.start);
      assert.ok(observed.some((cell) => key(cell) === key(position)));
      assert.equal(step, 0);
      const candidate = candidates.find((entry) => key(entry.position) === '1,11');
      assert.equal(candidate.distance, 1);
      assert.ok(candidate.gain > 0 && candidate.visible.length >= candidate.gain);
      return { ...candidate.position };
    },
  };
  const routePlanner = {
    id: 'test-route', name: 'Test route', description: 'Take a valid longer route.',
    plan({ start, goal, neighbors }) {
      const left = neighbors(start).find(({ x, y }) => x === start.x - 1 && y === start.y);
      const corner = neighbors(left).find(({ x, y }) => x === left.x && y === goal.y);
      assert.ok(neighbors(corner).some((cell) => key(cell) === key(goal)));
      assert.deepEqual(neighbors({ x: -1, y: 0 }), []);
      return { path: [start, left, corner, goal], expanded: 4 };
    },
  };
  const options = { viewPolicy: viewPolicy.id, routePlanner: routePlanner.id, steps: 3 };
  const run = simulate(options, { viewPolicies: [viewPolicy], routePlanners: [routePlanner] });
  assert.deepEqual(run.frames.map(({ position }) => key(position)), ['1,12', '0,12', '0,11', '1,11']);
  assert.equal(run.metrics.waypoints, 1);
  assert.equal(run.metrics.expanded, 4);
  assert.equal(run.viewPolicy.id, viewPolicy.id);
  assert.equal(run.routePlanner.id, routePlanner.id);
  assert.deepEqual(JSON.parse(JSON.stringify(run)), run);
  assert.throws(() => simulate(options), /Unknown viewpoint policy/);
});

test('invalid adapter outputs and reserved IDs are rejected', () => {
  const options = { viewPolicy: 'nearest', routePlanner: 'custom', steps: 1 };
  const invalidRoutes = [
    [({ start, goal }) => [start, { x: -1, y: 12 }, goal], /out-of-bounds/],
    [({ start, goal }) => [start, { x: 1, y: 12.5 }, goal], /out-of-bounds/],
    [({ start, goal }) => [start, { x: 3, y: 11 }, goal], /occupied/],
    [({ start, goal }) => [start, { x: 2, y: 11 }, goal], /non-adjacent/],
    [({ goal }) => [goal], /start and end/],
  ];
  for (const [makePath, expected] of invalidRoutes) {
    const routePlanners = [{
      id: 'custom', name: 'Custom', description: 'Invalid route fixture.',
      plan: (context) => ({ path: makePath(context), expanded: 2 }),
    }];
    assert.throws(() => simulate(options, { routePlanners }), expected);
  }
  const invalidPolicy = {
    id: 'custom-view', name: 'Custom view', description: 'Returns the current cell.',
    select: ({ position }) => position,
  };
  assert.throws(() => simulate({ viewPolicy: invalidPolicy.id }, { viewPolicies: [invalidPolicy] }), /candidate/);
  assert.throws(() => simulate({}, { viewPolicies: [{ ...invalidPolicy, id: 'nearest' }] }), /Duplicate/);
});
