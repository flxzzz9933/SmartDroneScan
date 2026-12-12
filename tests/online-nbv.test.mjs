import assert from 'node:assert/strict';
import test from 'node:test';
import { SpatialWorkbench } from '../spatial-workbench.mjs';
import { OnlineNBV, ObservationMetrics, EXAMPLE_VIEWPOINTS } from '../example-algorithm.mjs';
import { SCENES } from '../simulator.mjs';
import {
  SpatialFlight, cameraBasis, cameraIntrinsics, createFlightWorld, sampleDepth, syntheticScene,
} from '../spatial-flight.mjs';

function observation(openLeft, gimbalEnabled = true) {
  const pose = { position: { x: 0, y: 1, z: 0 }, bodyYaw: 0, cameraYaw: 0, cameraPitch: 0 };
  const depth = { ...cameraIntrinsics(16, 9), values: Array.from({ length: 144 }, (_, i) =>
    (i % 16 < 8) === openLeft ? 3 : .2) };
  const scene = { bodyRadius: .1, bounds: { min: { x: -5, y: 0, z: -5 }, max: { x: 5, y: 3, z: 5 } } };
  return { runId: 'same-run', observationId: 0, pose, camera: { ...cameraBasis(pose), depth }, scene, gimbalEnabled };
}

test('mirroring measured clearance changes the next translation at an identical pose and step', () => {
  const left = new OnlineNBV().rank(observation(true));
  const right = new OnlineNBV().rank(observation(false));
  assert.ok(left[0].target.position.z < 0 && right[0].target.position.z > 0);
  assert.ok(left.length > 2 && left[0].gain > 0);
  assert.deepEqual(new OnlineNBV().rank(observation(true)), left);
});

test('low novelty widens the next sweep with the same pose and depth', () => {
  const state = observation(true);
  const rank = (newVoxels) => new OnlineNBV().rank({ ...state, metrics: { depthHits: 144, newVoxels } });
  assert.notDeepEqual(rank(5)[0].target, rank(140)[0].target);
});

test('missing depth falls back to rotation and a disabled gimbal keeps the optical axis level', () => {
  const state = observation(true, false);
  state.camera.depth.values.fill(null);
  const [{ target }] = new OnlineNBV().rank(state);
  assert.deepEqual(target.position, state.pose.position);
  assert.notEqual(target.bodyYaw, state.pose.bodyYaw);
  assert.equal(target.cameraPitch, 0);
  assert.equal(target.cameraYaw, 0);
});

test('the metric counts surface cells once and reports incremental path length', () => {
  const metrics = new ObservationMetrics();
  const a = { x: 0, y: 0, z: 0 }, b = { x: -.01, y: 0, z: 0 };
  assert.equal(metrics.record({ position: a }, 0, [a, a]).newVoxels, 1);
  const row = metrics.record({ position: b }, 1, [a, b, b]);
  assert.equal(row.distanceM, .01);
  assert.equal(row.depthHits, 3);
  assert.equal(row.observedVoxels, 2);
  assert.equal(row.newVoxels, 1);
  assert.equal(metrics.record({ position: a }, 2, [a]).distanceM, .02);
});

test('online decisions execute against swept geometry and export a metric at every arrival', () => {
  const layout = SCENES[0];
  const { vertices, bounds, transform } = syntheticScene(layout);
  const world = createFlightWorld(layout, transform, bounds, vertices);
  const flight = new SpatialFlight(world, { id: layout.id }, 'run');
  const planner = new OnlineNBV();
  const metrics = new ObservationMetrics();
  flight.metrics = metrics.rows;
  const { position, bodyYaw, cameraPitch } = flight.pose;
  assert.equal(flight.plan({ position, bodyYaw }).segment.to.cameraPitch, cameraPitch);
  assert.equal(flight.plan({ position, bodyYaw, cameraYaw: .4 }).segment.to.cameraPitch, cameraPitch);
  for (let observationId = 0; observationId <= EXAMPLE_VIEWPOINTS; observationId++) {
    const { pose, scene, runId, timeSeconds } = flight;
    const { points, depth } = sampleDepth(world.index, pose);
    const row = metrics.record(pose, timeSeconds, points);
    if (observationId === EXAMPLE_VIEWPOINTS) break;
    const ranked = planner.rank({ pose, scene, runId, observationId, camera: { ...cameraBasis(pose), depth }, metrics: row });
    const { target } = ranked.find(({ target }) => !flight.plan(target).reason);
    assert.equal(target.observationId, observationId);
    assert.ok(flight.begin(target).segment);
    assert.equal(flight.advance(10), true);
  }
  const replay = flight.replay();
  assert.equal(replay.metrics.length, EXAMPLE_VIEWPOINTS + 1);
  assert.ok(replay.metrics.at(-1).observedVoxels > replay.metrics[0].observedVoxels);
  for (const f of [p => p.position.y, p => p.bodyYaw, p => p.cameraPitch, p => p.cameraYaw]) {
    assert.ok(new Set(replay.segments.map(({ to }) => f(to))).size > 1);
  }
});

test('preflight gimbal changes replace observation zero without retaining the preview or its depth hits', (t) => {
  const elements = new Map();
  const getElementById = (id) => {
    if (!elements.has(id)) elements.set(id, { removeAttribute() {} });
    return elements.get(id);
  };
  const oldDocument = globalThis.document;
  globalThis.document = { getElementById };
  t.after(() => { if (oldDocument) globalThis.document = oldDocument; else delete globalThis.document; });
  const layout = SCENES[0];
  const { vertices, bounds, transform } = syntheticScene(layout);
  const world = createFlightWorld(layout, transform, bounds, vertices);
  const bench = Object.assign(Object.create(SpatialWorkbench.prototype), {
    world, layout, metadata: { id: layout.id }, gimbal: true, controlMode: 'external',
    views: { captureSpatial: () => ({}) }, surfaceFromPixels() {}, showControls() {}, updateConnection() {},
    stop() {}, releaseInputs() {}, status() {}, draw() {},
  });
  bench.reset();
  const original = bench.flight.runId;
  bench.nextWaypoint = { target: bench.flight.pose };
  bench.toggleGimbal();
  const level = bench.flight.pose;
  assert.notEqual(bench.flight.runId, original);
  assert.equal(level.cameraPitch, 0);
  assert.equal(bench.nextWaypoint, null);
  assert.equal(bench.samples.length, 1);
  assert.equal(bench.planner.visits.length, 1);
  assert.equal(bench.observationId, 0);
  const expected = new ObservationMetrics().record(level, 0, sampleDepth(world.index, level).points);
  assert.deepEqual(bench.exportReplay().metrics, [expected]);
  assert.equal(bench.flight.segments.length, 0);
  assert.equal(bench.flight.commandHistory.length, 0);
  for (let i = 0; i < EXAMPLE_VIEWPOINTS; i++) {
    const ranked = bench.planner.rank({ ...bench.observation, gimbalEnabled: false });
    const { target } = ranked.find(({ target }) => !bench.flight.plan(target).reason);
    assert.equal(target.cameraPitch, 0);
    assert.equal(target.cameraYaw, 0);
    bench.flight.begin(target, 'level-' + i);
    assert.ok(bench.flight.advance(10));
    bench.capture();
  }
  assert.equal(bench.flight.segments.length, EXAMPLE_VIEWPOINTS);
  assert.equal(bench.observationId, EXAMPLE_VIEWPOINTS);
  assert.equal(bench.exportReplay().metrics.length, EXAMPLE_VIEWPOINTS + 1);
  bench.reset();
  bench.toggleGimbal();
  assert.equal(bench.flight.pose.cameraPitch, world.start.cameraPitch);
  assert.equal(bench.flight.timeSeconds, 0);
  assert.equal(bench.observationId, 0);
  assert.equal(bench.samples.length, 1);
  const runId = bench.flight.runId;
  bench.flight.begin({ ...world.start, cameraPitch: .4 }, 'first');
  bench.flight.advance(1);
  bench.start = (pose) => bench.flight.begin(pose, 'level').segment;
  bench.toggleGimbal();
  assert.equal(bench.flight.runId, runId);
  assert.equal(bench.flight.segment.to.cameraPitch, 0);
  assert.equal(bench.flight.segments.length, 1);
});
