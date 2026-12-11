import assert from 'node:assert/strict';
import test from 'node:test';
import { SCENES } from '../simulator.mjs';
import { TriangleIndex } from '../spatial-geometry.mjs';
import {
  SpatialFlight, cameraBasis, cameraIntrinsics, createFlightWorld, relativeViewpoint, restoreReplay, sampleDepth, syntheticScene,
} from '../spatial-flight.mjs';

const close = (value, expected) => assert.ok(Math.abs(value - expected) < 1e-8, `${value} differs from ${expected}`);
const square = (x) => [x, 0, 0, x, 2, 0, x, 2, 2, x, 0, 0, x, 2, 2, x, 0, 2];

function studio() {
  const scene = SCENES[0];
  const { vertices, bounds, transform } = syntheticScene(scene);
  const world = createFlightWorld(scene, transform, bounds, vertices);
  const metadata = { id: scene.id, name: scene.name, fingerprint: 'test-studio' };
  return { world, metadata, flight: new SpatialFlight(world, metadata, 'test') };
}

test('swept sphere finds thin walls, edge grazing, and clear overflight', () => {
  const vertices = new Float32Array(square(2));
  const index = new TriangleIndex(vertices);
  assert.equal(index.blocked([0, 1, 1], [4, 1, 1], .10), true);
  assert.equal(index.blocked([0, 2.04, 2.04], [4, 2.04, 2.04], .10), true);
  assert.equal(index.blocked([2.08, 1, .1], [2.08, 1, 1.9], .10), true);
  assert.equal(index.blocked([2.12, 1, .1], [2.12, 1, 1.9], .10), false);
  assert.equal(index.blocked([0, 2.11, 1], [4, 2.11, 1], .10), false);
  assert.equal(index.blocked([2.08, 1, 1], [2.08, 1, 1], .10), true);
  assert.equal(index.ray([0, 1, 1], [1, 0, 0], 9), 2);
  assert.equal(index.ray([4, 1, 1], [-1, 0, 0], 9), 2);
  assert.equal(index.ray([0, 3, 1], [1, 0, 0], 9), null);
});

test('one clock interpolates diagonal reverse/strafe/climb and independent gimbal movement', () => {
  const { flight } = studio();
  const from = flight.pose;
  const target = relativeViewpoint(from, { forward: -.22, right: .21, up: .34, bodyTurn: .4, cameraTurn: -.76, cameraTilt: .21 });
  const { segment, reason } = flight.begin(target, 'diagonal');
  assert.equal(reason, undefined);
  assert.equal(flight.advance(segment.end / 2), false);
  for (const axis of 'xyz') close(flight.pose.position[axis], (from.position[axis] + target.position[axis]) / 2);
  close(flight.pose.bodyYaw, (from.bodyYaw + target.bodyYaw) / 2);
  close(flight.pose.cameraYaw, -.38);
  close(flight.pose.cameraPitch, from.cameraPitch + .105);
  assert.equal(flight.advance(segment.end), true);
  assert.deepEqual(flight.pose, target);
  assert.equal(flight.timeSeconds, segment.end);
  assert.equal(flight.segments.length, 1);
});

test('invalid destinations preserve the pose and the simulated time', () => {
  const { flight } = studio();
  const origin = flight.pose;
  assert.match(flight.begin({ ...origin, cameraPitch: 2 }).reason, /pitch/i);
  assert.match(flight.begin({ ...origin, position: { ...origin.position, y: -1 } }).reason, /bounds/i);
  assert.match(flight.begin({ ...origin, position: { ...origin.position, x: 4.5, y: .9, z: 11.5 } }).reason, /intersects/i);
  assert.match(flight.begin({ ...origin, position: { ...origin.position, y: NaN } }).reason, /finite/i);
  assert.equal(flight.advance(3), false);
  assert.equal(flight.pose, origin);
  assert.equal(flight.timeSeconds, 0);
  assert.deepEqual(flight.segments, []);
});

test('camera-only turns move through the shortest yaw wrap and maintain the optical basis', () => {
  const { flight } = studio();
  const first = flight.begin({ ...flight.pose, cameraYaw: 3.1 });
  flight.advance(first.segment.end);
  const second = flight.begin({ ...flight.pose, cameraYaw: -3.1 });
  flight.advance((second.segment.end - second.segment.start) / 2);
  close(Math.abs(flight.pose.cameraYaw), Math.PI);
  assert.deepEqual(flight.pose.position, flight.start.position);
  const { forward, right, up } = cameraBasis(flight.pose);
  for (const axis of [forward, right, up]) close(Math.hypot(...Object.values(axis)), 1);
  for (const [a, b] of [[forward, right], [forward, up], [up, right]]) {
    close(a.x * b.x + a.y * b.y + a.z * b.z, 0);
  }
});

test('the sparse camera depth uses axial range and preserves pixel-to-ray calibration', () => {
  const plane = new TriangleIndex(new Float32Array(square(2)));
  const pose = { position: { x: 0, y: 1, z: 1 }, cameraYaw: 0, cameraPitch: 0, bodyYaw: 0 };
  const { depth, points } = sampleDepth(plane, pose);
  assert.equal(depth.values.length, 16 * 9);
  assert.equal(depth.values[4 * depth.width + 8], 2);
  assert.ok(depth.values.includes(null));
  assert.ok(points.every(({ x }) => x === 2));
  const rgb = cameraIntrinsics();
  close(rgb.fx / rgb.width, depth.fx / depth.width);
  assert.equal(rgb.cx, 159.5);
});

test('export reproduces the completed segments and retains rejected commands separately', () => {
  const { flight, world, metadata } = studio();
  const target = relativeViewpoint(flight.pose, { right: .24, up: .15, cameraTurn: .2 });
  const result = flight.begin(target, 'first');
  flight.advance(result.segment.end);
  flight.recordCommand('first', 'arrived', 'model');
  flight.recordCommand('second', 'rejected', 'model', 'out of bounds');
  const exported = JSON.parse(JSON.stringify(flight.replay()));
  assert.deepEqual(restoreReplay(exported, world, metadata).replay(), exported);
  assert.throws(() => restoreReplay(exported, world, { ...metadata, fingerprint: 'different-glb' }), /scene used/);
  exported.segments[0].end += .2;
  assert.throws(() => restoreReplay(exported, world, metadata), /timestamp/);
});

test('a rejection observed during an unfinished move stays in the archive without moving its replay endpoint', () => {
  const { flight, world, metadata } = studio();
  const result = flight.begin(relativeViewpoint(flight.pose, { up: .55 }), 'still-moving');
  flight.advance(result.segment.end / 2);
  flight.recordCommand('concurrent', 'rejected', 'model', 'A flight command is already in progress.');
  const exported = JSON.parse(JSON.stringify(flight.replay()));
  const restored = restoreReplay(exported, world, metadata);
  assert.equal(restored.timeSeconds, 0);
  assert.ok(exported.recordedThroughSeconds > 0);
  assert.deepEqual(restored.replay(), exported);
});
