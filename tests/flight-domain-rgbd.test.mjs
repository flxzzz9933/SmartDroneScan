import assert from 'node:assert/strict';
import test from 'node:test';
import { parseWaypointRecipe, recipeViewpoint } from '../example-algorithm.mjs';
import { combineRgbdSurfaces, rgbdSurface } from '../rgbd-surface.mjs';
import { cameraIntrinsics, createFlightWorld, SpatialFlight, syntheticScene } from '../spatial-flight.mjs';

const pose = { position: { x: 0, y: 1, z: 0 }, bodyYaw: 0, cameraYaw: 0, cameraPitch: 0 };
const modelLayout = { width: 6, height: 4, obstacles: [], start: { x: 0, y: 1 } };
const mapLayout = { ...modelLayout, width: 4 };

test('a collision-free route cannot exit the map or cross unsupported floor between legal endpoints', () => {
  const { transform, bounds, vertices } = syntheticScene(modelLayout);
  const support = new Uint8Array(16).fill(1);
  support[5] = 0;
  const world = createFlightWorld(mapLayout, transform, bounds, vertices, { support });
  const flight = new SpatialFlight(world, { id: 'cropped' }, 'domain');
  const target = { ...flight.pose, position: { x: 2.5, y: .9, z: 1.5 } };
  const outside = { ...target, position: { x: 4.4, y: .9, z: 1.5 } };
  assert.ok(world.inFlightDomain(target.position, target.position));
  assert.ok(!world.collides(flight.pose.position, target.position));
  assert.ok(world.inBounds(outside.position));
  assert.match(flight.plan(target).reason, /leave the mapped flight area/);
  assert.match(flight.plan(outside).reason, /leave the mapped flight area/);
  assert.ok(flight.plan({ ...target, position: { x: .6, y: 1.1, z: 1.9 } }).segment);
});

test('the enclosed domain checks overhead and leaves open custom scenes flyable', () => {
  const { transform, bounds, vertices } = syntheticScene(modelLayout);
  assert.ok(createFlightWorld(modelLayout, transform, bounds, vertices).start);
  assert.throws(() => createFlightWorld(modelLayout, transform, bounds, vertices, { requireCeiling: true }), /No clear starting position/);
  const roof = new Float32Array([0, 2.5, 0, 6, 2.5, 0, 0, 2.5, 4, 6, 2.5, 0, 6, 2.5, 4, 0, 2.5, 4]);
  const enclosed = new Float32Array(vertices.length + roof.length);
  enclosed.set(vertices);
  enclosed.set(roof, vertices.length);
  const world = createFlightWorld(modelLayout, transform, bounds, enclosed, { requireCeiling: true });
  assert.ok(world.inFlightDomain(world.start.position, { x: 2, y: 1.6, z: 1.6 }));
  assert.equal(world.inFlightDomain(world.start.position, { x: 2, y: 2.47, z: 1.6 }), false);
});

test('RGB-D triangulation unprojects optical depth, keeps color, and excludes discontinuities', () => {
  const intrinsics = cameraIntrinsics(2, 2);
  const image = { width: 2, height: 2, data: Uint8ClampedArray.from([
    255, 0, 0, 255, 0, 255, 0, 255, 0, 0, 255, 255, 255, 255, 255, 255,
  ]) };
  const planar = rgbdSurface(pose, { ...intrinsics, values: [2, 2, 2, 2] }, image);
  assert.equal(planar.positions.length, 18);
  assert.deepEqual(Array.from(planar.colors.slice(0, 9)), [1, 0, 0, 0, 1, 0, 0, 0, 1]);
  for (let i = 0; i < planar.positions.length; i += 3) assert.equal(planar.positions[i], 2);
  const split = rgbdSurface(pose, { ...intrinsics, values: [2, 4, null, 2] }, image);
  assert.equal(split.positions.length, 0);
  const shifted = rgbdSurface({ ...pose, position: { ...pose.position, x: .5 } }, { ...intrinsics, values: [2, 2, 2, 2] }, image);
  assert.equal(combineRgbdSurfaces([planar, planar]).faces, 2);
  assert.equal(combineRgbdSurfaces([planar, shifted]).faces, 4);
  assert.equal(combineRgbdSurfaces([planar, shifted], 1).faces, 1);
});

test('the browser waypoint editor accepts numeric relative moves with bounded inputs', () => {
  const [move] = parseWaypointRecipe('[{"forward":0.2,"up":0.1,"cameraTilt":30}]');
  const state = { pose, runId: 'run-1', observationId: 7 };
  const target = recipeViewpoint(state, move);
  assert.deepEqual(target.position, { x: .2, y: 1.1, z: 0 });
  assert.equal(target.cameraPitch, Math.PI / 6);
  assert.equal(target.observationId, 7);
  assert.throws(() => parseWaypointRecipe('[{"execute":"launch something"}]'), /invalid field/);
  assert.throws(() => parseWaypointRecipe('[{"forward":2}]'), /invalid field/);
});
