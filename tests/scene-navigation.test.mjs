import assert from 'node:assert/strict';
import test from 'node:test';
import { deriveSceneNavigation, parseSceneNavigation } from '../scene-navigation.mjs';
import { simulate } from '../simulator.mjs';

function quad(a, b, c, d) {
  return [...a, ...b, ...c, ...a, ...c, ...d];
}

function floor(x0, z0, x1, z1, y = 0, upward = true) {
  const a = [x0, y, z0];
  const b = [x0, y, z1];
  const c = [x1, y, z1];
  const d = [x1, y, z0];
  return upward ? quad(a, b, c, d) : quad(a, d, c, b);
}

function isObstacle(scene, x, y) {
  return scene.obstacles.some((point) => point.x === x && point.y === y);
}

test('world-space mesh import follows a floor footprint and routes around a thin wall', () => {
  const triangles = new Float32Array([
    ...floor(0, 0, 4, 5),
    ...floor(4, 1, 8, 4),
    ...floor(0, 0, 4, 5, -0.12, false),
    ...floor(4, 1, 8, 4, -0.12, false),
    ...quad([4, 0, 1], [4, 2, 1], [4, 2, 3], [4, 0, 3]),
    ...floor(6, 2.5, 7, 3.5, 2, false),
  ]);
  const result = deriveSceneNavigation(triangles, { cellSize: 0.5, cameraRange: 5 });
  const { scene, transform } = result;
  assert.deepEqual(result, deriveSceneNavigation(triangles, { cellSize: 0.5, cameraRange: 5 }));
  assert.deepEqual(transform, { originX: 0, originZ: 0, cellSize: 0.5, floorY: 0, flightY: 1 });
  assert.deepEqual([scene.width, scene.height], [16, 10]);
  assert.ok(scene.start.x < 8);
  assert.ok(isObstacle(scene, 14, 0), 'unsupported exterior');
  assert.ok(isObstacle(scene, 7, 4) && isObstacle(scene, 8, 4), 'thin wall exactly on a cell edge');
  assert.ok(!isObstacle(scene, 13, 5), 'overhead geometry above the flight slab');

  const target = { x: 10, y: 4 };
  const adapter = {
    id: 'across-divider',
    name: 'Across divider',
    description: 'Follows the opening in the imported wall.',
    select({ candidates }) {
      return candidates.find(({ position }) => position.x === target.x && position.y === target.y)?.position ?? null;
    },
  };
  for (const routePlanner of ['astar', 'bfs']) {
    const { frames } = simulate({
      scene, viewPolicy: adapter.id, routePlanner, steps: 30,
    }, { viewPolicies: [adapter] });
    const initial = frames[0];
    assert.deepEqual(initial.waypoint, target);
    assert.ok(!initial.visible.some(({ x, y }) => x === target.x && y === target.y));
    assert.ok(initial.path.some(({ x, y }) => x === 8 && y === 7), 'uses the open end of the divider');
    assert.ok(initial.path.every(({ x, y }) => !isObstacle(scene, x, y)));
    assert.ok(frames.some(({ position: { x, y } }) => x === target.x && y === target.y));
  }
});

test('auto-derived scene keeps the largest connected supported layer', () => {
  const triangles = [
    ...floor(0, 0, 4, 3),
    ...floor(5, 1, 6, 2),
    ...floor(0, 0, 4, 3, 3, false),
  ];
  const { scene } = deriveSceneNavigation(triangles, { cellSize: 0.5 });
  assert.ok(!isObstacle(scene, 7, 2));
  assert.ok(isObstacle(scene, 8, 2), 'unsupported gap is sealed');
  assert.ok(isObstacle(scene, 10, 2), 'a disconnected landing is excluded from navigation');
  assert.equal(simulate({ scene, steps: 120 }).metrics.totalCells, 48);
});

test('navigation JSON sets the grid, sensor, and world origin for the same simulation', () => {
  const json = {
    schema: 'smartdronescan-navigation-v1',
    width: 5, height: 3,
    start: { x: 0, y: 1 },
    obstacles: [{ x: 2, y: 0 }, { x: 2, y: 1 }],
    cameraRange: 4,
    transform: { originX: -4, originZ: 2, cellSize: 0.5, floorY: -1, flightY: 0.2 },
  };
  const fromText = parseSceneNavigation(JSON.stringify(json), { name: 'Explicit nav' });
  assert.equal(fromText.scene.name, 'Explicit nav');
  assert.deepEqual(fromText, parseSceneNavigation(json, { name: 'Explicit nav' }));
  assert.deepEqual(fromText.transform, json.transform);
  const { frames, metrics } = simulate({ scene: fromText.scene, steps: 30 });
  assert.equal(frames[0].position.x, 0);
  assert.ok(!frames[0].visible.some(({ x, y }) => x === 4 && y === 1));
  assert.equal(metrics.totalCells, 13);
  assert.equal(metrics.coverage, 1);
  assert.deepEqual(frames, simulate({ scene: fromText.scene, steps: 30 }).frames);
});

test('geometry and explicit navigation reject malformed or oversized inputs', () => {
  const input = floor(0, 0, 4, 4);
  assert.throws(() => deriveSceneNavigation(input, { cellSize: 0.01 }), /width and height/);
  assert.throws(() => deriveSceneNavigation(input, { floorY: 4 }), /floor faces/);
  assert.throws(() => deriveSceneNavigation([1, 2]), /world-space XYZ/);
  assert.throws(() => deriveSceneNavigation([...input.slice(0, -1), NaN]), /finite/);
  assert.throws(() => parseSceneNavigation({ schema: 'unrecognized' }), /schema/);
  const sidecar = {
    schema: 'smartdronescan-navigation-v1',
    width: 2, height: 2, cameraRange: 1, start: { x: 0, y: 0 }, obstacles: [],
    transform: { originX: 0, originZ: 0, cellSize: 1, floorY: 0, flightY: 1 },
  };
  assert.throws(() => parseSceneNavigation({ ...sidecar, obstacles: [{ x: 0, y: 0 }] }), /start must be free/);
  assert.throws(() => parseSceneNavigation({ ...sidecar, obstacles: [{ x: 5, y: 0 }] }), /in-bounds/);
  assert.throws(() => parseSceneNavigation({
    ...sidecar, transform: { ...sidecar.transform, flightY: 0 },
  }), /above floorY/);
});
