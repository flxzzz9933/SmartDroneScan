import { validateSceneDescriptor } from './scene-navigation.mjs';

const DEFAULT_STEPS = 32;
export const MAX_STEPS = 120;

const DIRECTIONS = [[1, 0], [0, 1], [-1, 0], [0, -1]];

function defineScene({ id, name, description, width, height, start, cameraRange, blocks }) {
  const obstacles = [];
  for (const [x, y, blockWidth, blockHeight] of blocks) {
    for (let row = y; row < y + blockHeight; row += 1) {
      for (let column = x; column < x + blockWidth; column += 1) {
        obstacles.push(Object.freeze({ x: column, y: row }));
      }
    }
  }
  return Object.freeze({
    id, name, description, width, height, start: Object.freeze(start),
    cameraRange, obstacles: Object.freeze(obstacles),
  });
}

export const SCENES = Object.freeze([
  defineScene({
    id: 'studio',
    name: 'Design Studio',
    description: 'An open studio with equipment islands and a divider.',
    width: 19,
    height: 14,
    start: { x: 1, y: 12 },
    cameraRange: 4,
    blocks: [[3, 2, 5, 2], [11, 2, 4, 3], [5, 6, 3, 3], [10, 6, 1, 5],
      [13, 8, 4, 2], [3, 11, 3, 1]],
  }),
  defineScene({
    id: 'warehouse',
    name: 'Warehouse',
    description: 'Long shelf rows leave narrow aisles and two cross aisles.',
    width: 22,
    height: 16,
    start: { x: 1, y: 14 },
    cameraRange: 4,
    blocks: [[4, 2, 2, 10], [8, 4, 2, 10], [12, 2, 2, 10], [16, 4, 2, 10],
      [19, 2, 2, 4], [19, 10, 2, 3]],
  }),
  defineScene({
    id: 'offices',
    name: 'Office Suite',
    description: 'Dividing walls and doorways connect rooms to shared space.',
    width: 21,
    height: 16,
    start: { x: 1, y: 14 },
    cameraRange: 4,
    blocks: [[7, 0, 1, 4], [7, 5, 1, 6], [7, 12, 1, 4], [3, 7, 4, 1],
      [0, 7, 2, 1], [8, 7, 6, 1], [15, 7, 6, 1], [14, 0, 1, 3],
      [14, 4, 1, 7], [14, 12, 1, 4], [2, 2, 3, 2],
      [10, 3, 2, 2], [16, 2, 3, 2], [3, 10, 2, 2], [9, 10, 3, 1],
      [16, 11, 3, 2]],
  }),
]);

function manhattan(a, b) {
  return Math.abs(a.x - b.x) + Math.abs(a.y - b.y);
}

const viewPolicies = [
  {
    id: 'nearest',
    name: 'Nearest useful view',
    description: 'Prefer the nearest viewpoint that can see unobserved cells.',
    score: ({ distance }) => -distance,
  },
  {
    id: 'gain',
    name: 'Maximum coverage gain',
    description: 'Prefer the viewpoint that can see the most unobserved cells.',
    score: ({ gain }) => gain,
  },
  {
    id: 'balanced',
    name: 'Gain per travel cost',
    description: 'Discount expected coverage gain by estimated travel distance.',
    score: ({ gain, distance }) => gain / (1 + distance),
  },
];

function buildPath(parents, goal) {
  const path = [goal];
  while (parents[path.at(-1)] !== path.at(-1)) {
    path.push(parents[path.at(-1)]);
  }
  return path.reverse();
}

function breadthFirst(grid, start, goal) {
  const parents = new Int32Array(grid.points.length).fill(-1);
  parents[start] = start;
  const queue = [start];
  let expanded = 0;

  for (let head = 0; head < queue.length; head += 1) {
    const current = queue[head];
    expanded += 1;
    if (current === goal) return { path: buildPath(parents, goal), expanded };

    for (const next of grid.neighbors[current]) {
      if (parents[next] !== -1) continue;
      parents[next] = current;
      queue.push(next);
    }
  }
  return { path: [], expanded };
}

function aStar(grid, start, goal) {
  const parents = new Int32Array(grid.points.length).fill(-1);
  const costs = new Float64Array(grid.points.length).fill(Infinity);
  parents[start] = start;
  costs[start] = 0;
  const estimate = (cell) => manhattan(grid.points[cell], grid.points[goal]);
  const frontier = [{ cell: start, cost: 0, remaining: estimate(start) }];
  let expanded = 0;

  while (frontier.length > 0) {
    // Keep earlier insertions first when both priority keys are equal.
    let best = 0;
    for (let i = 1; i < frontier.length; i += 1) {
      const candidate = frontier[i];
      const leader = frontier[best];
      const priority = candidate.cost + candidate.remaining;
      const bestPriority = leader.cost + leader.remaining;
      if (priority < bestPriority ||
        (priority === bestPriority && candidate.remaining < leader.remaining)) best = i;
    }
    const [{ cell, cost }] = frontier.splice(best, 1);
    if (cost !== costs[cell]) continue;
    expanded += 1;
    if (cell === goal) return { path: buildPath(parents, goal), expanded };

    for (const next of grid.neighbors[cell]) {
      const nextCost = cost + 1;
      if (nextCost >= costs[next]) continue;
      costs[next] = nextCost;
      parents[next] = cell;
      frontier.push({ cell: next, cost: nextCost, remaining: estimate(next) });
    }
  }
  return { path: [], expanded };
}

const routePlanners = [
  {
    id: 'astar',
    name: 'A*',
    description: 'Find shortest paths using Manhattan distance to guide the search.',
    plan: aStar,
  },
  {
    id: 'bfs',
    name: 'Breadth-first search',
    description: 'Find shortest paths by exploring cells in order of travel distance.',
    plan: breadthFirst,
  },
];

function descriptor({ id, name, description }) {
  return Object.freeze({ id, name, description });
}

export const VIEW_POLICIES = Object.freeze(viewPolicies.map(descriptor));
export const ROUTE_PLANNERS = Object.freeze(routePlanners.map(descriptor));

function hasLineOfSight(from, to, blocked, width) {
  const dx = Math.abs(to.x - from.x);
  const dy = Math.abs(to.y - from.y);
  const stepX = Math.sign(to.x - from.x);
  const stepY = Math.sign(to.y - from.y);
  let { x, y } = from;
  let crossedX = 0;
  let crossedY = 0;

  while (crossedX < dx || crossedY < dy) {
    const nextBoundary = (1 + 2 * crossedX) * dy - (1 + 2 * crossedY) * dx;
    if (nextBoundary === 0 &&
      (blocked[y * width + x + stepX] || blocked[(y + stepY) * width + x])) {
      return false; // A ray cannot pass through the corner of an opaque cell.
    }
    if (nextBoundary <= 0) {
      x += stepX;
      crossedX += 1;
    }
    if (nextBoundary >= 0) {
      y += stepY;
      crossedY += 1;
    }
    if (blocked[y * width + x]) return false;
  }
  return true;
}

const grids = new WeakMap();

function getGrid(scene) {
  if (grids.has(scene)) return grids.get(scene);

  const { width, height, cameraRange } = scene;
  const indexOf = ({ x, y }) => y * width + x;
  const points = Array.from({ length: width * height }, (_, cell) => (
    Object.freeze({ x: cell % width, y: Math.floor(cell / width) })
  ));
  const blocked = new Uint8Array(points.length);
  for (const obstacle of scene.obstacles) blocked[indexOf(obstacle)] = 1;
  const freeCells = [...points.keys()].filter((cell) => !blocked[cell]);
  const neighbors = points.map(({ x, y }, cell) => {
    if (blocked[cell]) return [];
    return DIRECTIONS.map(([dx, dy]) => ({ x: x + dx, y: y + dy }))
      .filter((point) => point.x >= 0 && point.x < width && point.y >= 0 && point.y < height)
      .map(indexOf)
      .filter((next) => !blocked[next]);
  });

  const start = indexOf(scene.start);
  const reachable = new Set([start]);
  for (const cell of reachable) {
    for (const neighbor of neighbors[cell]) reachable.add(neighbor);
  }

  const rangeSquared = cameraRange * cameraRange;
  const scanRadius = Math.floor(cameraRange);
  const visible = points.map((from, cell) => {
    const scan = [];
    if (blocked[cell]) return scan;
    const left = Math.max(0, from.x - scanRadius);
    const right = Math.min(width - 1, from.x + scanRadius);
    const top = Math.max(0, from.y - scanRadius);
    const bottom = Math.min(height - 1, from.y + scanRadius);
    for (let y = top; y <= bottom; y += 1) {
      for (let x = left; x <= right; x += 1) {
        const index = y * width + x;
        const dx = from.x - x;
        const dy = from.y - y;
        if (!blocked[index] && dx * dx + dy * dy <= rangeSquared &&
            hasLineOfSight(from, points[index], blocked, width)) scan.push(index);
      }
    }
    return scan;
  });

  const grid = {
    width, height, blocked, points, neighbors, visible, start,
    candidates: freeCells.filter((cell) => reachable.has(cell)),
    totalCells: freeCells.length,
  };
  grids.set(scene, grid);
  return grid;
}

function* usefulCandidates(grid, position, observed) {
  for (const cell of grid.candidates) {
    let gain = 0;
    for (const visible of grid.visible[cell]) {
      if (!observed.has(visible)) gain += 1;
    }
    if (gain === 0) continue;
    const distance = manhattan(grid.points[position], grid.points[cell]);
    yield { cell, gain, distance };
  }
}

function selectViewpoint(grid, position, observed, score) {
  let best = null;
  for (const { cell, gain, distance } of usefulCandidates(grid, position, observed)) {
    const priority = score({ gain, distance });
    if (!best || priority > best.priority || (priority === best.priority && distance < best.distance)) {
      best = { cell, distance, priority };
    }
  }
  return best?.cell ?? null;
}

function findById(records, id, label) {
  const record = records.find((entry) => entry.id === id);
  if (!record) throw new RangeError(`Unknown ${label}: ${id}`);
  return record;
}

function resolveStrategy(builtIn, custom, id, method, label) {
  if (!Array.isArray(custom)) throw new TypeError(`Custom ${label} adapters must be an array.`);
  const strategies = new Map(builtIn.map((strategy) => [strategy.id, strategy]));
  for (const strategy of custom) {
    if (!strategy || typeof strategy.id !== 'string' || !strategy.id.trim() ||
      typeof strategy.name !== 'string' || !strategy.name.trim() ||
      typeof strategy.description !== 'string' || typeof strategy[method] !== 'function') {
      throw new TypeError(`Each custom ${label} needs an id, name, description, and ${method} callback.`);
    }
    if (strategies.has(strategy.id)) throw new RangeError(`Duplicate ${label} ID: ${strategy.id}`);
    strategies.set(strategy.id, strategy);
  }
  const strategy = strategies.get(id);
  if (!strategy) throw new RangeError(`Unknown ${label}: ${id}`);
  return { strategy, isCustom: custom.includes(strategy) };
}

function cellAt(grid, point) {
  const { x, y } = point ?? {};
  if (!Number.isInteger(x) || x < 0 || x >= grid.width ||
    !Number.isInteger(y) || y < 0 || y >= grid.height) return -1;
  const cell = y * grid.width + x;
  return grid.blocked[cell] ? -1 : cell;
}

function selectCustomViewpoint(grid, scene, position, observed, step, policy) {
  const candidates = Array.from(usefulCandidates(grid, position, observed), ({ cell, gain, distance }) => ({
    position: grid.points[cell],
    gain,
    distance,
    visible: grid.visible[cell].map((target) => grid.points[target]),
  }));
  const availableCells = new Set(candidates.map((candidate) => cellAt(grid, candidate.position)));
  const selected = policy.select({
    scene,
    position: grid.points[position],
    observed: Array.from(observed, (cell) => grid.points[cell]),
    candidates,
    step,
  });
  if (selected === null) return null;
  const cell = cellAt(grid, selected);
  if (!availableCells.has(cell)) {
    throw new RangeError(`Custom viewpoint policy "${policy.id}" must select a candidate cell or return null.`);
  }
  return cell;
}

function planCustomRoute(grid, scene, start, goal, planner) {
  const route = planner.plan({
    scene,
    start: grid.points[start],
    goal: grid.points[goal],
    neighbors(point) {
      const cell = cellAt(grid, point);
      return cell === -1 ? [] : grid.neighbors[cell].map((neighbor) => grid.points[neighbor]);
    },
  });
  const label = `Custom route planner "${planner.id}"`;
  if (!Array.isArray(route?.path) || !Number.isSafeInteger(route.expanded) || route.expanded < 0) {
    throw new TypeError(`${label} must return a path array and a nonnegative integer expansion count.`);
  }
  const path = [];
  for (const point of route.path) {
    const cell = cellAt(grid, point);
    if (cell === -1) throw new RangeError(`${label} returned an out-of-bounds or occupied cell.`);
    if (path.length > 0 && !grid.neighbors[path.at(-1)].includes(cell)) {
      throw new RangeError(`${label} returned non-adjacent route cells.`);
    }
    path.push(cell);
  }
  if (path.length > 0 && (path[0] !== start || path.at(-1) !== goal)) {
    throw new RangeError(`${label} path must start and end at the requested cells.`);
  }
  return { path, expanded: route.expanded };
}

export function simulate({
  scene: importedScene, sceneId = 'studio', viewPolicy = 'balanced', routePlanner = 'astar', steps = DEFAULT_STEPS,
} = {}, { viewPolicies: customPolicies = [], routePlanners: customPlanners = [] } = {}) {
  const scene = importedScene === undefined
    ? findById(SCENES, sceneId, 'scene')
    : validateSceneDescriptor(importedScene);
  const policy = resolveStrategy(viewPolicies, customPolicies, viewPolicy, 'select', 'viewpoint policy');
  const planner = resolveStrategy(routePlanners, customPlanners, routePlanner, 'plan', 'route planner');
  if (!Number.isInteger(steps) || steps < 0 || steps > MAX_STEPS) {
    throw new RangeError(`Steps must be an integer from 0 to ${MAX_STEPS}.`);
  }

  const grid = getGrid(scene);
  const observed = new Set();
  const frames = [];
  let position = grid.start;
  let path = [position];
  let distance = 0;
  let waypoints = 0;
  let expanded = 0;
  let termination;

  while (!termination) {
    const visible = grid.visible[position];
    for (const cell of visible) observed.add(cell);

    if (observed.size === grid.totalCells) {
      termination = 'complete';
      path = [position];
    } else if (distance === steps) {
      termination = 'budget';
    } else if (path.length === 1) {
      const goal = policy.isCustom
        ? selectCustomViewpoint(grid, scene, position, observed, distance, policy.strategy)
        : selectViewpoint(grid, position, observed, policy.strategy.score);
      if (goal === null) {
        termination = 'stalled';
      } else {
        const route = planner.isCustom
          ? planCustomRoute(grid, scene, position, goal, planner.strategy)
          : planner.strategy.plan(grid, position, goal);
        expanded += route.expanded;
        if (route.path.length > 1) {
          path = route.path;
        } else {
          termination = 'stalled';
        }
      }
    }

    frames.push({
      step: distance,
      position: grid.points[position],
      visible: visible.map((cell) => grid.points[cell]),
      observed: Array.from(observed, (cell) => grid.points[cell]),
      waypoint: path.length > 1 ? grid.points[path.at(-1)] : null,
      path: path.map((cell) => grid.points[cell]),
      coverage: observed.size / grid.totalCells,
      distance,
      waypoints,
      expanded,
    });

    if (!termination) {
      path = path.slice(1);
      position = path[0];
      distance += 1;
      if (path.length === 1) waypoints += 1;
    }
  }

  return {
    scene,
    viewPolicy: descriptor(policy.strategy),
    routePlanner: descriptor(planner.strategy),
    budget: steps,
    frames,
    metrics: {
      coverage: observed.size / grid.totalCells,
      distance,
      steps: distance,
      waypoints,
      expanded,
      observedCells: observed.size,
      totalCells: grid.totalCells,
    },
    termination,
  };
}
