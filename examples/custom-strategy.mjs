import { simulate } from '../simulator.mjs';

const key = ({ x, y }) => `${x},${y}`;

const localGain = {
  id: 'local-gain',
  name: 'Local gain',
  description: 'Penalize distant viewpoints by the square of their Manhattan distance plus one.',
  select({ candidates }) {
    let winner = null;
    let bestScore = -Infinity;
    for (const candidate of candidates) {
      const score = candidate.gain / (1 + candidate.distance) ** 2;
      if (score > bestScore) {
        winner = candidate.position;
        bestScore = score;
      }
    }
    return winner;
  },
};

const depthFirst = {
  id: 'depth-first',
  name: 'Depth-first search',
  description: 'Follow one branch at a time to find a feasible route.',
  plan({ start, goal, neighbors }) {
    const frontier = [[start]];
    const seen = new Set([key(start)]);
    let expanded = 0;
    while (frontier.length > 0) {
      const path = frontier.pop();
      const cell = path.at(-1);
      expanded += 1;
      if (key(cell) === key(goal)) return { path, expanded };
      for (const next of neighbors(cell)) {
        if (seen.has(key(next))) continue;
        seen.add(key(next));
        frontier.push([...path, next]);
      }
    }
    return { path: [], expanded };
  },
};

const adapters = { viewPolicies: [localGain], routePlanners: [depthFirst] };
const setup = { sceneId: 'studio', steps: 32 };
const runs = [
  simulate(setup),
  simulate({ ...setup, viewPolicy: localGain.id }, adapters),
  simulate({ ...setup, viewPolicy: localGain.id, routePlanner: depthFirst.id }, adapters),
];

console.table(runs.map(({ viewPolicy, routePlanner, metrics }) => ({
  viewpoint: viewPolicy.name,
  planner: routePlanner.name,
  coverage: `${(100 * metrics.coverage).toFixed(1)}%`,
  observed: metrics.observedCells,
  moves: metrics.steps,
  expanded: metrics.expanded,
})));
