# Scene catalog and grid comparison API

Continuous 3D control runs through the [spatial flight API](spatial-flight-api.md). The interface below covers the independent occupancy-grid comparison and the shared scene catalog.

`simulator.mjs` runs a deterministic simulation in the browser or Node.js. Run two calls with the same scene and move budget to compare strategies.

```js
import { SCENES, VIEW_POLICIES, ROUTE_PLANNERS, simulate } from "./simulator.mjs";

const shared = { sceneId: "studio", routePlanner: "astar", steps: 32 };
const nearest = simulate({ ...shared, viewPolicy: "nearest" });
const maximumGain = simulate({ ...shared, viewPolicy: "gain" });

console.table([
  { policy: nearest.viewPolicy.name, ...nearest.metrics },
  { policy: maximumGain.viewPolicy.name, ...maximumGain.metrics },
]);
```

## Inputs and results

| Input | Accepted values |
| --- | --- |
| `sceneId` | `studio`, `warehouse`, `offices` |
| `scene` | A custom scene descriptor built by scene import or supplied by the caller |
| `viewPolicy` | `nearest`, `gain`, `balanced` |
| `routePlanner` | `astar`, `bfs` |
| `steps` | Integer move budget from 0 to 120 |

Omitting settings uses Design Studio, Gain per travel cost, A*, and 32 moves. The exported catalogs provide the available IDs, names, and descriptions. Scenes also specify their dimensions, start point, obstacle cells, and sensor range in grid cells. Points are objects with integer `x` and `y` coordinates.

`simulate` returns `scene`, `viewPolicy`, `routePlanner`, `budget`, `frames`, `metrics`, and `termination`. Its first frame shows the scan at the starting cell. Each subsequent frame represents one move and scan. Termination is `complete` when all free cells have been observed, `budget` when the move budget is exhausted, or `stalled` when a useful target or usable route is unavailable.

| Frame field | Meaning |
| --- | --- |
| `step`, `position` | Completed move count and current cell |
| `visible`, `observed` | Cells visible now and all cells observed so far |
| `waypoint`, `path` | Active target (or `null`) and remaining route, including the current cell |
| `coverage`, `distance` | Observed fraction of all free cells (0 to 1) and cumulative grid distance |
| `waypoints`, `expanded` | Reached targets and cumulative route-search expansions |

Final `metrics` include `coverage`, `distance`, `steps`, `waypoints`, `expanded`, `observedCells`, and `totalCells`. Each cardinal move adds one grid cell of distance. The sensor scans at the start and after every move. It can see in all directions within its Euclidean range, with obstacles occluding cells behind them.

## Run a custom scene

Pass `scene` instead of a built-in `sceneId`. Use the same `scene` object for both strategies to compare them on identical geometry, obstacles, and sensor range.

```js
const scene = {
  id: "local-room",
  name: "Local room",
  description: "A grid with a partition and an open doorway",
  width: 8,
  height: 6,
  start: { x: 1, y: 4 },
  cameraRange: 3,
  obstacles: [{ x: 4, y: 0 }, { x: 4, y: 1 }, { x: 4, y: 3 }, { x: 4, y: 4 }],
};

const result = simulate({ scene, viewPolicy: "nearest", routePlanner: "astar", steps: 30 });
```

**Benchmark and Free flight** require the GLB geometry for collision checks and camera observations. Both modes support at most 2,000,000 visible triangles, counting each mesh instance. If the model exceeds this limit, simplify the mesh and export a new GLB. A navigation JSON cannot raise the 3D limit.

**Grid comparison** can skip automatic grid generation when you provide a matching navigation JSON. This allows comparison with larger meshes within the 160 MiB GLB file limit. Without a JSON file, automatic grid generation also accepts at most 2,000,000 triangles.

In Grid comparison, the imported GLB supplies the camera geometry. Navigation uses a plane at a fixed height with a regular grid of traversable and blocked cells. The workbench maps every grid center back onto the GLB coordinate system for perspective replay. This keeps the route, observation map, and camera aligned. Check the resulting flight map when using an older or multilevel scene.

To use a precomputed grid, select a JSON file alongside the GLB. The `transform` coordinates are meters in the scene's Y-up coordinate system after applying the up-axis choice. Grid `x` increases along world X and grid `y` increases along world Z. The grid's origin is its outer corner. The first cell center is half a cell from the origin along both axes.

```json
{
  "schema": "smartdronescan-navigation-v1",
  "width": 8,
  "height": 6,
  "start": { "x": 1, "y": 4 },
  "cameraRange": 3,
  "obstacles": [{ "x": 4, "y": 0 }, { "x": 4, "y": 1 }],
  "transform": { "originX": 0, "originZ": 0, "cellSize": 0.25, "floorY": 0, "flightY": 1 }
}
```

## Serve a dataset catalog

Start `serve_workbench.py --manifest /path/to/scenes.json` and open its loopback address. The server publishes available scenes and relative URLs at `/api/scenes`. The browser fetches the selected GLB and runs the same strategy comparison as it does for an imported file.

| Catalog field | Purpose |
| --- | --- |
| `schema` | `smartdronescan-dataset-v1` for your own manifest. The original SmartDroneScan manifest uses `schemaVersion: 1`. |
| `dataset`, `upAxis`, `defaultScene` | Optional dataset label, default Y- or Z-up orientation, and scene to open first. |
| `scenes[].id`, `scenes[].mesh` | Stable scene ID and path to its GLB. Legacy entries use `visualGlb`. |
| `scenes[].name`, `scenes[].upAxis` | Optional displayed name and up axis for this scene. |
| `scenes[].navigation` | Optional path to a `smartdronescan-navigation-v1` grid JSON for the same model. |
| `scenes[].navigationOptions` | Optional `floorY`, `cellSize`, `flightHeight`, or `cameraRange` for a grid derived from the GLB. |

Relative paths resolve against the manifest's directory first, then the configured asset roots. The server restricts reads to the manifest's directory by default. When using the original `simulator_app/web/scenes.json`, the original project directory is the default root. The repeatable `--asset-root` option sets the roots explicitly. Legacy Habitat navigation files remain available in the original workbench. The browser simulator derives its navigation from the visual model or reads the grid described above.

## Add an algorithm

Pass your adapters to `simulate(options, { viewPolicies, routePlanners })` and select either a built-in ID or an adapter ID in `options`. Each optional array contains records with a unique `id`, a `name`, a `description`, and one synchronous callback. Each ID must be distinct within its algorithm category, including the built-in IDs. These adapters apply to the API call. The browser comparison uses the built-in catalogs.

| Adapter | Callback | Return value |
| --- | --- | --- |
| Viewpoint policy | `select({ scene, position, observed, candidates, step })` | A candidate’s `{ x, y }` position, or `null` to end the run with `stalled`. |
| Route planner | `plan({ scene, start, goal, neighbors })` | `{ path, expanded }`, with a path from start through goal and a nonnegative safe integer for the number of search expansions. Return an empty path to end the run with `stalled`. |

The viewpoint callback receives cells already observed after the current scan and a list of useful, reachable candidates. A candidate contains `position`, `gain` (the number of unseen cells its scan would reveal), `distance` (Manhattan distance to it), and `visible` (all cells its scan would see). The route callback receives free endpoints and a `neighbors(point)` helper for valid cardinal neighbors. Every point in a successful path must be a free cell in the scene. Consecutive points must be one cardinal move apart.

The result includes the selected algorithms’ IDs, names, and descriptions. Both built-in planners find shortest routes. Equal-length routes can traverse different cells, changing the observations available to later viewpoint decisions.

The [custom strategy example](../examples/custom-strategy.mjs) compares a local-gain viewpoint policy and a depth-first route planner against built-ins. Its three runs use the same scene and move budget, changing one algorithm at a time. Run it from the repository root.

```bash
node examples/custom-strategy.mjs
```

Use `node --test` to verify scene navigation and the simulation engine.
