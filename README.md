# SmartDroneScan

SmartDroneScan is a flight workbench for comparing viewpoint selection and route planning. Run two strategies in the same indoor layout, replay the selected flight from four synchronized views, and compare what each strategy observes under the same movement budget.

![SmartDroneScan flight workbench with the route map, observed map, first-person drone camera, and scene overview](docs/media/simulator.jpg)

## Run locally

From the repository root, start the workbench with Python 3.

```bash
python3 serve_workbench.py --port 8000
```

On Windows, use `py -3.11 serve_workbench.py --port 8000`. Open [the simulator](http://127.0.0.1:8000/) in a desktop browser. The workbench can also run on a static host with the synthetic test rooms and browser GLB import.

## Use a downloaded 3D dataset

To open scans from a local collection, start the workbench with its manifest. The scene selector lists the real models available in the dataset. The first-person and overview windows render each scan's own mesh and textures.

```bash
python3 serve_workbench.py --port 8000 --manifest /path/to/scenes.json
```

The workbench accepts the original SmartDroneScan `simulator_app/web/scenes.json`. Installed Replica scenes appear under their dataset name, with `replica-office_1` selected at startup when available. You may choose another scene using `--default-scene`.

For your own dataset, create a `smartdronescan-dataset-v1` manifest. Each scene needs an ID and a local GLB. You can save the manifest as `.local-scenes.json` in the workbench directory to use it on subsequent starts.

```json
{
  "schema": "smartdronescan-dataset-v1",
  "dataset": "My room scans",
  "upAxis": "Y",
  "defaultScene": "office",
  "scenes": [{ "id": "office", "name": "Office scan", "mesh": "models/office.glb" }]
}
```

The server serves the selected model and its optional navigation grid over the loopback address. Scene files are read from the manifest's directory or from directories explicitly supplied with `--asset-root`. Navigation uses the mesh-derived grid or the entry's optional `navigation` JSON. See the [catalog and grid schemas](docs/simulator-api.md).

## Load your own scene

Open **Load a scene model** and pick a local, self-contained glTF 2.0 binary (`.glb`). Use **Y-up** for standard glTF models or **Z-up** for legacy workbench exports in that orientation. **Try sample GLB** loads the included [Inspection Lab](examples/inspection-lab.glb) through the same import path. After import, select either strategy and replay the flight inside the loaded model.

The browser reads your file locally. Route planning uses an occupancy grid derived from the mesh for a single flight height. The first-person and overview cameras render the original mesh. Use a single-level indoor scene with a solid floor and apply the model's scale before exporting. Export below 160 MiB with embedded textures and Draco, meshopt, and Basis/KTX2 compression disabled. You can also supply your own grid in **Navigation grid**. A legacy Habitat `.navmesh` can still be used in the original Habitat workbench. See [scene input and the simulator API](docs/simulator-api.md).

## Compare two strategies

1. Choose a **Scene** and **Move budget**. Both strategies start in the same cell and use the same sensor model.
2. Select a **Viewpoint policy** and **Route planner** for each strategy. To isolate either choice, use the same setting for the other.
3. Select **Strategy A** or **Strategy B** in the mission library and press **Play replay** or drag the flight timeline. The four views show that strategy at the same move. Switch strategies to inspect the other flight at the same move. The **Coverage over time** chart compares both strategies.
4. Use **Export comparison** to save both runs as JSON, including their settings and frame-by-frame results.

Try **Design Studio** with a budget of **40 moves** and `A*` for both strategies. **Nearest useful view** observes 131 of 219 free cells (59.8%). **Maximum coverage gain** observes 187 (85.4%). Then set both strategies to the same viewpoint policy and switch one route planner to **Breadth-first search** to compare search expansions.

## Four synchronized views

| View | What you can inspect |
| --- | --- |
| Flight map | The route so far, the next target, and the drone's heading. |
| Observed map | The floor cells seen so far and nearby obstacle geometry. Follow the drone or orbit the map. |
| Drone camera | A first-person perspective rendered from the drone's position and heading. |
| Scene overview | The full scene mesh and planned route. Follow the drone or look around independently. |

| Choice | What it changes |
| --- | --- |
| Nearest useful view | Prefers a nearby viewpoint that reveals unseen cells. |
| Maximum coverage gain | Prefers the viewpoint with the most unseen cells in range and line of sight. |
| Gain per travel cost | Discounts potential coverage gain by the Manhattan distance to the viewpoint. |
| A* | Searches for a shortest route using Manhattan distance as a heuristic. |
| Breadth-first search | Searches by increasing move count to find a shortest route. |

## What the simulator measures

The simulation uses built-in floor plans or a grid derived from an imported scene, static obstacles, cardinal moves, and a range-limited sensor with line-of-sight occlusion. Coverage is the percentage of free cells seen at least once by the omnidirectional simulation sensor. One move travels one grid cell. Route-search expansions count how many cells the planner processes when computing routes.

Use the [simulator API](docs/simulator-api.md) to compare your own viewpoint policy or route planner alongside the built-ins. With Node.js installed, run the [custom strategy example](examples/custom-strategy.mjs) using `node examples/custom-strategy.mjs` and the tests using `node --test`.

Scene import and rendering use [three.js under the MIT license](vendor/LICENSE).

## Publish the demo

After making the repository public, open **Settings → Pages** and choose **Deploy from a branch**.
Select the `main` branch and `/(root)`, then save. [GitHub Pages setup](https://docs.github.com/en/pages/getting-started-with-github-pages/configuring-a-publishing-source-for-your-github-pages-site)
