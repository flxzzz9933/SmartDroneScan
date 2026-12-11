# SmartDroneScan

SmartDroneScan is a visual simulator for next-best-view policies in indoor 3D scenes. Your policy chooses the next position and camera angles. The workbench executes the flight, renders the camera, and records synchronized views for replay.

```mermaid
flowchart LR
    Model[Your policy] -->|Next XYZ and camera angles| API[Local flight API]
    API -->|Target pose| Simulator[3D flight simulator]
    Simulator -->|Camera observation and actual pose| API
    API -->|RGB, sparse depth, and pose| Model
    Simulator --> Replay[Four synchronized views and replay]
```

## Run locally

From the repository root, start the workbench with Python 3.

```bash
python3 serve_workbench.py --port 8000
```

On Windows, use `py -3.11 serve_workbench.py --port 8000`. Open [the simulator](http://127.0.0.1:8000/) in a desktop browser. The workbench can also run on a static host with the synthetic test rooms and browser GLB import.

## Fly a 3D scene

1. Start the local server and open [the workbench](http://127.0.0.1:8000/?mode=spatial). The example **Inspection Lab** loads when you have no registered dataset. Otherwise, choose a scene from your dataset.
2. Use the demonstration flight or run the example external controller from a second terminal. The browser must stay open because it runs the simulator.
3. Replay the trajectory from the flight map, observed map, drone camera, or scene overview. Scrub to see the drone position and camera angle at the same time. Export the run as JSON.

```bash
python3 examples/spatial-strategy.py --url http://127.0.0.1:8000 --steps 6 --replay flight.json
```

On Windows, replace `python3` with `py -3.11`. The example reads the simulator state, chooses a nearby viewpoint, waits for the command outcome, and saves the trajectory. Use **Open a flight replay** with the same scene to load the file.

The drone can fly forward, backward, sideways, up, down, or diagonally across all three axes. Body yaw and the camera's yaw and pitch can change while the drone is moving. Rejected targets stay in the decision log. The [spatial flight API](docs/spatial-flight-api.md) describes the observation and command contract so policies can run in another process.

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

The server serves the selected model and its optional navigation grid over the loopback address. Scene files are read from the manifest's directory or from directories explicitly supplied with `--asset-root`. Grid comparison uses the mesh-derived grid or the entry's optional `navigation` JSON. Spatial flight checks against the loaded geometry. See the [catalog and grid schemas](docs/simulator-api.md).

## Load your own scene

Open **Load a scene model** and pick a local, self-contained glTF 2.0 binary (`.glb`). Use **Y-up** for standard glTF models or **Z-up** for legacy workbench exports in that orientation. **Try sample GLB** loads the included [Inspection Lab](examples/inspection-lab.glb) through the same import path. After import, select either strategy and replay the flight inside the loaded model.

The browser reads your file locally. Route planning uses an occupancy grid derived from the mesh for a single flight height. The first-person and overview cameras render the original mesh. Use a single-level indoor scene with a solid floor and apply the model's scale before exporting. Export below 160 MiB with embedded textures and Draco, meshopt, and Basis/KTX2 compression disabled. You can also supply your own grid in **Navigation grid**. A legacy Habitat `.navmesh` can still be used in the original Habitat workbench. See [scene input and the simulator API](docs/simulator-api.md).

## Compare grid strategies

Select **Grid comparison** from the **Mode** menu or [open it directly](http://127.0.0.1:8000/?mode=grid).

![The workbench in grid comparison mode, showing the four-pane layout shared with spatial flight](docs/media/simulator.jpg)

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

Grid comparison uses an occupancy grid, cardinal moves, and a range-limited omnidirectional sensor. Its coverage is the percentage of free cells seen at least once, and one move travels one cell. Spatial flight tracks a continuous camera pose and only renders observations from that pose.

Use the [grid comparison API](docs/simulator-api.md) to add grid policies and planners. Run `node examples/custom-strategy.mjs` for the grid example. Run `node --test` and `python3 -B -m unittest discover -s tests` to check the simulator and local HTTP server.

Scene import and rendering use [three.js under the MIT license](vendor/LICENSE).

## Research background

SmartDroneScan grew out of indoor active reconstruction experiments. The earlier workbench ran Greedy NBV and a port of the ActiveGS mapper and planner against simulated RGB-D observations. Later work evaluated pretrained GenNBV and Hestia policies with a shared flight executor and explored learned scoring of candidate viewpoints. This repository packages the visual simulator and controller interface. The model, its mapping stack, and any global route planning run in the user's controller. [ActiveGS](https://arxiv.org/abs/2412.17769) · [GenNBV](https://github.com/zjwzcx/GenNBV) · [Hestia](https://github.com/johnnylu305/Hestia-NBV-Demo)

## Publish the demo

After making the repository public, open **Settings → Pages** and choose **Deploy from a branch**.
Select the `main` branch and `/(root)`, then save. Run the Python server locally to connect an external controller. [GitHub Pages setup](https://docs.github.com/en/pages/getting-started-with-github-pages/configuring-a-publishing-source-for-your-github-pages-site)
