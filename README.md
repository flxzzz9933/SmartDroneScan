# SmartDroneScan

SmartDroneScan is a 3D drone simulator for testing next-best-view policies in indoor scenes. Fly with the keyboard or run your own controller in a separate process. The simulator checks each path against the scene geometry and returns RGB, sparse depth, and the actual camera pose. A shared timeline links the flight map, external 3D Gaussian reconstruction, drone camera, and source scene.

![Inspection Lab replay with the flight map, first-person camera, ground-truth scene, and the reconstruction window awaiting an external result](docs/media/spatial-flight.png)

Open the [Inspection Lab flight replay](examples/inspection-lab-flight.json) from the repository. Select **Inspection Lab** in **Free flight**, choose **Open replay**, and click **Play replay**.

## Fly a 3D scene

From the repository root, start the local server with Python 3.11 or later.

```bash
python3 serve_workbench.py --port 8000
```

Open the [workbench](http://127.0.0.1:8000/). With no dataset configured, the bundled **Inspection Lab** opens automatically. Select **Free flight** and use **Focus flight controls** to fly with the keys shown in the Drone camera. **Demo flight** runs a short example route. To use a local policy, select **External algorithm** and click **Enable controller**. Keep that tab open. Run either example from a second terminal.

```bash
python3 examples/spatial-strategy.py --url http://127.0.0.1:8000 --steps 6 --replay flight.json
python3 examples/spatial-strategy.py --url http://127.0.0.1:8000 --steps 6 --policy examples/survey-strategy.py
```

On Windows, use `py -3.11` in place of `python3`. **Depth clearance** uses sparse depth to choose positions with room to move and saves a replay in `flight.json`. **Panoramic survey** takes successive headings at the same position. The workbench displays the running strategy's name. Let the first example finish before starting the second, or reset and enable a fresh run to compare both from the same starting pose. Click **Play replay** or scrub the timeline to inspect a recorded flight. To reopen a recording, select the same scene and use **Open replay**.

Pass `--policy /path/to/my_policy.py` to run a Python file that defines `choose_viewpoints(state, turn)`, or implement the HTTP interface in any language. [Spatial flight API](docs/spatial-flight-api.md)

## Fly your own scene

- **Single GLB.** Click **Import scene**, choose the up axis, and open a self-contained `.glb` file. The browser reads the file locally. Use embedded textures and a GLB up to 160 MiB with Draco, meshopt, and Basis/KTX2 compression disabled. **Open Inspection Lab** exercises the same import path with the [bundled model](examples/inspection-lab.glb).
- **Local scan collection.** Start with `python3 serve_workbench.py --port 8000 --manifest /path/to/scenes.json` and select a scan in **Scene**. The server accepts the original SmartDroneScan `simulator_app/web/scenes.json` for an installed Replica collection or a `smartdronescan-dataset-v1` manifest you create for your own GLBs. See the [scene catalog schema and examples](docs/simulator-api.md#serve-a-dataset-catalog).

## View a 3D Gaussian reconstruction

Open the matching scene and choose a **Gaussian PLY** in window 2. The PLY should share the scene's origin, axes, and scale. Choose its up axis before import. The viewer projects each oriented 3D Gaussian into an ellipse and composites it using the exported opacity and base color. It supports standard binary little-endian 3DGS PLY exports with up to 1,000,000 splats, limited to 256 MiB, and uses the base color for higher-order exports.

Import a PLY at the timeline position it represents. It appears from that point onward in the current flight or replay. Window 2 awaits a result at startup. Toggle **Observations** to see the flight's accumulated sparse depth samples. A local mapper can publish timestamped PLY snapshots as the flight progresses. The timeline shows the latest snapshot available at that time. [Reconstruction interface](docs/spatial-flight-api.md#publish-reconstruction-snapshots)

## Compare grid strategies

Open [Grid comparison](http://127.0.0.1:8000/?mode=grid) to compare two viewpoint policies or route planners on the same occupancy grid. Both strategies share a starting cell, move budget, and omnidirectional sensor. Play either run on the shared timeline, compare **Coverage over time**, or save both runs with **Export comparison**. [Grid comparison screenshot](docs/media/simulator.jpg)

In **Design Studio** with a **40-move** budget and `A*` for both planners, **Nearest useful view** observes 131 of 219 free cells (59.8%) and **Maximum coverage gain** observes 187 (85.4%). Coverage here counts grid cells seen at least once. The [grid comparison API](docs/simulator-api.md) shows how to add your own policies and planners.

## Research background

SmartDroneScan began with indoor RGB-D reconstruction experiments using Greedy NBV and a port of the ActiveGS mapper and planner, then evaluated pretrained GenNBV and Hestia policies with a shared flight executor. This repository provides the simulator and a local API for policies that run in a separate process. [ActiveGS](https://arxiv.org/abs/2412.17769) · [GenNBV](https://github.com/zjwzcx/GenNBV) · [Hestia](https://github.com/johnnylu305/Hestia-NBV-Demo)

## Development

Run `node --test` and `python3 -B -m unittest discover -s tests` from the repository root. The grid strategy example runs with `node examples/custom-strategy.mjs`. Rendering uses [three.js under the MIT license](vendor/LICENSE).
