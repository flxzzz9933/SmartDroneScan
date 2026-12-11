# SmartDroneScan

SmartDroneScan is a 3D drone simulator for testing next-best-view policies in indoor scenes. Run your policy in a separate process and send an XYZ target, body yaw, and gimbal yaw and pitch over local HTTP. The simulator checks the path against the scene geometry and returns RGB, sparse depth, and the actual camera pose for the next decision.

![Spatial flight in Inspection Lab with the flight path, accumulated depth samples, drone camera, and 3D scene overview](docs/media/spatial-flight.png)

*The final frame after six external waypoint commands through the bundled Inspection Lab. All four views share the same replay timeline.*

With **Inspection Lab** selected in **Spatial flight**, load this file using **Open a flight replay**, then click **Play replay**. [Inspection Lab flight replay](examples/inspection-lab-flight.json)

## Fly a 3D scene

From the repository root, start the local server with Python 3.11 or later.

```bash
python3 serve_workbench.py --port 8000
```

Open [Spatial flight](http://127.0.0.1:8000/?mode=spatial). With no dataset configured, the bundled **Inspection Lab** opens automatically. Click **Demo flight** for a built-in run, or keep the tab visible and run the external Python example from a second terminal once **Local model API connected** appears.

```bash
python3 examples/spatial-strategy.py --url http://127.0.0.1:8000 --steps 6 --replay flight.json
```

On Windows, use `py -3.11` in place of `python3` in both commands. The example chooses six viewpoints using sparse depth and records the flight in `flight.json`. Click **Play replay** or scrub the timeline to inspect the route, depth samples, camera view, and scene from the same point in the flight. To reopen the recording, select the same scene and use **Open a flight replay**. Click **Reset flight** to reconnect the controller after loading a replay file.

To connect your own policy, start from the [Python example](examples/spatial-strategy.py) or implement the [spatial flight API](docs/spatial-flight-api.md). Your controller can use any language that supports HTTP and JSON.

## Fly your own scene

- **Single GLB.** Expand **Load a scene model**, choose the up axis, and open a self-contained `.glb` file. The browser reads the file locally. Use embedded textures and a GLB up to 160 MiB with Draco, meshopt, and Basis/KTX2 compression disabled. **Try sample GLB** exercises the same import path with the [bundled model](examples/inspection-lab.glb).
- **Local scan collection.** Start with `python3 serve_workbench.py --port 8000 --manifest /path/to/scenes.json` and select a scan in **Scene**. The server accepts the original SmartDroneScan `simulator_app/web/scenes.json` for an installed Replica collection or a `smartdronescan-dataset-v1` manifest you create for your own GLBs. See the [scene catalog schema and examples](docs/simulator-api.md#serve-a-dataset-catalog).

## Compare grid strategies

Open [Grid comparison](http://127.0.0.1:8000/?mode=grid) to compare two viewpoint policies or route planners on the same occupancy grid. Both strategies share a starting cell, move budget, and omnidirectional sensor. Play either run on the shared timeline, compare **Coverage over time**, or save both runs with **Export comparison**. [Grid comparison screenshot](docs/media/simulator.jpg)

In **Design Studio** with a **40-move** budget and `A*` for both planners, **Nearest useful view** observes 131 of 219 free cells (59.8%) and **Maximum coverage gain** observes 187 (85.4%). Coverage here counts grid cells seen at least once. The [grid comparison API](docs/simulator-api.md) shows how to add your own policies and planners.

## Research background

SmartDroneScan began with indoor RGB-D reconstruction experiments using Greedy NBV and a port of the ActiveGS mapper and planner, then evaluated pretrained GenNBV and Hestia policies with a shared flight executor. This repository provides the simulator and a local API for policies that run in a separate process. [ActiveGS](https://arxiv.org/abs/2412.17769) · [GenNBV](https://github.com/zjwzcx/GenNBV) · [Hestia](https://github.com/johnnylu305/Hestia-NBV-Demo)

## Development

Run `node --test` and `python3 -B -m unittest discover -s tests` from the repository root. The grid strategy example runs with `node examples/custom-strategy.mjs`. Rendering uses [three.js under the MIT license](vendor/LICENSE).
