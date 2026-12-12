# SmartDroneScan

**A local simulator for evaluating indoor next-best-view (NBV) policies.** Given the latest RGB-D observation, where should a drone move and point its camera? SmartDroneScan checks each proposed route against the room geometry, records what the camera sees and lets you compare new surface observations against travel distance.

**Quick start** · With Python 3.11+ and a WebGL 2 desktop browser, run `python3 serve_workbench.py --port 8000` from the repository root or double-click [Launch-SmartDroneScan.cmd](Launch-SmartDroneScan.cmd) on Windows. Open the [workbench](http://127.0.0.1:8000/), choose **Atelier → Benchmark → Run NBV** and keep the tab visible. Both bundled rooms work offline with the Python standard library.

[Run your own Python policy](#run-your-own-python-policy) · [Compare flights](#compare-flights) · [Fit 3D Gaussians](#review-a-reconstruction) · [Flight API](docs/spatial-flight-api.md)

![Atelier after 12 next-best-view decisions, with camera, fitted Gaussian map, flight path and source room](docs/media/spatial-flight.png)

*The top-right reconstruction uses 13 onboard views. To reproduce it, install the optional CPU fitter below and click **Fit 3DGS** at the last frame. Compare gaps in the map with the original room at bottom right.*

## Inspect a flight

- **Preview** shows the next valid target. **Step** executes one decision. **Run NBV** continues to 12 arrivals, giving 13 observations including launch.
- **Play replay** synchronizes all four views. Drag the timeline or use the arrows to inspect a decision. **Export replay** saves poses, command outcomes and metrics as JSON. **Open replay** rebuilds the RGB-D surface on the matching scene.
- **Reset** starts a fresh run. Set **Gimbal** before the first command because changing it at launch replaces the initial observation. For manual control, choose **Free flight → Focus flight controls**.

The [built-in policy](example-algorithm.mjs) traces a 16 × 9 depth image into a 25 cm voxel map. It proposes up to 30 moves through clear patches, prioritizes views into unknown space and widens its search when few new surfaces appear. The simulator checks the drone's swept radius and floor support along each path. If no move passes, the drone turns in place.

## Run your own Python policy

Select **Benchmark → Reset → Connect your algorithm**. Leave the browser visible and the server running. In a second terminal at the repository root, run the following command. On Windows substitute `py -3.11` for `python3`. Match the URL to the port shown in the browser.

```bash
python3 examples/spatial-strategy.py --url http://127.0.0.1:8000 --policy examples/look-around.py --steps 6 --replay flight.json --metrics flight.csv
```

The [Look around policy](examples/look-around.py) uses a central depth ray to propose a short move. It turns farther when the last view added fewer than 70 surface cells. If the move fails, it tries rotating in place. After six arrivals, click **Play replay** and inspect the per-observation rows in `flight.csv`.

Copy the example to `my_policy.py` in the repository root and change the argument to `--policy my_policy.py`. Edit `choose_viewpoints(state, turn)`. This minimal version turns 45° per arrival.

```python
import math

STRATEGY_NAME = "Turn in place"


def choose_viewpoints(state, turn):
    pose = state["pose"]
    yaw = pose["bodyYaw"] + math.radians(45)
    yield {"position": pose["position"], "bodyYaw": math.atan2(math.sin(yaw), math.cos(yaw))}
```

Yield candidates in preference order using absolute XYZ in metres and angles in radians. The [client](examples/spatial-strategy.py) handles session IDs and retries rejected moves. With the gimbal enabled, omitted `cameraYaw` and `cameraPitch` retain their values. With it disabled, the camera stays level and follows the body. See the [body-only](examples/body-only.py) and [panoramic](examples/survey-strategy.py) examples or the [HTTP interface](docs/spatial-flight-api.md) for other languages.

## Compare flights

Keep `flight.json` from the command above. **Reset**, keep the same scene and gimbal setting, then choose **Run NBV → Export replay**. Save the result as `nbv.json` beside `flight.json` and compare the first six arrivals.

```bash
python3 examples/compare-flights.py nbv.json flight.json --steps 6
```

The tool checks that the scene, starting pose, first observation and voxel size match. It reports newly observed surface cells, travel and simulated time. Check distance alongside gain. A policy that sees more of the room in six moves may also have flown twice as far.

**Observed voxels** counts distinct 15 cm cells hit by sparse depth samples since launch. **New** counts cells added by the latest view. Sampling density affects both counts. Neither measures ground-truth coverage or reconstruction accuracy.

## Review a reconstruction

| Mode | What you see | How to try it |
| --- | --- | --- |
| RGB-D | A fast surface preview after each observation | Fly or open a replay |
| CPU 3DGS | A fitted map from up to 13 calibrated views through the playhead | **Fit 3DGS** or `--map-every 3` |
| External mapper | A time-stamped Gaussian model from your own pipeline | [Publish snapshots](docs/spatial-flight-api.md#publish-reconstruction-snapshots) or import a PLY |

For the optional CPU fitter, stop the server and restart it in a virtual environment.

**Windows PowerShell** · From the downloaded repository folder

```powershell
py -3.11 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements-3dgs.txt
.\Launch-SmartDroneScan.cmd
```

**Linux / macOS**

```bash
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements-3dgs.txt
.venv/bin/python serve_workbench.py --port 8000
```

Run the Atelier flight again or choose **Import GLB → Open Inspection Lab**, then **Open replay** and select [inspection-lab-flight.json](examples/inspection-lab-flight.json). Jump to **Last frame → Fit 3DGS**. Drag to orbit, toggle **Show RGB-D** and use **Save PLY** to keep the fitted model separately from the replay.

The [CPU fitter](gaussian_mapper.py) estimates centres and footprints from depth, then optimizes view-independent color and opacity with fixed geometry. Expect missing surfaces outside the observed views and blur around thin edges. To check image error on a camera withheld from each fit, reset, reconnect and run the following in a second terminal.

```bash
python3 examples/spatial-strategy.py --policy examples/look-around.py --steps 6 --map-every 3 --holdout
```

The client fits at arrivals 3 and 6. Later policy calls can read available snapshots in `state["reconstructions"]`. See [mapping and evaluation](docs/spatial-flight-api.md#fit-gaussians-from-measured-views).

In **Reconstruction → Options**, toggle **Observations** to inspect sparse samples or disable **Cutaway** to see the full height. **Drone camera → Options → Exposure lift** brightens previews without changing sensor input or the exported PLY.

To review an external 3DGS result, select **Options → Gaussian PLY** in Reconstruction and import a binary little-endian PLY at its corresponding timeline position. The PLY must share the scene's origin, axes, and scale. Choose the up axis before import. The viewer supports up to 1,000,000 splats and 256 MiB, including anisotropy, opacity, and base color. A local mapper can also publish time-stamped snapshots while the flight progresses. [Reconstruction interface](docs/spatial-flight-api.md#publish-reconstruction-snapshots)

## Fly your own scene

**Single room.** Choose **Import GLB**, set the up axis and select a self-contained GLB with embedded textures. Disable Draco, meshopt and Basis/KTX2 compression. Each GLB for 3D flight must fit **160 MiB and 2,000,000 triangles**. An optional navigation JSON supplies a grid for 2D navigation. It cannot bypass either 3D limit.

**Scene collection.** Copy the [Atelier catalog](examples/gallery/scenes.json) and its folder, replace the GLB and update the filename, up axis and floor height. Run `python3 serve_workbench.py --manifest /path/to/scenes.json`. The [catalog schema](docs/simulator-api.md#serve-a-dataset-catalog) also supports an existing Replica installation.

From PowerShell, pass your original Replica project location to the launcher. Use `--reconstruction-root "D:\Mapper Output"` to enable local mapper snapshots. If that port is serving a different catalog or you are starting with a reconstruction root, choose an available port.

```powershell
.\Launch-SmartDroneScan.cmd --manifest "D:\SmartDroneScan Research\simulator_app\web\scenes.json" --asset-root "D:\SmartDroneScan Research" --default-scene replica-room_0 --port 8001
```

## Compare grid strategies

Open [Grid comparison](http://127.0.0.1:8000/?mode=grid) to compare two viewpoint policies or route planners on the same occupancy grid. Both strategies share a starting cell, move budget, and omnidirectional sensor. Play either run on the shared timeline, compare **Coverage over time**, or save both runs with **Export comparison**. [Grid comparison screenshot](docs/media/simulator.jpg)

In **Design Studio** with a **40-move** budget and `A*` for both planners, **Nearest useful view** observes 131 of 219 free cells (59.8%) and **Maximum coverage gain** observes 187 (85.4%). Coverage here counts grid cells seen at least once. The [grid comparison API](docs/simulator-api.md) shows how to add your own policies and planners.

## Research background

SmartDroneScan began with indoor RGB-D reconstruction experiments using Greedy NBV and a port of the ActiveGS mapper and planner, then evaluated pretrained GenNBV and Hestia policies with a shared flight executor. This repository provides the simulator and a local API for policies that run in a separate process. [ActiveGS](https://arxiv.org/abs/2412.17769) · [GenNBV](https://github.com/zjwzcx/GenNBV) · [Hestia](https://github.com/johnnylu305/Hestia-NBV-Demo)

## Development

Run `node --test` and `python3 -B -m unittest discover -s tests` from the repository root. To include cockpit and replay browser tests, install the Python package `playwright` and set `SMARTDRONESCAN_TEST_BROWSER` to the full path of a Chromium or Chrome executable before running the Python suite. Without that variable the browser tests are skipped.

The grid strategy example runs with `node examples/custom-strategy.mjs`. Rendering uses [three.js under the MIT license](vendor/LICENSE).
