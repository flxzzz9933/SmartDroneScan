# SmartDroneScan

**Where should the drone fly next, and what did that view add to the map?** SmartDroneScan is a local simulator for testing indoor next-best-view policies. Your program reads an RGB-D observation, proposes a 3D position and camera orientation, then uses the flight result to plan the next move. The workbench checks the route, records metrics and replays the camera, reconstruction, flight path and source scene on a shared timeline.

![Atelier after 12 next-best-view decisions, with camera, fitted Gaussian map, flight path and source room](docs/media/spatial-flight.png)

*Reproduce this flight with **Atelier → Run NBV → Fit 3DGS**. Top right shows a model fitted from 13 onboard views. Bottom right shows the original room. Drag the timeline back to see what the drone had observed at each step.*

## First flight

Use Python 3.11+ and a desktop browser with WebGL 2. The bundled **Atelier** and **Inspection Lab** run locally with no dataset download or API key. The flight simulator needs only Python's standard library. Install the two optional packages below to fit 3D Gaussians on the CPU.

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

1. Open the [workbench](http://127.0.0.1:8000/). Keep the server running and the tab visible. On Windows, the launcher opens the browser for you.
2. Choose **Benchmark → Run NBV**. Watch the map grow at each arrival. Click **Play replay** to review the flight, or drag the timeline to inspect a single decision.
3. At the end of the flight, click **Fit 3DGS** in **Reconstruction**. Drag to orbit, compare with **Show RGB-D**, then **Save PLY** to keep the fitted model.

For manual control, switch to **Free flight** and choose **Focus flight controls** in the drone camera. To fly without installing the optional packages, run `python3 serve_workbench.py` or double-click [Launch-SmartDroneScan.cmd](Launch-SmartDroneScan.cmd).

### Benchmark an online policy

Choose a **Scene** at the top of **Benchmark** and click **Run NBV**. The browser runs a 12-step next-best-view policy through the local flight API. **Preview** shows the next validated target without moving. **Step** executes one decision and preserves the map. **Run NBV** continues a partial run to 12 policy arrivals. **Reset** starts a clean comparison. Set the gimbal before the first command. Changing it at launch replaces observation zero and clears the preview. A 12-step flight then produces exactly 13 observations. Once flying, a camera move back to level is recorded on the timeline.

Each observation supplies a 16 × 9 depth image, camera basis and pose. [Online NBV](example-algorithm.mjs) traces measured rays into a 25 cm map of free space and surface hits. It proposes up to 30 translations through clear depth patches, scores possible camera directions by the number of unknown cells visible before a known surface, and favors clearance and distance from previous positions. A low fraction of new surface hits widens the yaw search. The simulator checks candidates in rank order against the swept drone radius and supported flight area. If none passes, the drone turns to scan from its current position. Only the simulator reads the scene triangles.

The readings above the views follow the timeline. **Travel** is cumulative translation in metres, **World Y** is the current vertical coordinate and **Depth hits** counts valid sparse rays. **Observed voxels** counts distinct 15 cm cells hit by measured surface points, including the initial observation. **New** counts cells added by the latest observation. These counts depend on sampling density and flight distance. They do not estimate a percentage of the full scene or measure reconstruction accuracy.

**Play replay** starts playback. Use the timeline arrows to compare individual observations. **Export replay** saves poses, command outcomes and per-observation metrics as JSON. **Open replay** restores the flight on the matching scene and rebuilds its RGB-D surface.

### Connect your own algorithm

From **Benchmark**, select **Connect your algorithm** and leave the workbench visible. Run one command from the repository root. On Windows, replace `python3` with `py -3.11`. Use the port displayed in the workbench.

```bash
python3 examples/spatial-strategy.py --url http://127.0.0.1:8000 --steps 6 --replay flight.json --metrics flight.csv
python3 examples/spatial-strategy.py --url http://127.0.0.1:8000 --steps 6 --policy examples/body-only.py
python3 examples/spatial-strategy.py --url http://127.0.0.1:8000 --steps 6 --map-every 3 --holdout
```

The first command runs a depth clearance policy and saves both trajectory and metrics. The second runs a [depth frontier policy](examples/body-only.py) that sends only position and body yaw. When a program releases control, **Last policy** shows its name and the number of steps it reached. The bridge stays open for another program. For a matched starting pose, use **Reset** and reconnect before the next program. A [panoramic example](examples/survey-strategy.py) and an expandable waypoint recipe under **Connect your algorithm** demonstrate independent camera control.

The third command fits maps after arrivals 3 and 6. It withholds the middle camera of each fit and reports its image error separately. Move the timeline to step 5 to see the first map again. The next call to your policy receives the latest available snapshots in `state["reconstructions"]`. [Mapping API and evaluation](docs/spatial-flight-api.md#fit-gaussians-from-measured-views)

A Python policy exports `choose_viewpoints(state, turn)`. Yield absolute XYZ in metres and body yaw in radians. The client handles run and observation identifiers and tries the next candidate after rejection. With **Gimbal on**, omitted camera yaw or pitch retains its last value. With **Gimbal off**, both angles stay at zero, so the camera remains level and turns with the body. [Spatial flight API](docs/spatial-flight-api.md)

### Compare two flights

Select **Run NBV** and use **Export replay** to save `nbv.json`. Select **Reset**, keep the same scene and gimbal setting, and click **Connect your algorithm**. Run the first Python example above to save `flight.json`. Put both files in the repository root and compare the first six arrivals.

```bash
python3 examples/compare-flights.py nbv.json flight.json --steps 6
```

The tool checks that the scene, starting pose, first observation and voxel size match. It reports newly observed surface cells, travel and simulated time. Check distance alongside gain. A policy that sees more of the room in six moves may also have flown twice as far.

## Fly your own scene

The default [Atelier catalog](examples/gallery/scenes.json) is a working template. Copy its folder, replace the GLB with your own indoor scene, and set the file name, up axis and floor height in the JSON. Run `python3 serve_workbench.py --manifest /path/to/scenes.json` from the repository root. You can list several rooms in the same file.

- **Single GLB.** Click **Import GLB**, choose the up axis, and open a self-contained `.glb` file. You can also supply a navigation JSON. The browser reads the files locally. Use embedded textures and a GLB up to 160 MiB with Draco, meshopt, and Basis/KTX2 compression disabled. **Open Inspection Lab** exercises the same import path with the [bundled model](examples/inspection-lab.glb).
- **Local scan collection.** Start with `python3 serve_workbench.py --port 8000 --manifest /path/to/scenes.json` and select a scan in **Scene**. The server accepts the original SmartDroneScan `simulator_app/web/scenes.json` for an installed Replica collection or a `smartdronescan-dataset-v1` manifest you create for your own GLBs. See the [scene catalog schema and examples](docs/simulator-api.md#serve-a-dataset-catalog).

From PowerShell, pass your original Replica project location to the launcher. Use `--reconstruction-root "D:\Mapper Output"` to enable local mapper snapshots. If that port is serving a different catalog or you are starting with a reconstruction root, choose an available port.

```powershell
.\Launch-SmartDroneScan.cmd --manifest "D:\SmartDroneScan Research\simulator_app\web\scenes.json" --asset-root "D:\SmartDroneScan Research" --default-scene replica-room_0 --port 8001
```

## Review a reconstruction

For a fixed flight, choose **Import GLB → Open Inspection Lab**. Use **Open replay** to load [inspection-lab-flight.json](examples/inspection-lab-flight.json), jump to **Last frame** and click **Fit 3DGS**. Keep the same scene loaded when reopening a flight.

| Mode | What you see | How to try it |
| --- | --- | --- |
| RGB-D | A fast surface preview after each observation | Fly or open a replay |
| CPU 3DGS | A fitted map from up to 13 calibrated views through the playhead | **Fit 3DGS** or `--map-every 3` |
| External mapper | A time-stamped Gaussian model from your own pipeline | [Publish snapshots](docs/spatial-flight-api.md#publish-reconstruction-snapshots) or import a PLY |

The [reference fitter](gaussian_mapper.py) estimates Gaussian centres and footprints from depth, then optimizes color and opacity against the observed images. Geometry stays fixed. The small CPU model uses view-independent color and a limited number of layers per ray. Expect gaps on unseen surfaces and blur at thin edges. Training RGB error measures the fit to those images. Use `--holdout` to check an unseen view. The flight replay stores poses and metrics. Save the PLY separately or refit from the replay on the same scene.

**RGB-D surface** shows colored patches built from the camera image and optical depth at each recorded viewpoint. The current timeline position determines which viewpoints contribute. Open **Options** in Reconstruction and toggle **Observations** to see the underlying sparse depth samples.

**Options → Exposure lift** in Drone camera brightens the camera, source room and reconstruction previews. Controllers receive the original sensor image. In Reconstruction, turn off **Cutaway** to inspect the full height of the model. Neither control changes the exported PLY.

To review an external 3DGS result, select **Options → Gaussian PLY** in Reconstruction and import a binary little-endian PLY at its corresponding timeline position. The PLY must share the scene's origin, axes, and scale. Choose the up axis before import. The viewer supports up to 1,000,000 splats and 256 MiB, including anisotropy, opacity, and base color. A local mapper can also publish time-stamped snapshots while the flight progresses. [Reconstruction interface](docs/spatial-flight-api.md#publish-reconstruction-snapshots)

## Compare grid strategies

Open [Grid comparison](http://127.0.0.1:8000/?mode=grid) to compare two viewpoint policies or route planners on the same occupancy grid. Both strategies share a starting cell, move budget, and omnidirectional sensor. Play either run on the shared timeline, compare **Coverage over time**, or save both runs with **Export comparison**. [Grid comparison screenshot](docs/media/simulator.jpg)

In **Design Studio** with a **40-move** budget and `A*` for both planners, **Nearest useful view** observes 131 of 219 free cells (59.8%) and **Maximum coverage gain** observes 187 (85.4%). Coverage here counts grid cells seen at least once. The [grid comparison API](docs/simulator-api.md) shows how to add your own policies and planners.

## Research background

SmartDroneScan began with indoor RGB-D reconstruction experiments using Greedy NBV and a port of the ActiveGS mapper and planner, then evaluated pretrained GenNBV and Hestia policies with a shared flight executor. This repository provides the simulator and a local API for policies that run in a separate process. [ActiveGS](https://arxiv.org/abs/2412.17769) · [GenNBV](https://github.com/zjwzcx/GenNBV) · [Hestia](https://github.com/johnnylu305/Hestia-NBV-Demo)

## Development

Run `node --test` and `python3 -B -m unittest discover -s tests` from the repository root. To include cockpit and replay browser tests, install the Python package `playwright` and set `SMARTDRONESCAN_TEST_BROWSER` to the full path of a Chromium or Chrome executable before running the Python suite. Without that variable the browser tests are skipped.

The grid strategy example runs with `node examples/custom-strategy.mjs`. Rendering uses [three.js under the MIT license](vendor/LICENSE).
