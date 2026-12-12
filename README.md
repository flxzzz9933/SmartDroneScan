# SmartDroneScan

SmartDroneScan is a 3D drone simulator for testing next-best-view policies in indoor scenes. Fly with the keyboard or run your own controller in a separate process. The simulator checks the whole path against scene geometry and the mapped flight area. A shared timeline links the camera, flown route, ground truth, and the reconstruction built from the flight's RGB-D observations.

![Inspection Lab algorithm replay showing the RGB-D surface, first-person camera, flown route, and ground-truth scene](docs/media/spatial-flight.png)

Open the [Inspection Lab flight replay](examples/inspection-lab-flight.json) from the repository. Select **Inspection Lab** in **Free flight**, choose **Open replay**, and click **Play replay**.

## Fly a 3D scene

On Windows, double-click [Launch-SmartDroneScan.cmd](Launch-SmartDroneScan.cmd) to start Inspection Lab and open it in your browser. It uses your installed Python 3.11 or later and reuses a matching workbench already on port 8000. Keep its window open while flying.

From a terminal on any platform, start the local server from the repository root.

```bash
python3 serve_workbench.py --port 8000
```

Open the [workbench](http://127.0.0.1:8000/). With no dataset configured, the bundled **Inspection Lab** opens automatically. Select **Free flight** and use **Focus flight controls** to fly with the keys shown in the Drone camera. **Demo flight** runs a short manual-mode route.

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
```

The first command runs a depth clearance policy and saves both trajectory and metrics. The second runs a [depth frontier policy](examples/body-only.py) that sends only position and body yaw. When a program releases control, **Last policy** shows its name and the number of steps it reached. The bridge stays open for another program. For a matched starting pose, use **Reset** and reconnect before the next program. A [panoramic example](examples/survey-strategy.py) and an expandable waypoint recipe under **Connect your algorithm** demonstrate independent camera control.

A Python policy exports `choose_viewpoints(state, turn)`. Yield absolute XYZ in metres and body yaw in radians. The client handles run and observation identifiers and tries the next candidate after rejection. With **Gimbal on**, omitted camera yaw or pitch retains its last value. With **Gimbal off**, both angles stay at zero, so the camera remains level and turns with the body. [Spatial flight API](docs/spatial-flight-api.md)

### Compare two flights

Select **Run NBV** and use **Export replay** to save `nbv.json`. Select **Reset**, keep the same scene and gimbal setting, and click **Connect your algorithm**. Run the first Python example above to save `flight.json`. Put both files in the repository root and compare the first six arrivals.

```bash
python3 examples/compare-flights.py nbv.json flight.json --steps 6
```

The tool checks that the scene, starting pose, first observation and voxel size match. It reports newly observed surface cells, travel and simulated time. Check distance alongside gain. A policy that sees more of the room in six moves may also have flown twice as far.

## Fly your own scene

- **Single GLB.** Click **Import GLB**, choose the up axis, and open a self-contained `.glb` file. You can also supply a navigation JSON. The browser reads the files locally. Use embedded textures and a GLB up to 160 MiB with Draco, meshopt, and Basis/KTX2 compression disabled. **Open Inspection Lab** exercises the same import path with the [bundled model](examples/inspection-lab.glb).
- **Local scan collection.** Start with `python3 serve_workbench.py --port 8000 --manifest /path/to/scenes.json` and select a scan in **Scene**. The server accepts the original SmartDroneScan `simulator_app/web/scenes.json` for an installed Replica collection or a `smartdronescan-dataset-v1` manifest you create for your own GLBs. See the [scene catalog schema and examples](docs/simulator-api.md#serve-a-dataset-catalog).

From PowerShell, pass your original Replica project location to the launcher. Use `--reconstruction-root "D:\Mapper Output"` to enable local mapper snapshots. If that port is serving a different catalog or you are starting with a reconstruction root, choose an available port.

```powershell
.\Launch-SmartDroneScan.cmd --manifest "D:\SmartDroneScan Research\simulator_app\web\scenes.json" --asset-root "D:\SmartDroneScan Research" --default-scene replica-room_0 --port 8001
```

## Review a reconstruction

**RGB-D surface** shows colored patches built from the camera image and optical depth at each recorded viewpoint. The current timeline position determines which viewpoints contribute. Open **Options** in Reconstruction and toggle **Observations** to see the underlying sparse depth samples.

**Options → Exposure lift** in Drone camera brightens the camera and RGB-D displays. Controllers receive the original sensor image.

To review an external 3DGS result, select **Options → Gaussian PLY** in Reconstruction and import a binary little-endian PLY at its corresponding timeline position. The PLY must share the scene's origin, axes, and scale. Choose the up axis before import. The viewer supports up to 1,000,000 splats and 256 MiB, including anisotropy, opacity, and base color. A local mapper can also publish time-stamped snapshots while the flight progresses. [Reconstruction interface](docs/spatial-flight-api.md#publish-reconstruction-snapshots)

## Compare grid strategies

Open [Grid comparison](http://127.0.0.1:8000/?mode=grid) to compare two viewpoint policies or route planners on the same occupancy grid. Both strategies share a starting cell, move budget, and omnidirectional sensor. Play either run on the shared timeline, compare **Coverage over time**, or save both runs with **Export comparison**. [Grid comparison screenshot](docs/media/simulator.jpg)

In **Design Studio** with a **40-move** budget and `A*` for both planners, **Nearest useful view** observes 131 of 219 free cells (59.8%) and **Maximum coverage gain** observes 187 (85.4%). Coverage here counts grid cells seen at least once. The [grid comparison API](docs/simulator-api.md) shows how to add your own policies and planners.

## Research background

SmartDroneScan began with indoor RGB-D reconstruction experiments using Greedy NBV and a port of the ActiveGS mapper and planner, then evaluated pretrained GenNBV and Hestia policies with a shared flight executor. This repository provides the simulator and a local API for policies that run in a separate process. [ActiveGS](https://arxiv.org/abs/2412.17769) · [GenNBV](https://github.com/zjwzcx/GenNBV) · [Hestia](https://github.com/johnnylu305/Hestia-NBV-Demo)

## Development

Run `node --test` and `python3 -B -m unittest discover -s tests` from the repository root. To include cockpit and replay browser tests, install the Python package `playwright` and set `SMARTDRONESCAN_TEST_BROWSER` to the full path of a Chromium or Chrome executable before running the Python suite. Without that variable the browser tests are skipped.

The grid strategy example runs with `node examples/custom-strategy.mjs`. Rendering uses [three.js under the MIT license](vendor/LICENSE).
