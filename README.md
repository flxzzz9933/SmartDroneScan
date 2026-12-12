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

### Try an algorithm from the workbench

The local workbench opens in **External algorithm**. Choose a scene and click **Preview next waypoint** to see the candidate path and target XYZ. **Run example algorithm** starts a fresh flight, uses live depth to choose three outbound viewpoints, and travels back along the confirmed route for three more views. The map distinguishes the dashed next segment from the flown route. The reconstruction grows at recorded viewpoints and follows the shared timeline.

Click **Replay this algorithm flight** to start playback from the first pose. **Export replay** saves the trajectory as JSON. **Open replay** restores its camera poses and rebuilds the RGB-D surface on the matching scene.

### Connect your own algorithm

Click **Connect your algorithm** to see the in-browser waypoint recipe and the local HTTP connection. Open **Try a waypoint recipe in this browser**, edit the relative moves in metres and degrees, then click **Run waypoint recipe**. The browser converts each move to an absolute XYZ and gimbal command using the current observation. The editor accepts bounded numeric JSON and shows the outcome on the same map, camera, and reconstruction.

To use your own program, keep the workbench tab open and use the address under **Connection address and example commands**. The workbench displays the connected program's name and waits for its first valid viewpoint.

```bash
python3 examples/spatial-strategy.py --url http://127.0.0.1:8000 --steps 6 --replay flight.json
python3 examples/spatial-strategy.py --url http://127.0.0.1:8000 --steps 6 --policy examples/survey-strategy.py
```

On Windows, use `py -3.11` in place of `python3`. **Depth clearance** uses sparse depth to choose positions with room to move and saves a replay in `flight.json`. **Panoramic survey** takes successive headings at the same position. Let the first program finish before starting the second. To compare from the same starting pose, use **Reset flight** and reconnect before starting the next program.

Pass `--policy /path/to/my_policy.py` to run a Python file that defines `choose_viewpoints(state, turn)`. Yield target position and orientation. The CLI supplies the run and observation identifiers. Controllers can also implement the HTTP interface directly. [Spatial flight API](docs/spatial-flight-api.md)

## Fly your own scene

- **Single GLB.** Click **Import your scene**, choose the up axis, and open a self-contained `.glb` file. You can also supply a navigation JSON. The browser reads the files locally. Use embedded textures and a GLB up to 160 MiB with Draco, meshopt, and Basis/KTX2 compression disabled. **Open Inspection Lab** exercises the same import path with the [bundled model](examples/inspection-lab.glb).
- **Local scan collection.** Start with `python3 serve_workbench.py --port 8000 --manifest /path/to/scenes.json` and select a scan in **Scene**. The server accepts the original SmartDroneScan `simulator_app/web/scenes.json` for an installed Replica collection or a `smartdronescan-dataset-v1` manifest you create for your own GLBs. See the [scene catalog schema and examples](docs/simulator-api.md#serve-a-dataset-catalog).

From PowerShell, pass your original Replica project location to the launcher. Use `--reconstruction-root "D:\Mapper Output"` to enable local mapper snapshots. If that port is serving a different catalog or you are starting with a reconstruction root, choose an available port.

```powershell
.\Launch-SmartDroneScan.cmd --manifest "D:\SmartDroneScan Research\simulator_app\web\scenes.json" --asset-root "D:\SmartDroneScan Research" --default-scene replica-room_0 --port 8001
```

## Review a reconstruction

**RGB-D surface** shows colored patches built from the camera image and optical depth at each recorded viewpoint. The current timeline position determines which viewpoints contribute. Toggle **Observations** to see the underlying sparse depth samples.

**Exposure lift** brightens the camera and RGB-D displays. Controllers receive the original sensor image.

To review an external 3DGS result, import a binary little-endian **Gaussian PLY** at its corresponding timeline position. The PLY must share the scene's origin, axes, and scale. Choose the up axis before import. The viewer supports up to 1,000,000 splats and 256 MiB, including anisotropy, opacity, and base color. A local mapper can also publish time-stamped snapshots while the flight progresses. [Reconstruction interface](docs/spatial-flight-api.md#publish-reconstruction-snapshots)

## Compare grid strategies

Open [Grid comparison](http://127.0.0.1:8000/?mode=grid) to compare two viewpoint policies or route planners on the same occupancy grid. Both strategies share a starting cell, move budget, and omnidirectional sensor. Play either run on the shared timeline, compare **Coverage over time**, or save both runs with **Export comparison**. [Grid comparison screenshot](docs/media/simulator.jpg)

In **Design Studio** with a **40-move** budget and `A*` for both planners, **Nearest useful view** observes 131 of 219 free cells (59.8%) and **Maximum coverage gain** observes 187 (85.4%). Coverage here counts grid cells seen at least once. The [grid comparison API](docs/simulator-api.md) shows how to add your own policies and planners.

## Research background

SmartDroneScan began with indoor RGB-D reconstruction experiments using Greedy NBV and a port of the ActiveGS mapper and planner, then evaluated pretrained GenNBV and Hestia policies with a shared flight executor. This repository provides the simulator and a local API for policies that run in a separate process. [ActiveGS](https://arxiv.org/abs/2412.17769) · [GenNBV](https://github.com/zjwzcx/GenNBV) · [Hestia](https://github.com/johnnylu305/Hestia-NBV-Demo)

## Development

Run `node --test` and `python3 -B -m unittest discover -s tests` from the repository root. The grid strategy example runs with `node examples/custom-strategy.mjs`. Rendering uses [three.js under the MIT license](vendor/LICENSE).
