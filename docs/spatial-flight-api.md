# Spatial flight API

The local Python server relays decisions between a controller and the browser's Spatial flight session. The browser loads the scene, executes motion, renders the camera, and publishes its next observation. A controller can run Python, C++, a neural policy, or any other program that can read and write JSON over HTTP.

## Start a session

Run `python3 serve_workbench.py --port 8000` from the repository root. On Windows, use `py -3.11` in place of `python3`. Open [Benchmark](http://127.0.0.1:8000/?mode=external), select a scene, and click **Connect your algorithm**. Keep the browser visible while the controller runs. Copy the command for your port, or run the following example in another terminal from the repository root.

```bash
python3 examples/spatial-strategy.py --url http://127.0.0.1:8000 --policy examples/body-only.py --steps 6 --replay flight.json --metrics flight.csv
```

The [body-only policy](../examples/body-only.py) selects a clear depth sector or turns in place after a low-gain observation. It sends only position and body heading. For a fixed camera, switch **Gimbal** off before connecting. After the client releases control, click **Play replay**. Use **Reset** and reconnect for a fresh comparison.

**Preview** shows a validated next viewpoint. **Step** flies one decision. **Run NBV** continues a partial survey to 12 arrivals through the same HTTP protocol. Under **Connect your algorithm**, expand **Try a waypoint recipe in this browser** to run editable relative moves. Its numeric JSON fields are `forward`, `right`, and `up` in metres, and `bodyTurn`, `cameraTurn`, and `cameraTilt` in degrees.

| Method and path | Purpose |
| --- | --- |
| `GET /api/flight/v1/state` | Read the latest observation and most recent command status. |
| `POST /api/flight/v1/strategy/attach` | Reserve this run for one named strategy and receive its command credential. |
| `POST /api/flight/v1/strategy/heartbeat` | Keep the strategy attachment live. |
| `POST /api/flight/v1/strategy/release` | Disconnect the strategy and release the run for another process. |
| `POST /api/flight/v1/commands` | Submit one absolute target pose for that observation. |
| `GET /api/flight/v1/replay` | Get the session's recorded trajectory, command history and per-observation metrics. |
| `POST /api/flight/v1/reconstructions` | Publish a Gaussian snapshot for an observation from the current run. |
| `POST /api/flight/v1/fit-gaussians` | Fit a bounded batch of RGB-D views and return a PLY or publish it on the active timeline. |

## Control loop

1. Read a `connected` state and attach with `{"runId":"value from state","name":"My policy"}`. HTTP 201 returns `id`, `name`, and `strategyToken`. Copy the returned `id` into the `strategyId` field for later requests. The browser shows the strategy name.
2. Send the `runId`, `strategyId`, and `strategyToken` to the heartbeat endpoint every 2 seconds while working. The attachment expires after 12 seconds without a heartbeat or an accepted command. A second process can attach after release or expiration.
3. Wait for `readyForCommand`. Read `observationId`, `pose`, and `camera` together. Submit the chosen target with the session, observation, and strategy fields. HTTP 202 returns a `commandId` with status `queued`.
4. Poll for the matching `lastCommand.commandId`. A move in progress may report `accepted`. Wait for `arrived` or `rejected`. A rejection includes `reason`. Read the new observation after `arrived`. Retry a rejected flight from the same observation if its ID is still current.
5. When finished, call the release endpoint with the same fields as heartbeat. Disabling the browser controller revokes its attachment. Changing scenes or resetting the flight creates a new `runId`.

`GET state` returns HTTP 404 before the browser publishes its first observation. After disconnect, the last state is readable with `connected: false`. `POST commands` returns HTTP 400 for malformed JSON or invalid pose fields and HTTP 409 for a busy or disconnected browser, outdated run or observation, or obsolete strategy credential. These errors include an `error` field. Bounds and geometry checks run in the browser after a valid request is queued, so read `lastCommand` for that decision.

Use the values from the current state before choosing a target. The values below only show the command shape.

```json
{
  "runId": "value from state",
  "observationId": 12,
  "strategyId": "id from attach",
  "strategyToken": "strategyToken from attach",
  "position": { "x": 0.8, "y": 1.35, "z": 0.6 },
  "bodyYaw": 0.25,
  "cameraYaw": -0.45,
  "cameraPitch": 0.2
}
```

Both camera angles are optional. Each omitted angle keeps its value from the current observation. When `gimbalEnabled` is false, the bridge validates any supplied angles and sets both to zero. A body-only client still must supply the current run, observation and strategy fields with its position and body yaw.

## Frames and units

| Value | Convention |
| --- | --- |
| `position` | Absolute scene coordinates in meters. Local scenes are normalized to Y-up before flight. |
| `bodyYaw` | Body heading in radians within ±π. Zero faces +X, and positive yaw turns toward +Z. |
| `cameraYaw` | Gimbal yaw in radians within ±π, relative to the body. |
| `cameraPitch` | Gimbal pitch in radians, limited to ±80°. Positive angles look up. |
| `gimbalEnabled` | When false, the workbench sets both gimbal angles to zero. Body yaw remains available. |
| `pose`, `timeSeconds` | Simulator pose and time at which the current `camera` observation was captured. |
| `flight.currentPose`, `flight.timeSeconds` | Latest progress reported by the browser, including intermediate poses during flight. |
| `camera` | World-space optical position and forward/right/up vectors, `intrinsics`, and `rgbDataUrl` with the 320×180 camera PNG. |
| `camera.depth` | Sparse 16×9 pinhole depth with its own pixel intrinsics. Values are row-major optical-axis distances in meters, up to 12 m. `null` means no surface returned within range. |
| `camera.mappingDepth` | Denser 96×54 optical depth, with the same axes and its own intrinsics, for user mappers. Recorded at the same pose. Flight metrics still use the 16×9 sensor. |
| `reconstructions` | Published maps ordered by time. Each entry supplies its observation ID, simulated time and a same-server PLY URL. The CPU fitter also includes a `report`. |

To turn a depth sample at column `u` and row `v` into a world point, multiply `forward + ((u - cx) / fx) * right + ((cy - v) / fy) * up` by the sample value, then add `camera.position`. Use `fx`, `fy`, `cx`, and `cy` from `camera.depth` for depth, and from `camera.intrinsics` for the RGB image. Pixel coordinates begin at the upper-left pixel center at `(0, 0)`. The sparse depth uses the first mesh intersection and treats surfaces as opaque.

State also includes scene identity, flight bounds, the drone radius, and `scene.flightDomain`. Its `min` and `max` are the horizontal envelope of the map. The browser checks the full swept segment against scene triangles and supported floor cells inside this envelope. Enclosed Replica entries also check for surfaces above and below the sampled path. Each command requests a straight segment of up to 8 m, with translation and rotation interpolated over the same time interval. Compose longer routes with multiple accepted decisions.

## Per-observation metrics

Read `state.metrics` for the current observation and `replay.metrics` for the full run. **Export replay** and the CLI's `--replay` save the JSON. The CLI's `--metrics` writes the same rows to CSV, including observations recorded before the current client attached. A fresh run with six arrivals has seven rows including the launch pose. A rejected target adds no observation.

| Field | Meaning |
| --- | --- |
| `observationId`, `timeSeconds` | Zero-based observation number and capture time in simulated seconds. |
| `distanceM` | Cumulative 3D translation in metres. A turn in place adds zero. |
| `depthHits` | Valid sparse depth samples in this frame, at most 144. |
| `newVoxels` | Distinct surface cells first observed in this frame. |
| `observedVoxels` | Cumulative distinct surface cells hit by depth samples. |
| `voxelSizeM` | Edge length of a measurement cell, 0.15 m. |

Compare counts at matched travel distances or observation budgets on the same scene and starting pose. They depend on sampling density and do not measure reconstruction accuracy or the fraction of the scene covered.

### Compare exported flights offline

Run `python3 examples/compare-flights.py baseline.json candidate.json` with two or more replay files. The tool checks the scene fingerprint, initial body and camera pose, voxel size and launch observation. It compares all flights at the shortest completed step count. Use `--steps 4` to choose an earlier shared step.

The table follows input order. Images include the launch view. Added voxels count only cells first seen after launch. Read travel distance and simulated time alongside the gain because the same number of steps can involve different distances. The counts do not measure ground-truth coverage.

## Replay and scene data

The four views share the same replay position. The recording includes completed segments and final command outcomes, including rejection reasons. On import, open the same scene and orientation. The workbench re-renders RGB-D at the recorded poses and rebuilds the surface up to the selected time. Keep your PLY files alongside exported replays to load external snapshots at their corresponding replay times.

## Fit Gaussians from measured views

Install [NumPy and Pillow](../requirements-3dgs.txt) in the Python environment that runs the server. After clicking **Connect your algorithm**, try this command from the repository root.

```bash
python3 examples/spatial-strategy.py --url http://127.0.0.1:8000 --steps 6 --map-every 3 --holdout
```

The controller captures the launch view and each arrival. Every three arrivals and at the final step it fits a new map from scratch. The controller keeps its lease alive while waiting for the fit. Read `state["reconstructions"][-1]` on the next turn if the array is nonempty. Its `url` is relative to the workbench origin. Maps live in memory until the flight is reset or the server exits. Use **Save PLY** at each desired timestamp before starting a new run.

For independent fitting, send JSON to `POST /api/flight/v1/fit-gaussians`. The following Python fragment builds the request from previously saved state responses. Keep frames from one flight, in order. No attachment or dataset paths are required for this mode.

```python
import base64
import json
from pathlib import Path
from urllib.request import Request, urlopen

def fit_views(states, origin="http://127.0.0.1:8000"):
    frames = []
    for state in states:
        camera = state["camera"].copy()
        camera["depth"] = camera.pop("mappingDepth", camera["depth"])
        frames.append({"observationId": state["observationId"], "camera": camera})
    request = Request(origin + "/api/flight/v1/fit-gaussians",
                      json.dumps({"frames": frames}).encode(),
                      {"Content-Type": "application/json"})
    with urlopen(request, timeout=120) as response:
        result = json.load(response)
    Path("map.ply").write_bytes(base64.b64decode(result["plyBase64"]))
    return result["report"]
```

| Field | Contract |
| --- | --- |
| `frames` | 1–13 strictly increasing observation IDs, 320×180 PNG data URLs and calibrated 16×9, 32×18 or 96×54 optical depth. Limit 8 MiB per request. For longer flights the UI and client evenly sample at most 13 views, including both ends. |
| `holdoutId` | Optional interior observation ID. The server sets this view aside before fitting. The CLI uses the middle sampled view for each batch. |
| `publish` | Optional object containing `runId`, `strategyId`, `strategyToken` from the active controller. The last frame must be the current completed observation. The server checks the lease and time again after fitting and returns `snapshot` in place of `plyBase64`. |
| `report` | Training observation IDs, view count, Gaussian count, iterations, elapsed seconds and initial/final RGB mean squared error. Optional `heldOut` includes the validation ID, pixel count, initial/final MSE and `psnrDb` (null for perfect agreement). |

The [CPU mapper](../gaussian_mapper.py) backprojects each valid depth sample and estimates anisotropic footprints from local surface normals. At discontinuities it uses a spherical footprint. It holds centres, scales and orientation fixed and optimizes base color and opacity for ten steps using gradients through front-to-back alpha compositing. Each projected footprint is limited to a 7×7 window and each pixel uses at most 24 layers.

The error uses downsampled sRGB in [0, 1] on all pixels with valid measured depth. Rays missed by the map contribute background color. Validation RGB cannot affect fitting or checkpoint selection. A withheld view may have higher error after training. This tests generalization to one camera within this flight. For comparisons between policies, use the same independent evaluation cameras. Simulated flight time excludes reconstruction latency.

Only one fit runs at a time. HTTP 409 signals a busy fitter, a changed flight, an expired lease, a duplicate timestamp or the 64 MiB in-memory map limit. HTTP 503 means the server needs the optional packages. Canceling a browser request drops the result while the current CPU fit may still finish. The browser only shows snapshots at or before the playhead.

## Publish reconstruction snapshots

Start the server with `--reconstruction-root /path/to/mapper-output`. Enable the controller in the browser to supply RGB, depth, time, camera pose, and scene identity to your mapper. The mapper can read these observations independently of the process that submits flight decisions.

For each snapshot, write a finished binary little-endian Gaussian PLY with a distinct name under the configured directory. Export it in the flight's Y-up world frame in meters. If your mapper stores coordinates relative to its first camera or an internal origin, transform the Gaussian centers and rotations into the flight world frame before export. Publish with the `runId`, `scene.fingerprint`, and `observationId` of the last observation included in that model.

```json
{
  "runId": "value from state",
  "sceneFingerprint": "scene.fingerprint from state",
  "observationId": 12,
  "file": "run-example/view-012.ply",
  "label": "External mapper · view 12"
}
```

`POST /api/flight/v1/reconstructions` returns HTTP 201 and a `url` scoped to the active run. The server uses the time associated with the observation, and the workbench displays the latest published snapshot at or before the timeline position. Preserve each snapshot file after publishing so earlier timeline positions remain available. Up to 120 snapshots per run are accepted. The PLY renderer uses base spherical-harmonic color, log-scale, quaternion rotation, and opacity from each Gaussian. The replay JSON records the flight and command history. Import PLY snapshots separately under **Reconstruction → Options → Gaussian PLY**.

For a working controller, run the Python example with `--help` or follow the quick start. Its `--policy` option calls `choose_viewpoints(state, turn)`, where `turn` is the zero-based decision number in this process. Yield one or more dictionaries with `position` and `bodyYaw`. Include `cameraYaw` and `cameraPitch` to steer the gimbal. The CLI adds the current run, observation, and attachment identifiers before sending the command. Add these identifiers yourself when calling HTTP directly. The example tries poses in order when the simulator rejects a candidate. Set `STRATEGY_NAME` in the policy file to control the label shown in the browser. [Python controller](../examples/spatial-strategy.py), [panoramic policy](../examples/survey-strategy.py), [quick start](../README.md#connect-your-own-algorithm)

The [scene catalog and grid comparison API](simulator-api.md) explains local datasets, scene units, mesh format constraints, and the optional two-dimensional baseline.
