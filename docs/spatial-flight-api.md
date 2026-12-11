# Spatial flight API

The local Python server relays decisions between a controller and the browser's Spatial flight session. The browser loads the scene, executes motion, renders the camera, and publishes its next observation. A controller can run Python, C++, a neural policy, or any other program that can read and write JSON over HTTP.

## Start a session

Run `python3 serve_workbench.py --port 8000` from the repository root. Open [the workbench](http://127.0.0.1:8000/), load a GLB scene, and select **Spatial flight**. [Open directly in Spatial flight](http://127.0.0.1:8000/?mode=spatial). Keep the browser open while the controller runs.

| Method and path | Purpose |
| --- | --- |
| `GET /api/flight/v1/state` | Read the latest observation and most recent command status. |
| `POST /api/flight/v1/commands` | Submit one absolute target pose for that observation. |
| `GET /api/flight/v1/replay` | Get the session's recorded trajectory and command history. |

## Control loop

1. Wait for `connected` and `readyForCommand` in the state. Read `runId`, `observationId`, `pose`, and `camera` together.
2. Compute a target and submit it with both IDs. HTTP 202 returns a `commandId` with status `queued`.
3. Poll for the matching `lastCommand.commandId` and wait for `arrived` or `rejected`. A move in progress may report `accepted`. A rejection includes a `reason` string.
4. Read the new observation after `arrived`. A rejected flight can be retried from the same observation when its ID is still current. Loading or resetting a scene creates a new `runId`.

`GET state` returns HTTP 404 before the browser publishes its first observation. `POST commands` returns HTTP 400 for malformed JSON or invalid pose fields, and HTTP 409 for a busy or disconnected browser or an outdated run or observation. These errors include an `error` field. Bounds and geometry checks run in the browser after a valid request is queued, so read `lastCommand` for that decision.

Use the values from the current state before choosing a target. The values below only show the command shape.

```json
{
  "runId": "value from state",
  "observationId": 12,
  "position": { "x": 0.8, "y": 1.35, "z": 0.6 },
  "bodyYaw": 0.25,
  "cameraYaw": -0.45,
  "cameraPitch": 0.2
}
```

## Frames and units

| Value | Convention |
| --- | --- |
| `position` | Absolute scene coordinates in meters. Local scenes are normalized to Y-up before flight. |
| `bodyYaw` | Body heading in radians within ±π. Zero faces +X, and positive yaw turns toward +Z. |
| `cameraYaw` | Gimbal yaw in radians within ±π, relative to the body. |
| `cameraPitch` | Gimbal pitch in radians, limited to ±80°. Positive angles look up. |
| `pose`, `timeSeconds` | Simulator pose and time at which the current `camera` observation was captured. |
| `flight.currentPose`, `flight.timeSeconds` | Latest progress reported by the browser, including intermediate poses during flight. |
| `camera` | World-space optical position and forward/right/up vectors, `intrinsics`, and `rgbDataUrl` with the 320×180 camera PNG. |
| `camera.depth` | Sparse 16×9 pinhole depth with its own pixel intrinsics. Values are row-major optical-axis distances in meters, up to 12 m. `null` means no surface returned within range. |

To turn a depth sample at column `u` and row `v` into a world point, multiply `forward + ((u - cx) / fx) * right + ((cy - v) / fy) * up` by the sample value, then add `camera.position`. Use `fx`, `fy`, `cx`, and `cy` from `camera.depth` for depth, and from `camera.intrinsics` for the RGB image. Pixel coordinates begin at the upper-left pixel center at `(0, 0)`. The sparse depth uses the first mesh intersection and treats surfaces as opaque.

State also includes scene identity, flight bounds, and the drone radius. Each command requests a straight segment of up to 8 m, with translation and camera rotation interpolated over the same time interval. The simulator checks the swept drone volume along the segment. Compose longer routes as multiple accepted decisions. Full scene meshes and the overview are available for simulation and review. Give an observation-driven policy its camera observation and pose.

## Replay and scene data

The four views share the same replay position. Download a replay from the workbench or save the replay endpoint response. The recording includes completed segments and final command outcomes, including rejection reasons. Import the JSON after opening the same scene and orientation. The workbench reconstructs the replay from the recorded flight time and poses.

For a working controller, run the [Python example](../examples/spatial-strategy.py) with `--help` or follow the quick start in the [README](../README.md#fly-a-3d-scene).

The [scene catalog and grid comparison API](simulator-api.md) explains local datasets, scene units, mesh format constraints, and the optional two-dimensional baseline.
