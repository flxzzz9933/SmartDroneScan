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

1. Read the state and remember its `runId` and `observationId`.
2. Compute a target and submit it with both IDs. Treat the returned `commandId` as acknowledgment that the server received the request.
3. Poll state for the matching `lastCommand`. Use its outcome and the actual pose to decide what to do next. An accepted command may still be in motion. A rejected command leaves the current pose available for recovery.
4. Use the next observation for the next decision. Loading another scene invalidates requests tied to the old session.

`GET state` includes `connected` and `readyForCommand`. A valid `POST commands` returns HTTP 202 and a queued command ID. A busy workbench, a disconnected browser, or a stale observation produces HTTP 409. Wait for readiness and obtain a new observation before retrying.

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
| `bodyYaw` | Body heading in radians. Zero faces +X, and positive yaw turns toward +Z. |
| `cameraYaw` | Gimbal yaw in radians relative to the body. |
| `cameraPitch` | Gimbal pitch in radians, limited to ±80°. Positive angles look up. |
| `timeSeconds` | Simulator time reported for the published pose. |
| `camera` | World-space optical position and forward/right/up vectors, pinhole intrinsics, and a 320×180 PNG as a data URL when rendering is available. |
| `camera.depth` | Sparse 16×9 pinhole depth with its own pixel intrinsics. Values are row-major optical-axis distances in meters, up to 12 m. `null` means no surface returned within range. |

State also includes scene identity, the simulator's spatial bounds, the drone radius, and the actual body and camera pose. Use the camera image and pose as the observation for a viewpoint policy. The package provides a kinematic visual simulator. A controller can implement its own mapping, dense depth model, or multi-waypoint planner. Each command requests a straight segment of up to 8 m. The simulator checks the swept drone volume along the segment. Compose longer routes as multiple accepted decisions. The sparse depth uses the first mesh intersection and treats surfaces as opaque. Full scene meshes and the overview exist for simulation and review, so evaluating an observation-driven policy requires keeping those out of its input.

## Replay and scene data

The four views share the same replay position. Download a replay from the workbench or save the replay endpoint response. The recording includes completed segments and final command outcomes, including rejection reasons. Import the JSON after opening the same scene and orientation. The workbench reconstructs the replay from the recorded flight time and poses.

For a working controller, run the [Python example](../examples/spatial-strategy.py) with `--help` or follow the quick start in the [README](../README.md#fly-a-3d-scene).

The [scene catalog and grid comparison API](simulator-api.md) explains local datasets, scene units, mesh format constraints, and the optional two-dimensional baseline.
