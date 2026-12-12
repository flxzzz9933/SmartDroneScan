"""Send local viewpoint decisions to an open Spatial flight tab with Python's standard library."""

import argparse
import csv
import importlib.util
import json
import math
from pathlib import Path
from threading import Event, Thread
import time
from urllib.error import HTTPError
from urllib.parse import urlsplit
from urllib.request import Request, urlopen


class FlightClient:
    def __init__(self, workbench):
        parsed = urlsplit(workbench)
        if parsed.scheme != 'http' or parsed.hostname not in {'localhost', '127.0.0.1'} or parsed.username or parsed.password:
            raise ValueError('Use the HTTP loopback workbench address.')
        self.base = f'http://{parsed.netloc}/api/flight/v1/'
        self.lease = {}

    def request(self, endpoint, payload=None):
        body = None if payload is None else json.dumps(payload, separators=(',', ':')).encode('utf-8')
        request = Request(self.base + endpoint, data=body, headers={'Content-Type': 'application/json'})
        try:
            with urlopen(request, timeout=120 if endpoint == 'fit-gaussians' else 5) as response:
                return json.load(response)
        except HTTPError as error:
            message = json.load(error).get('error')
            raise RuntimeError(f'HTTP {error.code} — {message}') from None

    def await_state(self, predicate, run_id=None):
        deadline = time.monotonic() + 20
        while time.monotonic() < deadline:
            state = self.request('state')
            if not state['connected']:
                raise RuntimeError('In Benchmark, click Connect your algorithm and keep the tab visible.')
            if run_id is not None and state['runId'] != run_id:
                raise RuntimeError('The Spatial flight run changed. Start the strategy again on the selected scene.')
            if predicate(state):
                return state
            time.sleep(.15)
        raise RuntimeError('The flight did not update within 20 seconds. Keep its workbench tab visible.')

    def attach(self, state, name):
        if state.get('controlMode', 'legacy') == 'legacy':
            return
        attachment = self.request('strategy/attach', {'runId': state['runId'], 'name': name})
        self.lease = {'runId': state['runId'], 'strategyId': attachment['id'], 'strategyToken': attachment['strategyToken']}
        print(f"Attached {attachment['name']} to {state['scene']['name']} ({state['runId']}).", flush=True)

    def keep_alive(self, stop):
        while not stop.wait(2):
            if not self.lease:
                return
            try:
                self.request('strategy/heartbeat', self.lease)
            except (RuntimeError, OSError):
                # The command or state request reports a lost session to the foreground loop.
                pass

    def release(self):
        if self.lease:
            try:
                self.request('strategy/release', self.lease)
            except (RuntimeError, OSError):
                pass
            self.lease = {}


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def choose_viewpoints(state, turn):
    """Try clear camera rays using depth and the captured pose. Replace this function with your model."""
    camera = state['camera']
    depth = camera['depth']
    pose = state['pose']
    width, height = depth['width'], depth['height']
    side = -1 if turn % 2 else 1
    preferred_column = depth['cx'] + side * 2
    preferred_row = depth['cy'] + side * 2
    rays = [(abs(x - preferred_column) + abs(y - preferred_row), x, y)
            for y in range(1, height - 1) for x in range(1, width - 1)]
    scene = state['scene']
    limits = scene['bounds']
    radius = scene['bodyRadius'] + .04
    base = {
        'runId': state['runId'], 'observationId': state['observationId'], 'bodyYaw': pose['bodyYaw'],
        'cameraYaw': wrap(pose['cameraYaw'] + side * .29),
        'cameraPitch': max(-.5, min(.5, pose['cameraPitch'] - side * .12)),
    }
    if state.get('gimbalEnabled') is False:
        base.update(cameraYaw=0, cameraPitch=0)
    yielded = 0
    for _, x, y in sorted(rays):
        nearby = [depth['values'][(y + dy) * width + x + dx] for dx, dy in ((0, 0), (1, 0), (-1, 0), (0, 1), (0, -1))]
        clearance = min(depth['maxDepth'] if value is None else value for value in nearby)
        step = min(.55, clearance - .24)
        if step < .13:
            continue
        u = (x - depth['cx']) / depth['fx']
        v = (depth['cy'] - y) / depth['fy']
        position = {axis: pose['position'][axis] + step * (camera['forward'][axis] + u * camera['right'][axis] + v * camera['up'][axis])
                    for axis in 'xyz'}
        if any(not limits['min'][axis] + radius <= position[axis] <= limits['max'][axis] - radius for axis in 'xyz'):
            continue
        yield {**base, 'position': position}
        yielded += 1
        if yielded == 3:
            break
    # A camera-only command acquires a new observation from the same position.
    if state.get('gimbalEnabled') is False:
        yield {**base, 'position': pose['position'], 'bodyYaw': wrap(pose['bodyYaw'] + .60)}
    else:
        yield {**base, 'position': pose['position'], 'cameraYaw': wrap(pose['cameraYaw'] + .60)}


def mapping_frame(state):
    """Send camera measurements only. Keep the policy's sparse depth image intact."""
    camera = state['camera']
    fields = ('position', 'forward', 'right', 'up', 'intrinsics', 'rgbDataUrl')
    return {'observationId': state['observationId'], 'camera': {
        **{key: camera[key] for key in fields},
        'depth': camera.get('mappingDepth', camera['depth']),
    }}


def publish_map(client, frames, holdout=False):
    # Include both ends of long histories, matching the workbench's sample selection.
    last = len(frames) - 1
    count = min(13, len(frames))
    sampled = [frames[math.floor(i * last / (count - 1) + .5)] for i in range(count)]
    payload = {'frames': sampled, 'publish': client.lease}
    if holdout:
        payload['holdoutId'] = sampled[count // 2]['observationId']
    result = client.request('fit-gaussians', payload)
    report = result['report']
    print(f"    3DGS at observation {sampled[-1]['observationId']}: "
          f"{report['gaussians']} splats, RGB MSE {report['initialLoss']:.6f} -> "
          f"{report['finalLoss']:.6f} in {report['seconds']:.2f}s", flush=True)
    if holdout:
        metric = report['heldOut']
        print(f"    Held-out observation {metric['observationId']}: "
              f"RGB MSE {metric['initialLoss']:.6f} -> {metric['finalLoss']:.6f} "
              f"({metric['pixels']} pixels)", flush=True)


def fly(client, steps, choose, run_id, map_every=None, holdout=False):
    frames = []
    for index in range(steps):
        state = client.await_state(lambda item: item['readyForCommand'], run_id)
        if map_every and not frames:
            frames.append(mapping_frame(state))
        for command in choose(state, index):
            queued = client.request('commands', {
                **command, **client.lease,
                'runId': state['runId'], 'observationId': state['observationId'],
            })
            command_id = queued['commandId']

            def finished(item):
                result = item.get('lastCommand') or {}
                return result.get('commandId') == command_id and result['status'] in {'arrived', 'rejected'}

            result = client.await_state(finished, run_id)
            if result['lastCommand']['status'] == 'arrived':
                pose = result['pose']['position']
                metrics = result.get('metrics') or {}
                feedback = (f"  +{metrics['newVoxels']} voxels  total={metrics['observedVoxels']}"
                            if 'newVoxels' in metrics and 'observedVoxels' in metrics else '')
                print(f"{index + 1:02d}  t={result['timeSeconds']:.2f}s  XYZ={pose['x']:.2f}, {pose['y']:.2f}, {pose['z']:.2f} m{feedback}", flush=True)
                if map_every:
                    frames.append(mapping_frame(result))
                    if (index + 1) % map_every == 0 or index + 1 == steps:
                        publish_map(client, frames, holdout)
                break
            print(f"    Rejected: {result['lastCommand']['reason']}")
        else:
            raise RuntimeError('No suggested viewpoint passed the simulator checks.')


def export_metrics(path, replay):
    rows = replay.get('metrics') or []
    if not rows:
        raise ValueError('This workbench did not record metrics. Reload the current workbench and run the policy again.')
    with path.open('w', newline='', encoding='utf-8') as output:
        writer = csv.DictWriter(output, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def load_policy(path):
    spec = importlib.util.spec_from_file_location('local_flight_policy', path.resolve())
    if spec is None or spec.loader is None:
        raise ValueError('Choose a Python source file for --policy.')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    choose = getattr(module, 'choose_viewpoints', None)
    if not callable(choose):
        raise ValueError('The policy must define choose_viewpoints(state, turn).')
    return getattr(module, 'STRATEGY_NAME', path.stem), choose


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--url', default='http://127.0.0.1:8000', help='Local workbench URL.')
    parser.add_argument('--steps', type=int, default=6, choices=range(1, 31), metavar='1–30')
    parser.add_argument('--policy', type=Path, help='Python file exporting choose_viewpoints(state, turn).')
    parser.add_argument('--replay', type=Path, help='Optional path for a completed flight replay JSON.')
    parser.add_argument('--metrics', type=Path, help='Write per-observation metrics for the full run as CSV.')
    parser.add_argument('--map-every', type=int, choices=range(1, 31), metavar='N',
                        help='Fit and publish CPU 3DGS after every N arrivals (1–30) and at the final view.')
    parser.add_argument('--holdout', action='store_true',
                        help='Exclude the middle view from each fit and report its rendering error separately.')
    args = parser.parse_args()
    if args.holdout and (not args.map_every or args.map_every < 2 or args.steps < 2):
        parser.error('--holdout needs both --map-every and --steps to be at least 2.')
    try:
        client = FlightClient(args.url)
        name, choose = load_policy(args.policy) if args.policy else ('Depth clearance', choose_viewpoints)
        state = client.await_state(lambda _: True)
        client.attach(state, name)
        stop = Event()
        heartbeat = Thread(target=client.keep_alive, args=(stop,), daemon=True)
        heartbeat.start()
        try:
            fly(client, args.steps, choose, state['runId'], args.map_every, args.holdout)
            if args.replay or args.metrics:
                replay = client.request('replay')
                if replay.get('runId') != state['runId']:
                    raise RuntimeError('The flight changed before export. No files were written.')
            if args.replay:
                args.replay.write_text(json.dumps(replay, indent=2), encoding='utf-8')
                print(f'Replay written to {args.replay}')
            if args.metrics:
                export_metrics(args.metrics, replay)
                print(f'Metrics written to {args.metrics}')
        finally:
            stop.set()
            client.release()
    except (ValueError, OSError, RuntimeError) as error:
        parser.exit(1, f'{error}\n')


if __name__ == '__main__':
    main()
