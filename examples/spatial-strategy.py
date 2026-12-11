"""Send local viewpoint decisions to an open Spatial flight tab with Python's standard library."""

import argparse
import json
import math
from pathlib import Path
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

    def request(self, endpoint, payload=None):
        body = None if payload is None else json.dumps(payload).encode('utf-8')
        request = Request(self.base + endpoint, data=body, headers={'Content-Type': 'application/json'})
        try:
            with urlopen(request, timeout=5) as response:
                return json.load(response)
        except HTTPError as error:
            message = json.load(error).get('error')
            raise RuntimeError(f'HTTP {error.code} — {message}') from None

    def await_state(self, predicate, run_id=None):
        deadline = time.monotonic() + 20
        while time.monotonic() < deadline:
            state = self.request('state')
            if not state['connected']:
                raise RuntimeError('The Spatial flight tab has disconnected.')
            if run_id is not None and state['runId'] != run_id:
                raise RuntimeError('The Spatial flight run changed. Start the strategy again on the selected scene.')
            if predicate(state):
                return state
            time.sleep(.15)
        raise RuntimeError('The flight did not update within 20 seconds. Keep its workbench tab visible.')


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
    yield {**base, 'position': pose['position'], 'cameraYaw': wrap(pose['cameraYaw'] + .60)}


def fly(client, steps):
    run_id = None
    for index in range(steps):
        state = client.await_state(lambda item: item['readyForCommand'], run_id)
        run_id = state['runId']
        for command in choose_viewpoints(state, index):
            queued = client.request('commands', command)
            command_id = queued['commandId']

            def finished(item):
                result = item.get('lastCommand') or {}
                return result.get('commandId') == command_id and result['status'] in {'arrived', 'rejected'}

            result = client.await_state(finished, run_id)
            if result['lastCommand']['status'] == 'arrived':
                pose = result['pose']['position']
                print(f"{index + 1:02d}  t={result['timeSeconds']:.2f}s  XYZ={pose['x']:.2f}, {pose['y']:.2f}, {pose['z']:.2f} m")
                break
            print(f"    Rejected: {result['lastCommand']['reason']}")
        else:
            raise RuntimeError('No suggested viewpoint passed the simulator checks.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--url', default='http://127.0.0.1:8000', help='Local workbench URL.')
    parser.add_argument('--steps', type=int, default=6, choices=range(1, 31), metavar='1–30')
    parser.add_argument('--replay', type=Path, help='Optional path for a completed flight replay JSON.')
    args = parser.parse_args()
    try:
        client = FlightClient(args.url)
        fly(client, args.steps)
        if args.replay:
            args.replay.write_text(json.dumps(client.request('replay'), indent=2), encoding='utf-8')
            print(f'Replay written to {args.replay}')
    except (ValueError, OSError, RuntimeError) as error:
        parser.exit(1, f'{error}\n')


if __name__ == '__main__':
    main()
