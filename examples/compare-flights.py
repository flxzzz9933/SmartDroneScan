"""Compare exported SmartDroneScan replays at a shared observation budget."""

import argparse
import json
import math
from pathlib import Path


def require(condition, message):
    if not condition:
        raise ValueError(message)


def number(value):
    require(type(value) in (int, float) and math.isfinite(value), 'expected a finite number')
    return value


def position(pose):
    for key in ('bodyYaw', 'cameraYaw', 'cameraPitch'):
        number(pose[key])
    return [number(pose['position'][axis]) for axis in 'xyz']


def read_flight(path):
    data = json.loads(path.read_text(encoding='utf-8-sig'))
    require(data['schema'] == 'smartdronescan-flight-replay-v1', 'unsupported replay format')
    scene = data['scene']['fingerprint']
    require(isinstance(scene, str) and scene.strip(), 'missing scene fingerprint')
    rows, segments = data['metrics'], data['segments']
    require(isinstance(rows, list) and isinstance(segments, list) and len(rows) == len(segments) + 1,
            'expected the initial observation and one metrics row per completed segment')
    pose = data['initialPose']
    point = position(pose)
    size = number(rows[0]['voxelSizeM'])
    require(size > 0, 'invalid voxel size')
    time = distance = seen = 0
    for i, row in enumerate(rows):
        if i:
            segment = segments[i - 1]
            end = number(segment['end'])
            require(segment['from'] == pose and number(segment['start']) == time and end > time,
                    f'discontinuous segment {i}')
            pose, time = segment['to'], end
            target = position(pose)
            distance += math.dist(point, target)
            point = target
        require(all(type(row[k]) is int for k in ('observationId', 'depthHits', 'newVoxels', 'observedVoxels'))
                and row['observationId'] == i and 0 <= row['newVoxels'] <= row['depthHits'] <= 144,
                f'invalid observation {i}')
        seen += row['newVoxels']
        require(row['observedVoxels'] == seen and number(row['voxelSizeM']) == size
                and number(row['timeSeconds']) == time
                and math.isclose(number(row['distanceM']), distance, abs_tol=1e-8),
                f'inconsistent metrics at observation {i}')
    require(number(data['recordedThroughSeconds']) == time, 'incomplete flight')
    return (scene, data['initialPose'], size, rows[0]), rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('replays', type=Path, nargs='+', help='Two or more replay JSON files.')
    parser.add_argument('--steps', type=int, help='Completed steps to compare (default: shortest flight).')
    args = parser.parse_args()
    if len(args.replays) < 2:
        parser.error('provide at least two replay files')
    flights = []
    for path in args.replays:
        try:
            settings, rows = read_flight(path)
        except (OSError, ValueError, KeyError, TypeError, OverflowError) as error:
            parser.error(f'{path}: invalid or incomplete replay ({error})')
        if flights:
            for label, first, current in zip(('scene fingerprint', 'initial pose', 'voxel size', 'initial observation'),
                                             reference, settings):
                if first != current:
                    parser.error(f'{path}: different {label} from {args.replays[0]}')
        else:
            reference = settings
        flights.append(rows)

    limit = min(len(rows) - 1 for rows in flights)
    steps = limit if args.steps is None else args.steps
    if not 1 <= steps <= limit:
        parser.error(f'need at least one shared step and at most {limit} steps')
    print(f'At step {steps} | Added voxels exclude the launch view. Images include it.')
    print('Replay\tImages\tAdded voxels\tTravel (m)\tSimulated time (s)')
    for path, rows in zip(args.replays, flights):
        row = rows[steps]
        gain = row['observedVoxels'] - rows[0]['observedVoxels']
        print(f"{path}\t{steps + 1}\t{gain}\t{row['distanceM']:.3f}\t{row['timeSeconds']:.3f}")
    distances = [rows[steps]['distanceM'] for rows in flights]
    print(f'Travel distance range: {min(distances):.3f} to {max(distances):.3f} m. '
          'Equal steps can involve different distances. Voxel gain does not measure ground-truth coverage.')


if __name__ == '__main__':
    main()
