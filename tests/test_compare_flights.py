from contextlib import redirect_stderr, redirect_stdout
from io import StringIO
import json
from pathlib import Path
from runpy import run_path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch


SCRIPT = Path(__file__).resolve().parents[1] / 'examples' / 'compare-flights.py'


def replay(steps=2, stride=1, gain=3, voxel_size=.15, origin=0, yaw=0):
    poses = [
        dict(position=dict(x=origin + i * stride, y=1, z=0), bodyYaw=0,
             cameraYaw=yaw, cameraPitch=0)
        for i in range(steps + 1)
    ]
    return {
        'schema': 'smartdronescan-flight-replay-v1',
        'scene': {'fingerprint': 'test-scene'},
        'initialPose': poses[0],
        'recordedThroughSeconds': steps,
        'segments': [
            {'from': poses[i], 'to': poses[i + 1], 'start': i, 'end': i + 1}
            for i in range(steps)
        ],
        'metrics': [
            dict(observationId=i, timeSeconds=i, distanceM=i * stride, depthHits=12,
                 newVoxels=gain if i else 10, observedVoxels=10 + i * gain,
                 voxelSizeM=voxel_size)
            for i in range(steps + 1)
        ],
    }


class CompareFlightsTests(unittest.TestCase):
    def compare(self, *flights, steps=None, error=None):
        with TemporaryDirectory() as directory:
            args = [str(SCRIPT)]
            for i, flight in enumerate(flights):
                path = Path(directory) / f'flight{i}.json'
                path.write_text(json.dumps(flight), encoding='utf-8')
                args.append(str(path))
            if steps is not None:
                args.extend(['--steps', str(steps)])
            out, err = StringIO(), StringIO()
            with patch('sys.argv', args), redirect_stdout(out), redirect_stderr(err):
                if error is None:
                    run_path(str(SCRIPT), run_name='__main__')
                    return out.getvalue()
                with self.assertRaises(SystemExit) as exit_status:
                    run_path(str(SCRIPT), run_name='__main__')
                self.assertEqual(exit_status.exception.code, 2)
                self.assertIn(error, err.getvalue())
                self.assertEqual(out.getvalue(), '')

    def test_shortest_flight_sets_budget_and_launch_gain_is_excluded(self):
        output = self.compare(replay(3, stride=.5, gain=4), replay())
        self.assertIn('At step 2', output)
        self.assertIn('flight0.json\t3\t8\t1.000\t2.000', output)
        self.assertIn('flight1.json\t3\t6\t2.000\t2.000', output)

    def test_earlier_shared_step_includes_stationary_observations(self):
        output = self.compare(replay(stride=0), replay(), steps=1)
        self.assertIn('flight0.json\t2\t3\t0.000\t1.000', output)
        self.assertIn('flight1.json\t2\t3\t1.000\t1.000', output)

    def test_requires_two_flights_and_a_positive_shared_budget(self):
        self.compare(replay(), error='at least two')
        self.compare(replay(), replay(0), error='shared step')
        for steps in (-1, 0, 3):
            with self.subTest(steps=steps):
                self.compare(replay(3), replay(), steps=steps, error='shared step')

    def test_requires_matching_scene_pose_resolution_and_launch_view(self):
        other_scene = replay()
        other_scene['scene']['fingerprint'] = 'different'
        other_view = replay()
        other_view['metrics'][0]['depthHits'] = 11
        for flight, label in [
            (other_scene, 'scene fingerprint'),
            (replay(origin=1), 'initial pose'),
            (replay(yaw=.5), 'initial pose'),
            (replay(voxel_size=.2), 'voxel size'),
            (other_view, 'initial observation'),
        ]:
            with self.subTest(label=label):
                self.compare(replay(), flight, error='different ' + label)

    def test_rejects_incomplete_or_discontinuous_flights_even_after_budget(self):
        missing = replay()
        missing['metrics'].pop()
        self.compare(replay(), missing, error='one metrics row')
        partial = replay()
        partial['recordedThroughSeconds'] = 2.5
        self.compare(replay(), partial, error='incomplete flight')
        broken = replay()
        broken['segments'][1]['from'] = broken['initialPose']
        self.compare(replay(), broken, steps=1, error='discontinuous segment')

    def test_rejects_inconsistent_or_invalid_measurements(self):
        for field, value in [
            ('observationId', 0), ('distanceM', .1), ('timeSeconds', 2),
            ('voxelSizeM', .2), ('observedVoxels', 99), ('depthHits', 145),
            ('newVoxels', 13), ('distanceM', float('nan')), ('observationId', True),
        ]:
            with self.subTest(field=field, value=value):
                bad = replay()
                bad['metrics'][1][field] = value
                self.compare(replay(), bad, error='invalid or incomplete replay')


if __name__ == '__main__':
    unittest.main()
