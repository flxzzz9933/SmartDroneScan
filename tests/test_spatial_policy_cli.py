from contextlib import redirect_stdout
import csv
from tempfile import TemporaryDirectory
from io import StringIO
from pathlib import Path
from runpy import run_path
import unittest


class PolicyCliTests(unittest.TestCase):
    def test_look_around_plugin_uses_feedback_and_can_fly_without_a_gimbal(self):
        examples = Path(__file__).resolve().parents[1] / 'examples'
        load = run_path(str(examples / 'spatial-strategy.py'))['load_policy']
        _, choose = load(examples / 'look-around.py')
        origin = {'x': 0, 'y': 1, 'z': 0}
        state = {
            'pose': {'position': origin, 'bodyYaw': 0},
            'camera': {'forward': {'x': 1, 'z': 0},
                       'depth': {'width': 3, 'height': 3, 'values': [2.] * 9}},
            'metrics': {'newVoxels': 100},
            'gimbalEnabled': True,
        }
        move, fallback = choose(state, 0)
        self.assertGreater(move['position']['x'], 0)
        self.assertLess(move['cameraPitch'], 0)
        self.assertEqual(fallback['position'], origin)
        state['metrics']['newVoxels'] = 0
        state['camera']['depth']['values'][4] = None
        state['gimbalEnabled'] = False
        scan = next(choose(state, 1))
        self.assertEqual(scan['position']['x'], 0)
        self.assertGreater(scan['bodyYaw'], move['bodyYaw'])
        self.assertNotIn('cameraYaw', scan)
        self.assertNotIn('cameraPitch', scan)

    def test_mapper_subsamples_both_ends_and_never_mutates_planning_depth(self):
        script = run_path(str(Path(__file__).resolve().parents[1] / 'examples' / 'spatial-strategy.py'))
        camera = {k: {} for k in ('position', 'forward', 'right', 'up', 'intrinsics', 'rgbDataUrl')}
        camera.update(depth={'width': 16}, mappingDepth={'width': 96})
        frames = [script['mapping_frame']({'camera': camera, 'observationId': i}) for i in range(26)]
        requests = []

        class Client:
            lease = {'runId': 'run'}

            def request(self, endpoint, data):
                requests.append((endpoint, data))
                return {'report': dict(gaussians=20, seconds=.2, initialLoss=.1, finalLoss=.01)}

        with redirect_stdout(StringIO()):
            script['publish_map'](Client(), frames)
        self.assertEqual(camera['depth']['width'], 16)
        name, payload = requests[0]
        self.assertEqual((name, payload['publish']), ('fit-gaussians', Client.lease))
        chosen = payload['frames']
        self.assertEqual((len(chosen), chosen[0]['observationId'], chosen[-1]['observationId']), (13, 0, 25))
        self.assertEqual(chosen[0]['camera']['depth']['width'], 96)
        self.assertNotIn('mappingDepth', chosen[0]['camera'])

    def test_policy_can_return_a_pose_without_transport_fields(self):
        example = Path(__file__).resolve().parents[1] / 'examples' / 'spatial-strategy.py'
        fly = run_path(str(example))['fly']
        pause = {
            'runId': 'active-run', 'observationId': 4, 'readyForCommand': True,
            'pose': {'position': {'x': 0, 'y': 1, 'z': 0}},
        }
        pose = {'position': {'x': .2, 'y': 1.1, 'z': -.2}, 'bodyYaw': 0, 'cameraYaw': .3, 'cameraPitch': -.1}

        class Client:
            lease = {'runId': 'active-run', 'strategyId': 'attached-strategy', 'strategyToken': 'credential'}

            def __init__(self):
                self.sent = []
                self.states = iter([
                    pause,
                    {**pause, 'observationId': 5, 'timeSeconds': .3, 'pose': pose,
                     'lastCommand': {'commandId': 'accepted-command', 'status': 'arrived'}},
                ])

            def await_state(self, predicate, run_id):
                state = next(self.states)
                assert run_id == state['runId'] and predicate(state)
                return state

            def request(self, endpoint, body):
                self.sent.append((endpoint, body))
                return {'commandId': 'accepted-command'}

        client = Client()
        with redirect_stdout(StringIO()):
            fly(client, 1, lambda state, turn: [pose], 'active-run')
        self.assertEqual(client.sent, [
            ('commands', {**pose, **client.lease, 'runId': 'active-run', 'observationId': 4}),
        ])

    def test_body_only_policy_uses_depth_and_changes_direction_after_low_gain(self):
        examples = Path(__file__).resolve().parents[1] / 'examples'
        load = run_path(str(examples / 'spatial-strategy.py'))['load_policy']
        name, choose = load(examples / 'body-only.py')
        self.assertIn('body only', name)
        origin = {'x': 0, 'y': 1, 'z': 0}
        depth = {'width': 3, 'height': 3, 'cx': 1, 'fx': 1, 'values': [1.] * 9}
        state = {
            'camera': {'depth': depth, 'forward': {'x': 1, 'z': 0}, 'right': {'x': 0, 'z': 1}},
            'pose': {'position': origin, 'bodyYaw': 0}, 'scene': {'bodyRadius': .1},
            'metrics': {'newVoxels': 20, 'depthHits': 50},
        }
        move, scan = choose(state, 0)
        self.assertEqual(move, {'position': {**origin, 'x': .48}, 'bodyYaw': 0})
        self.assertEqual(set(scan), {'position', 'bodyYaw'})
        self.assertEqual(scan['position'], origin)
        self.assertGreater(scan['bodyYaw'], 0)
        state['metrics']['newVoxels'] = 0
        self.assertEqual(list(choose(state, 1)), [scan, move])
        depth['values'] = [None] * 9
        self.assertEqual(list(choose(state, 2)), [scan])

    def test_metrics_csv_includes_initial_and_subsequent_observations(self):
        example = Path(__file__).resolve().parents[1] / 'examples' / 'spatial-strategy.py'
        export = run_path(str(example))['export_metrics']
        with TemporaryDirectory() as directory:
            path = Path(directory) / 'metrics.csv'
            with self.assertRaisesRegex(ValueError, 'did not record metrics'):
                export(path, {})
            self.assertFalse(path.exists())
            export(path, {'metrics': [{'observationId': 0, 'newVoxels': 12}, {'observationId': 1, 'newVoxels': 3}]})
            with path.open(encoding='utf-8', newline='') as file:
                self.assertEqual(list(csv.reader(file)), [['observationId', 'newVoxels'], ['0', '12'], ['1', '3']])
