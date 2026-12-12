from contextlib import redirect_stdout
from io import StringIO
from pathlib import Path
from runpy import run_path
import unittest


class PolicyCliTests(unittest.TestCase):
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
