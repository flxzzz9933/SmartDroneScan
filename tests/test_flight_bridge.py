import http.client
import json
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import struct
from tempfile import TemporaryDirectory
from threading import Barrier, Thread
import unittest
from unittest.mock import patch

from flight_bridge import FlightBridge, FlightError, GAUSSIAN_PROPERTIES, SCHEMA
from serve_workbench import SceneCatalog, WorkbenchServer


def sync_payload(run='flight-1', owner='browser-1', claim=True, observation=0, busy=False, last_command=None):
    return {
        'owner': owner, 'runId': run, 'claim': claim,
        'state': {'schema': SCHEMA, 'runId': run, 'observationId': observation, 'busy': busy, 'lastCommand': last_command},
        'replay': {'schema': 'smartdronescan-flight-replay-v1', 'runId': run, 'segments': []},
    }


def command(observation=0):
    return {'runId': 'flight-1', 'observationId': observation, 'position': {'x': .2, 'y': 1.3, 'z': -.5},
            'bodyYaw': .1, 'cameraYaw': -.4, 'cameraPitch': .15}


class FlightBridgeTests(unittest.TestCase):
    def test_optional_gimbal_axes_and_feedback_are_scoped_to_current_observation(self):
        for enabled, angles, expected in (
                (True, {}, (.31, -.27)), (True, {'cameraPitch': .45}, (.31, .45)),
                (True, {'cameraYaw': 0}, (0, -.27)), (False, {}, (0, 0)),
                (False, {'cameraYaw': .21, 'cameraPitch': -.36}, (0, 0))):
            with self.subTest(enabled=enabled, angles=angles):
                bridge = FlightBridge()
                sync = sync_payload()
                metrics = {'observationId': 0, 'newVoxels': 7, 'observedVoxels': 7}
                sync['state'].update(gimbalEnabled=enabled, pose={'cameraYaw': .31, 'cameraPitch': -.27},
                                     metrics=metrics)
                sync['replay']['metrics'] = [metrics]
                bridge.post('sync', sync)
                self.assertEqual(bridge.get('state')['metrics'], bridge.get('replay')['metrics'][-1])
                body = {k: v for k, v in command().items() if k not in ('cameraYaw', 'cameraPitch')}
                with self.assertRaises(FlightError):
                    bridge.post('commands', {**body, 'cameraPitch': None})
                with self.assertRaises(FlightError):
                    bridge.post('commands', {**body, 'observationId': -1})
                bridge.post('commands', {**body, **angles})
                _, reply = bridge.post('sync', {'owner': 'browser-1', 'runId': 'flight-1'})
                sent = reply['command']
                self.assertEqual((sent['cameraYaw'], sent['cameraPitch']), expected)
                self.assertEqual(sent['bodyYaw'], body['bodyYaw'])

    def test_simultaneous_model_decisions_only_queue_one(self):
        bridge = FlightBridge()
        bridge.post('sync', sync_payload())
        barrier = Barrier(2)

        def submit_once(_):
            barrier.wait(timeout=2)
            try:
                return bridge.post('commands', command())[0]
            except FlightError as error:
                return error.status

        with ThreadPoolExecutor(max_workers=2) as pool:
            self.assertEqual(sorted(pool.map(submit_once, range(2))), [202, 409])

    def test_queue_waits_for_ack_and_serializes_decisions(self):
        bridge = FlightBridge()
        bridge.post('sync', sync_payload())
        status, queued = bridge.post('commands', command())
        self.assertEqual(status, 202)
        self.assertFalse(bridge.get('state')['readyForCommand'])
        with self.assertRaises(FlightError) as busy:
            bridge.post('commands', command())
        self.assertEqual(busy.exception.status, 409)
        polling = {'owner': 'browser-1', 'runId': 'flight-1'}
        _, result = bridge.post('sync', polling)
        _, retried = bridge.post('sync', polling)
        self.assertEqual(result, retried)
        self.assertEqual(result['command']['commandId'], queued['commandId'])
        accepted = {**queued, 'status': 'accepted'}
        _, result = bridge.post('sync', sync_payload(claim=False, busy=True, last_command=accepted))
        self.assertIsNone(result['command'])
        self.assertEqual(bridge.get('state')['lastCommand']['status'], 'accepted')
        self.assertFalse(bridge.get('state')['readyForCommand'])
        arrived = {**queued, 'status': 'arrived'}
        bridge.post('sync', sync_payload(claim=False, observation=1, last_command=arrived))
        self.assertTrue(bridge.get('state')['readyForCommand'])
        self.assertEqual(bridge.get('state')['observationId'], 1)
        with self.assertRaises(FlightError) as stale:
            bridge.post('commands', command())
        self.assertEqual(stale.exception.status, 409)

    def test_two_tabs_expiry_and_old_detach(self):
        bridge = FlightBridge()
        with patch('flight_bridge.monotonic', return_value=100):
            bridge.post('sync', sync_payload())
            with self.assertRaises(FlightError) as leased:
                bridge.post('sync', sync_payload(run='flight-2', owner='browser-2'))
            self.assertEqual(leased.exception.status, 409)
        with patch('flight_bridge.monotonic', return_value=113):
            self.assertFalse(bridge.get('state')['connected'])
            bridge.post('sync', sync_payload(run='flight-2', owner='browser-2'))
            bridge.post('detach', {'runId': 'flight-1', 'owner': 'browser-2'})
            self.assertTrue(bridge.get('state')['connected'])
            self.assertEqual(bridge.get('replay')['runId'], 'flight-2')
            bridge.post('detach', {'runId': 'flight-2', 'owner': 'browser-2'})
            self.assertFalse(bridge.get('state')['connected'])

    def test_explicit_modes_bind_one_named_strategy_and_clear_stale_commands(self):
        bridge = FlightBridge()
        attach = {'runId': 'flight-1', 'name': 'Depth clearance'}
        bridge.post('sync', {**sync_payload(), 'controlMode': 'manual'})
        self.assertFalse(bridge.get('state')['readyForCommand'])
        for endpoint, payload in [('commands', command()), ('strategy/attach', attach)]:
            with self.assertRaises(FlightError) as manual:
                bridge.post(endpoint, payload)
            self.assertEqual(manual.exception.status, 409)

        bridge.post('sync', {**sync_payload(), 'controlMode': 'external'})
        self.assertEqual(bridge.get('state')['strategy']['status'], 'waiting')
        _, first = bridge.post('strategy/attach', attach)
        lease = {'runId': 'flight-1', 'strategyId': first['id'], 'strategyToken': first['strategyToken']}
        self.assertEqual(bridge.get('state')['strategy']['name'], 'Depth clearance')
        self.assertNotIn('strategyToken', str(bridge.get('state')))
        for endpoint, payload in [('commands', command()), ('strategy/attach', attach)]:
            with self.assertRaises(FlightError) as second_process:
                bridge.post(endpoint, payload)
            self.assertEqual(second_process.exception.status, 409)

        bridge.post('commands', {**command(), **lease})
        _, result = bridge.post('sync', {'owner': 'browser-1', 'runId': 'flight-1'})
        self.assertNotIn('strategyToken', result['command'])
        bridge.post('strategy/release', lease)
        self.assertEqual(bridge.get('state')['lastCommand']['status'], 'rejected')
        _, second = bridge.post('strategy/attach', {**attach, 'name': 'Panoramic survey'})
        self.assertNotEqual(first['id'], second['id'])
        with self.assertRaises(FlightError):
            bridge.post('commands', {**command(), **lease})

    def test_strategy_heartbeat_expiry_discards_an_undelivered_command(self):
        bridge = FlightBridge()
        with patch('flight_bridge.monotonic', return_value=100):
            bridge.post('sync', {**sync_payload(), 'controlMode': 'external'})
            _, strategy = bridge.post('strategy/attach', {'runId': 'flight-1', 'name': 'Test policy'})
            bridge.post('commands', {**command(), 'strategyId': strategy['id'], 'strategyToken': strategy['strategyToken']})
        with patch('flight_bridge.monotonic', return_value=113):
            _, result = bridge.post('sync', {'owner': 'browser-1', 'runId': 'flight-1'})
            self.assertIsNone(result['command'])
            self.assertEqual(result['strategy']['status'], 'disconnected')
            self.assertEqual(bridge.get('state')['lastCommand']['status'], 'rejected')

    def test_reconstruction_snapshots_bind_to_observed_time_and_live_scene(self):
        with TemporaryDirectory() as folder:
            root = Path(folder).resolve()
            export = root / 'view-4.ply'
            properties = sorted(GAUSSIAN_PROPERTIES)
            header = [b'ply', b'format binary_little_endian 1.0', b'element vertex 1',
                      *(b'property float ' + field for field in properties), b'end_header', b'']
            export.write_bytes(b'\n'.join(header) + struct.pack('<14f', *(float(field == b'rot_0') for field in properties)))
            bridge = FlightBridge(root)
            active = sync_payload(observation=4)
            active['state'].update(scene={'fingerprint': 'scene-xy'}, timeSeconds=2.5)
            bridge.post('sync', active)
            payload = {'runId': 'flight-1', 'sceneFingerprint': 'scene-xy', 'observationId': 4, 'file': export.name}
            for mismatch in ({'runId': 'old'}, {'sceneFingerprint': 'different'}, {'observationId': 9},
                             {'file': '../outside.ply'}, {'file': str(export)}):
                with self.assertRaises(FlightError):
                    bridge.post('reconstructions', {**payload, **mismatch})
            status, meta = bridge.post('reconstructions', payload)
            self.assertEqual(status, 201)
            self.assertEqual(meta['timeSeconds'], 2.5)
            self.assertEqual(meta['upAxis'], 'Y')
            self.assertNotIn(export.name, str(meta))
            path = f"reconstructions/{meta['id']}.ply"
            self.assertEqual(bridge.reconstruction_path(path), export)
            self.assertEqual(bridge.get('state')['reconstructions'], [meta])
            bridge.post('detach', {'runId': 'flight-1', 'owner': 'browser-1'})
            _, restored = bridge.post('sync', active)
            self.assertEqual(restored['reconstructions'], [meta])
            with self.assertRaises(FlightError):
                bridge.post('reconstructions', payload)
            export.write_bytes(b'ply\nchanged\n')
            with self.assertRaises(FlightError):
                bridge.reconstruction_path(path)
            bridge.post('sync', sync_payload(run='flight-2'))
            self.assertEqual(bridge.get('state')['reconstructions'], [])


class FlightHttpTests(unittest.TestCase):
    def setUp(self):
        server = WorkbenchServer(0, SceneCatalog())
        thread = Thread(target=server.serve_forever, daemon=True)
        thread.start()
        self.addCleanup(server.server_close)
        self.addCleanup(thread.join)
        self.addCleanup(server.shutdown)
        self.port = server.server_port
        self.server = server

    def request(self, method, endpoint, payload=None, headers=None):
        headers = {'Content-Type': 'application/json', **(headers or {})}
        body = None if payload is None else json.dumps(payload)
        connection = http.client.HTTPConnection('127.0.0.1', self.port, timeout=4)
        try:
            connection.request(method, f'/api/flight/v1/{endpoint}', body=body, headers=headers)
            response = connection.getresponse()
            data = response.read()
            return response.status, json.loads(data) if response.getheader('Content-Type').startswith('application/json') else data
        finally:
            connection.close()

    def test_fit_is_optional_and_does_not_need_a_live_connection(self):
        frames = [{'observationId': 0}, {'observationId': 2}]
        with patch('serve_workbench.fit_frames', return_value=(b'ply', {'gaussians': 42})):
            status, result = self.request('POST', 'fit-gaussians', {'frames': frames})
            self.assertEqual((status, result['plyBase64']), (200, 'cGx5'))
            self.assertEqual(result['report']['observationIds'], [0, 2])
            self.assertEqual(self.request('GET', 'state')[0], 404)
            with self.server.fit_lock:
                self.assertEqual(self.request('POST', 'fit-gaussians', {'frames': frames})[0], 409)
            for bad in ([], frames[::-1], frames * 2, [None], [{'observationId': True}]):
                self.assertEqual(self.request('POST', 'fit-gaussians', {'frames': bad})[0], 400)
            self.assertEqual(self.request('POST', 'fit-gaussians', {'frames': frames},
                                          {'Origin': 'http://unrelated.example'})[0], 403)

    def test_holdout_pixel_data_is_excluded_from_training(self):
        frames = [{'observationId': i} for i in (0, 2, 4)]
        with patch('serve_workbench.fit_frames', return_value=(b'ply', {})) as fitter:
            status, result = self.request('POST', 'fit-gaussians', {'frames': frames, 'holdoutId': 2})
            self.assertEqual(status, 200)
            self.assertEqual(result['report']['observationIds'], [0, 4])
            fitter.assert_called_once_with([frames[0], frames[2]], frames[1])
            for invalid in (0, 4, 3, False):
                self.assertEqual(self.request('POST', 'fit-gaussians', {'frames': frames, 'holdoutId': invalid})[0], 400)

    def test_mapper_rechecks_lease_and_only_returns_fits_for_the_current_flight(self):
        def connect(run):
            body = sync_payload(run=run)
            body.update(controlMode='external')
            body['state'].update(scene={'fingerprint': 'lab'}, timeSeconds=0)
            self.assertEqual(self.request('POST', 'sync', body)[0], 200)
            _, lease = self.request('POST', 'strategy/attach', {'runId': run, 'name': 'Example'})
            return dict(runId=run, strategyId=lease['id'], strategyToken=lease['strategyToken'])

        lease = connect('first')
        body = {'frames': [{'observationId': 0}], 'publish': lease}
        with patch('serve_workbench.fit_frames', return_value=(b'ply example', {'gaussians': 3})):
            self.assertEqual(self.request('POST', 'fit-gaussians', {**body, 'publish': {}})[0], 409)
            status, result = self.request('POST', 'fit-gaussians', body)
            self.assertEqual(status, 200)
            self.assertEqual(result['snapshot']['timeSeconds'], 0)
            self.assertEqual(self.request('GET', 'state')[1]['reconstructions'], [result['snapshot']])
            endpoint = result['snapshot']['url'].split('/v1/')[1]
            self.assertEqual(self.request('GET', endpoint), (200, b'ply example'))
            self.assertEqual(self.request('POST', 'fit-gaussians', body)[0], 409)
            body['publish'] = connect('second')
            self.assertEqual(self.request('GET', endpoint)[0], 404)

        def reset_during_fit(frames, holdout):
            connect('third')
            return b'late map', {}

        with patch('serve_workbench.fit_frames', side_effect=reset_during_fit):
            self.assertEqual(self.request('POST', 'fit-gaussians', body)[0], 409)
            self.assertEqual(self.request('GET', 'state')[1]['reconstructions'], [])

    def test_http_contract_and_origin_guards(self):
        self.assertEqual(self.request('GET', 'state')[0], 404)
        self.assertEqual(self.request('POST', 'sync', sync_payload())[0], 200)
        self.assertEqual(self.request('GET', 'state')[1]['schema'], SCHEMA)
        self.assertEqual(self.request('GET', 'state', headers={'Host': 'different.example'})[0], 403)
        self.assertEqual(self.request('GET', 'state', headers={'Sec-Fetch-Site': 'cross-site'})[0], 403)
        self.assertEqual(self.request('POST', 'commands', command(), {'Origin': 'http://unrelated.example'})[0], 403)
        self.assertEqual(self.request('POST', 'commands', command(), {'Content-Type': 'text/plain'})[0], 415)
        self.assertEqual(self.request('POST', 'commands', {**command(), 'bodyYaw': 8})[0], 400)
        self.assertEqual(self.request('POST', 'commands', {**command(), 'position': {'x': 1, 'y': 2, 'z': True}})[0], 400)
        self.assertEqual(self.request('POST', 'commands', command())[0], 202)
        self.assertEqual(self.request('GET', 'replay')[1]['segments'], [])
