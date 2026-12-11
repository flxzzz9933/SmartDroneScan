import http.client
import json
from concurrent.futures import ThreadPoolExecutor
from threading import Barrier, Thread
import unittest
from unittest.mock import patch

from flight_bridge import FlightBridge, FlightError, SCHEMA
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


class FlightHttpTests(unittest.TestCase):
    def setUp(self):
        server = WorkbenchServer(0, SceneCatalog())
        thread = Thread(target=server.serve_forever, daemon=True)
        thread.start()
        self.addCleanup(server.server_close)
        self.addCleanup(thread.join)
        self.addCleanup(server.shutdown)
        self.port = server.server_port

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
