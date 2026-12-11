"""In-memory loopback transport for one browser flight session."""

from http import HTTPStatus
import math
from threading import Lock
from time import monotonic
from uuid import uuid4


PREFIX = '/api/flight/v1/'
SCHEMA = 'smartdronescan-flight-v1'
MAX_BODY = 1024 * 1024
SESSION_TIMEOUT = 12


class FlightError(ValueError):
    def __init__(self, status, message):
        super().__init__(message)
        self.status = status


def require(predicate, message, status=HTTPStatus.BAD_REQUEST):
    if not predicate:
        raise FlightError(status, message)


def identifier(value):
    return isinstance(value, str) and 0 < len(value) <= 80 and all(c.isascii() and (c.isalnum() or c == '-') for c in value)


def finite(value):
    return type(value) in (int, float) and abs(value) <= 1e8 and math.isfinite(value)


def validate_command(data):
    fields = {'runId', 'observationId', 'position', 'bodyYaw', 'cameraYaw', 'cameraPitch'}
    require(data.keys() == fields, 'Provide runId, observationId, position, bodyYaw, cameraYaw, and cameraPitch.')
    position = data['position']
    require(isinstance(position, dict) and position.keys() == {'x', 'y', 'z'} and all(map(finite, position.values())),
            'Position must contain finite x, y, z coordinates.')
    angles = [data['bodyYaw'], data['cameraYaw'], data['cameraPitch']]
    require(all(map(finite, angles)) and all(abs(value) <= limit for value, limit in zip(angles, (math.pi, math.pi, math.radians(80)))),
            'Yaw must be within ±π radians and camera pitch within ±80°.')


class FlightBridge:
    def __init__(self):
        self.lock = Lock()
        self.state = None
        self.replay = None
        self.owner = None
        self.pending = None
        self.last_update = 0

    def connected(self):
        return self.owner is not None and monotonic() - self.last_update <= SESSION_TIMEOUT

    def ready(self):
        return self.connected() and self.pending is None and not self.state['busy']

    def get(self, endpoint):
        with self.lock:
            if endpoint == 'state':
                require(self.state is not None, 'Open Spatial flight in the workbench first.', HTTPStatus.NOT_FOUND)
                return {
                    **self.state, 'connected': self.connected(), 'readyForCommand': self.ready(),
                    **({'lastCommand': {'commandId': self.pending['commandId'], 'status': 'queued'}} if self.pending else {}),
                }
            if endpoint == 'replay':
                require(self.replay is not None, 'No flight replay is available.', HTTPStatus.NOT_FOUND)
                return self.replay
            raise FlightError(HTTPStatus.NOT_FOUND, 'Unknown flight endpoint.')

    def post(self, endpoint, data):
        require(isinstance(data, dict), 'Expected a JSON object.')
        with self.lock:
            if endpoint == 'commands':
                validate_command(data)
                require(self.ready(), 'The workbench is busy or the flight tab is disconnected.', HTTPStatus.CONFLICT)
                require(data['runId'] == self.state['runId'] and
                        type(data['observationId']) is int and data['observationId'] == self.state['observationId'],
                        'Read the current run and observation before sending a command.', HTTPStatus.CONFLICT)
                command_id = uuid4().hex
                self.pending = {**data, 'commandId': command_id}
                return HTTPStatus.ACCEPTED, {'schema': SCHEMA, 'commandId': command_id, 'status': 'queued'}
            if endpoint == 'sync':
                return HTTPStatus.OK, self.sync(data)
            if endpoint == 'detach':
                if self.state and data.get('owner') == self.owner and data.get('runId') == self.state['runId']:
                    if self.pending:
                        self.state = {**self.state, 'lastCommand': {
                            'commandId': self.pending['commandId'], 'status': 'rejected', 'reason': 'The flight tab left the run.',
                        }}
                    self.owner = self.pending = None
                return HTTPStatus.OK, {'schema': SCHEMA}
            raise FlightError(HTTPStatus.NOT_FOUND, 'Unknown flight endpoint.')

    def sync(self, data):
        owner = data.get('owner')
        run = data.get('runId')
        require(identifier(owner) and identifier(run), 'Invalid browser flight session.')
        initial = data.get('claim') is True
        state = data.get('state')
        replay = data.get('replay')
        if initial:
            require(not self.connected() or self.owner == owner, 'Another tab controls the flight session.', HTTPStatus.CONFLICT)
            require(isinstance(state, dict) and isinstance(replay, dict), 'The browser needs an initial observation and replay.')
        else:
            require(self.owner == owner and self.state is not None and self.state['runId'] == run,
                    'The browser flight session has changed.', HTTPStatus.CONFLICT)
        if state is not None:
            require(isinstance(state, dict) and state.get('schema') == SCHEMA and state.get('runId') == run and
                    type(state.get('observationId')) is int and state['observationId'] >= 0 and type(state.get('busy')) is bool and
                    (state.get('lastCommand') is None or isinstance(state['lastCommand'], dict)), 'Invalid browser flight state.')
        if replay is not None:
            require(isinstance(replay, dict) and replay.get('schema') == 'smartdronescan-flight-replay-v1' and
                    replay.get('runId') == run, 'Invalid browser flight replay.')
        if initial and (self.owner != owner or not self.state or self.state['runId'] != run):
            self.owner = owner
            self.pending = None
        if state is not None:
            self.state = state
        if replay is not None:
            self.replay = replay
        self.last_update = monotonic()
        # Keep a queued command until the browser acknowledges its ID. A dropped sync response can be retried.
        if self.pending and (self.state.get('lastCommand') or {}).get('commandId') == self.pending['commandId']:
            self.pending = None
        return {'schema': SCHEMA, 'command': self.pending}
