"""In-memory loopback transport for one browser flight session."""

from http import HTTPStatus
import math
from pathlib import Path
from secrets import compare_digest, token_hex
from threading import Lock
from time import monotonic
from uuid import uuid4


PREFIX = '/api/flight/v1/'
SCHEMA = 'smartdronescan-flight-v1'
MAX_BODY = 1024 * 1024
SESSION_TIMEOUT = 12
MAX_RECONSTRUCTION_BYTES = 256 * 1024 * 1024
MAX_SNAPSHOTS = 120
MAX_FITTED_BYTES = 64 * 1024 * 1024
PLY_HEADER_LIMIT = 64 * 1024
GAUSSIAN_PROPERTIES = {
    b'x', b'y', b'z', b'scale_0', b'scale_1', b'scale_2', b'rot_0', b'rot_1', b'rot_2', b'rot_3',
    b'f_dc_0', b'f_dc_1', b'f_dc_2', b'opacity',
}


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
    require(data.keys() in (fields, fields | {'strategyId', 'strategyToken'}),
            'Provide runId, observationId, position, bodyYaw, cameraYaw, and cameraPitch.')
    position = data['position']
    require(isinstance(position, dict) and position.keys() == {'x', 'y', 'z'} and all(map(finite, position.values())),
            'Position must contain finite x, y, z coordinates.')
    angles = [data['bodyYaw'], data['cameraYaw'], data['cameraPitch']]
    require(all(map(finite, angles)) and all(abs(value) <= limit for value, limit in zip(angles, (math.pi, math.pi, math.radians(80)))),
            'Yaw must be within ±π radians and camera pitch within ±80°.')


def check_gaussian_header(stream):
    prefix = stream.read(PLY_HEADER_LIMIT)
    header, marker, _ = prefix.replace(b'\r\n', b'\n').partition(b'\nend_header\n')
    lines = header.splitlines()
    require(marker and lines[:2] == [b'ply', b'format binary_little_endian 1.0'],
            'Snapshot must be a binary little-endian Gaussian PLY.')
    properties = set()
    in_vertices = False
    for line in lines[2:]:
        tokens = line.split()
        if tokens[:1] == [b'element']:
            if in_vertices:
                break
            require(len(tokens) == 3 and tokens[1] == b'vertex' and tokens[2].isdigit() and
                    len(tokens[2]) <= 7 and 0 < int(tokens[2]) <= 1_000_000, 'Snapshot must start with 1 to 1,000,000 vertices.')
            in_vertices = True
        if in_vertices and tokens[:1] == [b'property'] and len(tokens) == 3:
            properties.add(tokens[2])
    require(GAUSSIAN_PROPERTIES <= properties, 'Snapshot is missing Gaussian scale, rotation, opacity, or color properties.')


class FlightBridge:
    def __init__(self, reconstruction_root=None):
        self.lock = Lock()
        self.state = None
        self.replay = None
        self.owner = None
        self.run_owner = None
        self.pending = None
        self.last_update = 0
        self.mode = 'legacy'
        self.strategy = None
        self.strategy_token = None
        self.strategy_update = 0
        self.reconstruction_root = reconstruction_root
        self.observations = {}
        self.snapshots = {}
        self.fitted = {}

    def connected(self):
        return self.owner is not None and monotonic() - self.last_update <= SESSION_TIMEOUT

    def ready(self):
        return (self.connected() and self.pending is None and not self.state['busy'] and
                (self.mode == 'legacy' or (self.mode == 'external' and self.strategy_connected())))

    def strategy_connected(self):
        return self.strategy_token is not None and monotonic() - self.strategy_update <= SESSION_TIMEOUT

    def strategy_status(self):
        if self.mode != 'external' or not self.connected():
            return {'status': 'inactive'}
        if self.strategy is None:
            return {'status': 'waiting'}
        return {**self.strategy, 'status': 'connected' if self.strategy_connected() else 'disconnected'}

    def reject_pending(self, reason):
        if self.pending:
            self.state = {**self.state, 'lastCommand': {
                'commandId': self.pending['commandId'], 'status': 'rejected', 'reason': reason,
            }}
            self.pending = None

    def expire_strategy(self):
        if self.strategy_token is not None and not self.strategy_connected():
            self.strategy_token = None
            self.reject_pending('The external strategy heartbeat expired.')

    def context(self):
        return {
            'controlMode': self.mode, 'strategy': self.strategy_status(),
            'reconstructions': sorted((snapshot[0] for snapshot in (*self.snapshots.values(), *self.fitted.values())),
                                      key=lambda entry: (entry['timeSeconds'], entry['observationId'])),
        }

    def get(self, endpoint):
        with self.lock:
            self.expire_strategy()
            if endpoint == 'state':
                require(self.state is not None, 'Open Benchmark and click Connect your algorithm first.', HTTPStatus.NOT_FOUND)
                return {
                    **self.state, **self.context(), 'connected': self.connected(), 'readyForCommand': self.ready(),
                    **({'lastCommand': {'commandId': self.pending['commandId'], 'status': 'queued'}} if self.pending else {}),
                }
            if endpoint == 'replay':
                require(self.replay is not None, 'No flight replay is available.', HTTPStatus.NOT_FOUND)
                return self.replay
            raise FlightError(HTTPStatus.NOT_FOUND, 'Unknown flight endpoint.')

    def post(self, endpoint, data):
        require(isinstance(data, dict), 'Expected a JSON object.')
        with self.lock:
            self.expire_strategy()
            if endpoint == 'commands':
                # Resolve omitted axes at the published observation, never at replay time.
                # Still validate explicit values even with the gimbal switched off.
                observation = self.state or {}
                pose = observation.get('pose') or {}
                data = {**{axis: pose.get(axis, 0) for axis in ('cameraYaw', 'cameraPitch')}, **data}
                validate_command(data)
                if observation.get('gimbalEnabled') is False:
                    data.update(cameraYaw=0, cameraPitch=0)
                require(self.ready(), 'The workbench is busy or the flight tab is disconnected.', HTTPStatus.CONFLICT)
                require(data['runId'] == self.state['runId'] and
                        type(data['observationId']) is int and data['observationId'] == self.state['observationId'],
                        'Read the current run and observation before sending a command.', HTTPStatus.CONFLICT)
                if self.mode == 'external':
                    self.authorize_strategy(data)
                    self.strategy_update = monotonic()
                command_id = uuid4().hex
                self.pending = {**{key: value for key, value in data.items() if key not in ('strategyId', 'strategyToken')},
                                'commandId': command_id}
                return HTTPStatus.ACCEPTED, {'schema': SCHEMA, 'commandId': command_id, 'status': 'queued'}
            if endpoint.startswith('strategy/'):
                return self.update_strategy(endpoint, data)
            if endpoint == 'reconstructions':
                return HTTPStatus.CREATED, self.publish_reconstruction(data)
            if endpoint == 'sync':
                return HTTPStatus.OK, self.sync(data)
            if endpoint == 'detach':
                if self.state and data.get('owner') == self.owner and data.get('runId') == self.state['runId']:
                    self.reject_pending('The flight tab left the run.')
                    self.owner = self.strategy_token = None
                return HTTPStatus.OK, {'schema': SCHEMA}
            raise FlightError(HTTPStatus.NOT_FOUND, 'Unknown flight endpoint.')

    def authorize_strategy(self, data):
        token = data.get('strategyToken')
        require(self.strategy_connected() and data.get('strategyId') == self.strategy['id'] and
                isinstance(token, str) and token.isascii() and compare_digest(token, self.strategy_token),
                'Attach the external strategy for this run to obtain a new credential.', HTTPStatus.CONFLICT)

    def update_strategy(self, endpoint, data):
        require(endpoint in ('strategy/attach', 'strategy/heartbeat', 'strategy/release'),
                'Unknown strategy endpoint.', HTTPStatus.NOT_FOUND)
        require(self.connected() and self.mode == 'external' and data.get('runId') == self.state['runId'],
                'Enable External Algorithm in the live flight for this run.', HTTPStatus.CONFLICT)
        if endpoint == 'strategy/attach':
            name = data.get('name')
            require(isinstance(name, str) and 0 < len(name.strip()) <= 80 and name.strip().isprintable(),
                    'Provide a printable strategy name of at most 80 characters.')
            require(not self.strategy_connected(), 'An external strategy is already connected.', HTTPStatus.CONFLICT)
            self.strategy = {'id': uuid4().hex, 'name': name.strip()}
            self.strategy_token = token_hex(24)
            self.strategy_update = monotonic()
            return HTTPStatus.CREATED, {'schema': SCHEMA, **self.strategy, 'strategyToken': self.strategy_token}
        self.authorize_strategy(data)
        if endpoint == 'strategy/release':
            self.strategy_token = None
            self.reject_pending('The external strategy disconnected.')
        else:
            self.strategy_update = monotonic()
        return HTTPStatus.OK, {'schema': SCHEMA, 'strategy': self.strategy_status()}

    def publish_reconstruction(self, data):
        require(self.reconstruction_root is not None,
                'Start the workbench with --reconstruction-root to publish snapshots.', HTTPStatus.NOT_FOUND)
        require(self.connected() and data.get('runId') == self.state['runId'],
                'Publish to the current live run.', HTTPStatus.CONFLICT)
        scene = self.state.get('scene', {})
        require(isinstance(scene, dict) and isinstance(data.get('sceneFingerprint'), str) and
                data['sceneFingerprint'] == scene.get('fingerprint'),
                'The reconstruction scene fingerprint must match the live run.', HTTPStatus.CONFLICT)
        observation = data.get('observationId')
        require(type(observation) is int and observation in self.observations,
                'Choose an observation already captured by this run.', HTTPStatus.CONFLICT)
        file = data.get('file')
        label = data.get('label', 'External 3DGS')
        require(isinstance(label, str) and 0 < len(label.strip()) <= 120 and label.strip().isprintable(),
                'Snapshot label must be printable and at most 120 characters.')
        require(isinstance(file, str) and 0 < len(file) <= 500 and file.isprintable() and ':' not in file,
                'Provide the relative PLY filename.')
        relative = Path(file)
        require(relative.anchor == '' and '..' not in relative.parts and relative.suffix.lower() == '.ply',
                'Provide a relative .ply path under the reconstruction root.')
        require(len(self.snapshots) + len(self.fitted) < MAX_SNAPSHOTS, f'At most {MAX_SNAPSHOTS} snapshots are available per run.',
                HTTPStatus.CONFLICT)
        try:
            path = (self.reconstruction_root / relative).resolve(strict=True)
            require(path.is_relative_to(self.reconstruction_root) and path.is_file(), 'Snapshot is outside the reconstruction root.')
            stat = path.stat()
            require(0 < stat.st_size <= MAX_RECONSTRUCTION_BYTES, 'Snapshot must be a PLY file below 256 MiB.')
            with path.open('rb') as stream:
                check_gaussian_header(stream)
        except (OSError, RuntimeError) as error:
            raise FlightError(HTTPStatus.BAD_REQUEST, 'Snapshot file could not be opened.') from error
        require(all(observation != entry[0]['observationId'] for entry in self.fitted.values()) and
                all(path != entry[1] and observation != entry[0]['observationId'] for entry in self.snapshots.values()),
                'Use a distinct file and observation for each snapshot.', HTTPStatus.CONFLICT)
        snapshot_id = uuid4().hex
        metadata = {
            'id': snapshot_id, 'label': label.strip(), 'runId': self.state['runId'], 'sceneFingerprint': scene['fingerprint'],
            'observationId': observation, 'timeSeconds': self.observations[observation], 'upAxis': 'Y',
            'url': f'{PREFIX}reconstructions/{snapshot_id}.ply',
        }
        self.snapshots[snapshot_id] = (metadata, path, stat.st_size, stat.st_mtime_ns)
        return metadata

    def publish_fit(self, lease, ids, result=None):
        """Check the lease both before and after fitting, without blocking flight heartbeats."""
        with self.lock:
            require(isinstance(lease, dict) and self.connected() and self.mode == 'external' and
                    self.state['runId'] == lease.get('runId'), 'Use the current live flight.', HTTPStatus.CONFLICT)
            self.authorize_strategy(lease)
            require(self.ready() and ids[-1] == self.state['observationId'] and
                    all(index in self.observations for index in ids),
                    'The flight advanced or these observations are unavailable.', HTTPStatus.CONFLICT)
            entries = self.context()['reconstructions']
            require(len(entries) < MAX_SNAPSHOTS and not any(e['observationId'] == ids[-1] for e in entries),
                    'This observation already has a map or the run is full.', HTTPStatus.CONFLICT)
            if result is None:
                return
            ply, report = result
            require(len(ply) + sum(len(entry[1]) for entry in self.fitted.values()) <= MAX_FITTED_BYTES,
                    'Live Gaussian maps reached 64 MiB. Reset the run or fit less frequently.', HTTPStatus.CONFLICT)
            key = uuid4().hex
            entry = {
                'id': key, 'label': f'CPU 3DGS · view {ids[-1]}', 'runId': self.state['runId'],
                'sceneFingerprint': self.state['scene']['fingerprint'], 'observationId': ids[-1],
                'timeSeconds': self.observations[ids[-1]], 'upAxis': 'Y', 'report': report,
                'url': f'{PREFIX}fitted/{key}.ply',
            }
            self.fitted[key] = (entry, ply)
            return entry

    def fitted_bytes(self, endpoint):
        with self.lock:
            entry = self.fitted.get(endpoint.removeprefix('fitted/').removesuffix('.ply'))
            require(entry is not None and endpoint.endswith('.ply'), 'Unknown fitted snapshot.', HTTPStatus.NOT_FOUND)
            return entry[1]

    def reconstruction_path(self, endpoint):
        with self.lock:
            filename = endpoint.removeprefix('reconstructions/')
            snapshot = self.snapshots.get(filename.removesuffix('.ply')) if filename.endswith('.ply') else None
        require(snapshot is not None, 'Snapshot is unavailable for the current run.', HTTPStatus.NOT_FOUND)
        _, path, size, modified = snapshot
        try:
            stat = path.stat()
            require(path.resolve(strict=True) == path and stat.st_size == size and stat.st_mtime_ns == modified,
                    'Snapshot has changed since publication.', HTTPStatus.NOT_FOUND)
        except OSError as error:
            raise FlightError(HTTPStatus.NOT_FOUND, 'Snapshot file could not be opened.') from error
        return path

    def sync(self, data):
        owner = data.get('owner')
        run = data.get('runId')
        require(identifier(owner) and identifier(run), 'Invalid browser flight session.')
        initial = data.get('claim') is True
        state = data.get('state')
        replay = data.get('replay')
        mode = data.get('controlMode', self.mode if not initial or self.run_owner == owner else 'legacy')
        require(mode in ('legacy', 'manual', 'external'), 'Invalid browser control mode.')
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
        if initial and (self.run_owner != owner or not self.state or self.state['runId'] != run):
            self.run_owner = owner
            self.pending = self.strategy = self.strategy_token = None
            self.observations.clear()
            self.snapshots.clear()
            self.fitted.clear()
        if mode != self.mode:
            self.strategy = self.strategy_token = None
            self.reject_pending('The browser changed its control mode.')
        self.mode = mode
        if initial:
            self.owner = owner
        if state is not None:
            self.state = state
            time = state.get('timeSeconds')
            if finite(time) and time >= 0:
                self.observations.setdefault(state['observationId'], time)
        if replay is not None:
            self.replay = replay
        self.last_update = monotonic()
        # Keep a queued command until the browser acknowledges its ID. A dropped sync response can be retried.
        if self.pending and (self.state.get('lastCommand') or {}).get('commandId') == self.pending['commandId']:
            self.pending = None
        return {'schema': SCHEMA, 'command': self.pending, **self.context()}
