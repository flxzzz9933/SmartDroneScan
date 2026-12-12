"""Serve the workbench and an optional local scene catalog on IPv4 loopback."""

import argparse
import base64
from contextlib import closing
from dataclasses import dataclass
from errno import EADDRINUSE
from http.client import HTTPConnection, HTTPException
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import os
from pathlib import Path
import re
import shutil
import struct
from threading import Lock
from time import monotonic
from urllib.parse import urlsplit
import webbrowser

from flight_bridge import FlightBridge, FlightError, MAX_BODY, PREFIX, SCHEMA, require


WORKBENCH = Path(__file__).resolve().parent
FIT_ROUTE = PREFIX + 'fit-gaussians'
MAX_FIT_BODY = 8 * 1024 * 1024
DATASET_SCHEMA = 'smartdronescan-dataset-v1'
CATALOG_SCHEMA = 'smartdronescan-scene-library-v1'
MAX_GLB_BYTES = 160 * 1024 * 1024
MAX_MANIFEST_BYTES = 8 * 1024 * 1024
MAX_NAVIGATION_BYTES = 1024 * 1024
SCENE_ID = re.compile(r'[A-Za-z0-9][A-Za-z0-9_.-]{0,79}\Z')
UNSUPPORTED_GLB_EXTENSIONS = {'KHR_draco_mesh_compression', 'EXT_meshopt_compression', 'KHR_texture_basisu'}
CATALOG_META = b'<meta name="smartdronescan-scene-library" content="">'
FLIGHT_META = b'<meta name="smartdronescan-flight-api" content="">'
FLIGHT_API_META = b'<meta name="smartdronescan-flight-api" content="./api/flight/v1/">'
STATIC_FILES = {
    '/': ('index.html', 'text/html; charset=utf-8'),
    '/index.html': ('index.html', 'text/html; charset=utf-8'),
    '/styles.css': ('styles.css', 'text/css; charset=utf-8'),
    **{f'/{name}.mjs': (f'{name}.mjs', 'text/javascript; charset=utf-8') for name in (
        'app', 'simulator', 'scene-model', 'scene-navigation', 'view-renderers',
        'spatial-flight', 'spatial-geometry', 'spatial-workbench', 'gaussian-reconstruction', 'example-algorithm', 'rgbd-surface',
    )},
    **{f'/vendor/{name}.js': (f'vendor/{name}.js', 'text/javascript; charset=utf-8') for name in (
        'three.module', 'GLTFLoader', 'BufferGeometryUtils',
    )},
    '/vendor/LICENSE': ('vendor/LICENSE', 'text/plain; charset=utf-8'),
    '/examples/inspection-lab.glb': ('examples/inspection-lab.glb', 'model/gltf-binary'),
}


@dataclass(frozen=True)
class SceneAsset:
    id: str
    name: str
    dataset: str
    up_axis: str
    model: Path
    navigation: Path | None
    navigation_options: dict
    enclosed_flight_domain: bool = False

    def entry(self):
        model_url = f'./api/scenes/{self.id}/model.glb'
        return {
            'id': self.id,
            'name': self.name,
            'dataset': self.dataset,
            'upAxis': self.up_axis,
            'modelUrl': model_url,
            'sizeBytes': self.model.stat().st_size,
            **({'navigationUrl': f'./api/scenes/{self.id}/navigation.json'} if self.navigation else {}),
            **({'navigationOptions': self.navigation_options} if self.navigation_options else {}),
            **({'enclosedFlightDomain': True} if self.enclosed_flight_domain else {}),
        }


@dataclass(frozen=True)
class SceneCatalog:
    scenes: tuple = ()
    default_scene: str | None = None

    def response(self):
        return {
            'schema': CATALOG_SCHEMA,
            'defaultScene': self.default_scene,
            'scenes': [scene.entry() for scene in self.scenes],
        }

    def asset_routes(self):
        routes = {}
        for scene in self.scenes:
            prefix = f'/api/scenes/{scene.id}'
            routes[f'{prefix}/model.glb'] = (scene.model, 'model/gltf-binary')
            if scene.navigation:
                routes[f'{prefix}/navigation.json'] = (scene.navigation, 'application/json; charset=utf-8')
        return routes


def readable_label(value, field):
    if not isinstance(value, str) or not value.strip() or len(value) > 200:
        raise ValueError(f'{field} must be a nonempty label of at most 200 characters.')
    return value.strip()


def glb_up_axis(value):
    if value not in ('Y', '+Y', 'Z', '+Z'):
        raise ValueError('upAxis / visualSourceUp must be Y or Z, optionally prefixed with +.')
    return value[-1]


def local_asset(value, manifest, roots, suffix, byte_limit):
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f'Each scene needs a local {suffix} path.')
    raw = Path(value)
    if raw.suffix.casefold() != suffix:
        raise ValueError(f'Asset must have the {suffix} extension.')
    candidates = [raw] if raw.is_absolute() else [base / raw for base in (manifest.parent, *roots)]
    for candidate in candidates:
        try:
            resolved = candidate.resolve(strict=True)
            if any(resolved.is_relative_to(root) for root in roots) and resolved.is_file():
                if resolved.stat().st_size > byte_limit:
                    raise ValueError(f'Asset exceeds the {byte_limit // (1024 * 1024)} MiB size limit.')
                return resolved
        except OSError:
            continue
    raise FileNotFoundError(f'Asset is missing or outside the configured dataset roots ({suffix}).')


def inspect_local_glb(path):
    with path.open('rb') as stream:
        header = stream.read(20)
        if len(header) != 20:
            raise ValueError('Incomplete GLB header.')
        magic, version, total, size, chunk = struct.unpack('<4sIII4s', header)
        if magic != b'glTF' or version != 2 or total != path.stat().st_size or chunk != b'JSON':
            raise ValueError('Expected a valid glTF 2.0 binary GLB.')
        if size < 2 or size % 4 or size > min(total - 20, MAX_MANIFEST_BYTES):
            raise ValueError('GLB JSON chunk is incomplete or above 8 MiB.')
        document = json.loads(stream.read(size))
    if document.get('asset', {}).get('version') != '2.0':
        raise ValueError('Expected a glTF 2.0 asset.')
    for asset in [*document.get('buffers', []), *document.get('images', [])]:
        uri = asset.get('uri')
        if uri is not None and (not isinstance(uri, str) or not uri.startswith('data:')):
            raise ValueError('Geometry and textures must be embedded in the GLB.')
    used_extensions = set(document.get('extensionsRequired', [])) | set(document.get('extensionsUsed', []))
    if unsupported := used_extensions & UNSUPPORTED_GLB_EXTENSIONS:
        raise ValueError(f'GLB compression needs a decoder: {", ".join(sorted(unsupported))}.')


def navigation_options(raw):
    fields = {'cellSize', 'flightHeight', 'cameraRange', 'floorY'}
    if not isinstance(raw, dict) or raw.keys() - fields:
        raise ValueError('navigationOptions accepts cellSize, flightHeight, cameraRange, and floorY.')
    for key, value in raw.items():
        if type(value) not in (int, float) or not math.isfinite(value) or (key != 'floorY' and value <= 0):
            raise ValueError(f'Invalid navigationOptions value for {key}.')
        if key == 'cameraRange' and value > 16:
            raise ValueError('cameraRange must be at most 16 grid cells.')
    return raw


def load_catalog(manifest, asset_roots=(), default_scene=None):
    manifest = Path(manifest).resolve(strict=True)
    if manifest.stat().st_size > MAX_MANIFEST_BYTES:
        raise ValueError('The dataset manifest exceeds 8 MiB.')
    document = json.loads(manifest.read_text(encoding='utf-8-sig'))
    if not isinstance(document, dict) or not isinstance(document.get('scenes'), list):
        raise ValueError('The dataset manifest needs a scenes array.')
    legacy = document.get('schemaVersion') == 1 and document.get('schema') is None
    if not legacy and document.get('schema') != DATASET_SCHEMA:
        raise ValueError(f'Use {DATASET_SCHEMA} or the original schemaVersion: 1 manifest.')
    fallback_root = manifest.parent
    if legacy and fallback_root.name == 'web' and fallback_root.parent.name == 'simulator_app':
        fallback_root = fallback_root.parent.parent
    roots = tuple(Path(root).resolve(strict=True) for root in (asset_roots or (fallback_root,)))
    if any(not root.is_dir() for root in roots):
        raise ValueError('Each asset root must be a directory.')

    default_axis = document.get('visualSourceUp', 'Y') if legacy else document.get('upAxis', 'Y')
    scenes = []
    seen = set()
    for record in document['scenes']:
        if not isinstance(record, dict) or not isinstance(record.get('id'), str) or not SCENE_ID.fullmatch(record['id']):
            raise ValueError('Scene IDs must be 1–80 ASCII letters, digits, dots, underscores, or dashes, starting with a letter or digit.')
        scene_id = record['id']
        if scene_id in seen:
            raise ValueError(f'Duplicate scene ID: {scene_id}.')
        seen.add(scene_id)
        try:
            model = local_asset(record.get('visualGlb' if legacy else 'mesh'), manifest, roots, '.glb', MAX_GLB_BYTES)
            inspect_local_glb(model)
            nav_file = record.get('navigation')
            navigation = local_asset(nav_file, manifest, roots, '.json', MAX_NAVIGATION_BYTES) if nav_file else None
            name = readable_label(record.get('label' if legacy else 'name', scene_id), 'Scene name')
            dataset = readable_label(record.get('dataset', document.get('dataset', name.split()[0] if legacy else 'Local dataset')), 'Dataset')
            up = glb_up_axis(record.get('visualSourceUp' if legacy else 'upAxis', default_axis))
            options = navigation_options(record.get('navigationOptions', {}))
        except (OSError, ValueError, TypeError, AttributeError) as error:
            if legacy:
                continue
            raise ValueError(f'{scene_id}: {error}') from error
        enclosed = record.get('evaluationDomain') == 'room-interior-vertical-rays-v1'
        scenes.append(SceneAsset(scene_id, name, dataset, up, model, navigation, options, enclosed))

    ids = {scene.id for scene in scenes}
    if not scenes:
        raise ValueError('The manifest contains no readable, supported GLB scenes under the dataset roots.')
    chosen = default_scene or document.get('defaultScene')
    if chosen is not None and (not isinstance(chosen, str) or chosen not in ids):
        raise ValueError(f'Default scene is unavailable: {chosen}.')
    chosen = chosen or ('replica-office_1' if 'replica-office_1' in ids else scenes[0].id)
    return SceneCatalog(tuple(scenes), chosen)


def fit_frames(frames, holdout=None):
    # Keep plain Python installations usable for flights and third-party mappers.
    try:
        from gaussian_mapper import fit
    except ImportError as error:
        raise FlightError(503, 'Install the optional dependencies in the server environment with '
                          'python -m pip install -r requirements-3dgs.txt and restart the workbench.') from error
    try:
        return fit(frames, holdout=holdout)
    except ValueError as error:
        raise FlightError(400, str(error)) from error


class WorkbenchServer(ThreadingHTTPServer):
    def __init__(self, port, catalog, reconstruction_root=None, *, exclusive_port=False):
        if exclusive_port and os.name == 'nt':
            self.allow_reuse_address = False
        self.catalog_json = json.dumps(catalog.response(), ensure_ascii=False).encode('utf-8')
        self.assets = catalog.asset_routes()
        self.has_catalog = bool(catalog.scenes)
        self.render_index()  # Validate both markers before opening a port.
        self.flight = FlightBridge(reconstruction_root)
        self.fit_lock = Lock()
        super().__init__(('127.0.0.1', port), WorkbenchHandler)

    def fit_gaussians(self, data):
        require(isinstance(data, dict) and 'frames' in data and data.keys() <= {'frames', 'publish', 'holdoutId'},
                'Provide frames, optionally with a publish lease and holdoutId.')
        frames = data['frames']
        require(isinstance(frames, list) and 1 <= len(frames) <= 13, 'Provide 1 to 13 captured frames.')
        ids = [f.get('observationId') if isinstance(f, dict) else None for f in frames]
        require(all(type(i) is int and i >= 0 for i in ids) and ids == sorted(set(ids)),
                'Use increasing observation IDs without duplicates.')
        holdout = None
        if 'holdoutId' in data:
            index = data['holdoutId']
            require(type(index) is int and index in ids[1:-1], 'Hold out one interior observation.')
            holdout = frames[ids.index(index)]
            frames = [frame for frame in frames if frame is not holdout]
        if 'publish' in data:
            self.flight.publish_fit(data['publish'], ids)
        require(self.fit_lock.acquire(blocking=False), 'A fit is already running. Try again shortly.', 409)
        try:
            start = monotonic()
            ply, diagnostics = fit_frames(frames, holdout)
            report = {**diagnostics, 'seconds': round(monotonic() - start, 3),
                      'observationIds': [frame['observationId'] for frame in frames]}
            if 'publish' in data:
                snapshot = self.flight.publish_fit(data['publish'], ids, (ply, report))
                return {'report': report, 'snapshot': snapshot}
            return {'report': report, 'plyBase64': base64.b64encode(ply).decode('ascii')}
        finally:
            self.fit_lock.release()

    def render_index(self):
        # HTML and modules must come from the same checkout after an update.
        index = (WORKBENCH / 'index.html').read_bytes()
        if FLIGHT_META not in index:
            raise ValueError('Could not find the flight API marker in index.html.')
        index = index.replace(FLIGHT_META, FLIGHT_API_META, 1)
        if self.has_catalog:
            if CATALOG_META not in index:
                raise ValueError('Could not find the scene-library marker in index.html.')
            index = index.replace(CATALOG_META, b'<meta name="smartdronescan-scene-library" content="./api/scenes">', 1)
        return index

    index = property(render_index)


class WorkbenchHandler(BaseHTTPRequestHandler):
    def log_request(self, code='-', size='-'):
        if self.path != PREFIX + 'sync' or code != 200:
            super().log_request(code, size)

    def do_GET(self):
        self.serve(include_body=True)

    def do_HEAD(self):
        self.serve(include_body=False)

    def request_path(self):
        port = self.server.server_port
        if self.headers.get('Host') not in {'127.0.0.1', 'localhost', f'127.0.0.1:{port}', f'localhost:{port}'}:
            self.send_error(403, 'Use the loopback address shown in the console.')
            return None
        try:
            path = urlsplit(self.path).path
        except ValueError:
            self.send_error(400, 'Invalid request path.')
            return None
        if path.startswith('/api/') and self.headers.get('Sec-Fetch-Site') in {'cross-site', 'same-site'}:
            self.send_error(403, 'The API is available to this workbench origin only.')
            return None
        return path

    def do_POST(self):
        path = self.request_path()
        if path is None:
            return
        if not path.startswith(PREFIX):
            self.send_error(404, 'Unknown API endpoint.')
            return
        try:
            origin = self.headers.get('Origin')
            require(origin is None or origin == 'http://' + self.headers['Host'], 'Use the workbench origin.', 403)
            require(self.headers.get_content_type() == 'application/json', 'Use Content-Type: application/json.', 415)
            try:
                size = int(self.headers.get('Content-Length', '0'))
            except ValueError as error:
                raise FlightError(400, 'Invalid request size.') from error
            limit = MAX_FIT_BODY if path == FIT_ROUTE else MAX_BODY
            require(0 < size <= limit, f'Expected a JSON body up to {limit // (1024 * 1024)} MiB.', 413)
            try:
                data = json.loads(self.rfile.read(size))
            except (ValueError, UnicodeError, RecursionError) as error:
                raise FlightError(400, 'Invalid JSON body.') from error
            if path == FIT_ROUTE:
                status, response = 200, self.server.fit_gaussians(data)
            else:
                status, response = self.server.flight.post(path[len(PREFIX):], data)
            self.send_flight_json(status, response, True)
        except FlightError as error:
            self.send_flight_json(error.status, {'schema': SCHEMA, 'error': str(error)}, True)

    def serve(self, include_body):
        path = self.request_path()
        if path is None:
            return
        if path in ('/', '/index.html'):
            try:
                index = self.server.index
            except (OSError, ValueError):
                self.send_error(503, 'Workbench files are updating. Reload the page.')
                return
            self.send_bytes(index, 'text/html; charset=utf-8', include_body)
        elif path.startswith(PREFIX):
            try:
                endpoint = path[len(PREFIX):]
                if endpoint.startswith('reconstructions/'):
                    self.send_asset(self.server.flight.reconstruction_path(endpoint), 'application/octet-stream', include_body)
                elif endpoint.startswith('fitted/'):
                    self.send_bytes(self.server.flight.fitted_bytes(endpoint), 'application/octet-stream', include_body)
                else:
                    self.send_flight_json(200, self.server.flight.get(endpoint), include_body)
            except FlightError as error:
                self.send_flight_json(error.status, {'schema': SCHEMA, 'error': str(error)}, include_body)
        elif path == '/api/scenes':
            self.send_bytes(self.server.catalog_json, 'application/json; charset=utf-8', include_body)
        elif path in self.server.assets:
            self.send_asset(*self.server.assets[path], include_body)
        elif path in STATIC_FILES:
            filename, content_type = STATIC_FILES[path]
            self.send_asset(WORKBENCH / filename, content_type, include_body)
        else:
            self.send_error(404, 'File not found.')

    def send_asset(self, filename, content_type, include_body):
        try:
            # A catalog entry is tied to the file validated at launch, never to a URL-supplied path.
            if filename.resolve(strict=True) != filename:
                raise FileNotFoundError()
            source = filename.open('rb')
        except OSError:
            self.send_error(404, 'File is no longer available.')
            return
        with source:
            self.send_file_headers(content_type, os.fstat(source.fileno()).st_size)
            if include_body:
                try:
                    shutil.copyfileobj(source, self.wfile, length=1024 * 1024)
                except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                    pass

    def send_flight_json(self, status, response, include_body):
        payload = json.dumps(response, ensure_ascii=False).encode('utf-8')
        self.send_bytes(payload, 'application/json; charset=utf-8', include_body, status)

    def send_bytes(self, payload, content_type, include_body, status=200):
        self.send_file_headers(content_type, len(payload), status)
        if include_body:
            try:
                self.wfile.write(payload)
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                pass

    def send_file_headers(self, content_type, size, status=200):
        self.send_response(status)
        self.send_header('Content-Type', content_type)
        self.send_header('Content-Length', str(size))
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Cross-Origin-Resource-Policy', 'same-origin')
        self.send_header('X-Content-Type-Options', 'nosniff')
        self.end_headers()


def running_catalog(port):
    """Identify the local workbench before offering to open a port that is already occupied."""
    try:
        with closing(HTTPConnection('127.0.0.1', port, timeout=2)) as connection:
            connection.request('GET', '/')
            response = connection.getresponse()
            html = response.read(128 * 1024)
            if response.status != 200 or FLIGHT_API_META not in html or b'<title>SmartDroneScan</title>' not in html:
                return None
            connection.request('GET', '/api/scenes')
            response = connection.getresponse()
            if response.status == 200:
                return json.loads(response.read(MAX_MANIFEST_BYTES))
    except (OSError, HTTPException, ValueError):
        return None


def open_workbench(port, open_browser):
    url = f'http://127.0.0.1:{port}/'
    if open_browser:
        try:
            webbrowser.open(url)
        except (OSError, webbrowser.Error):
            print(f'Open {url} in your browser.', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, default=8000)
    parser.add_argument('--manifest', type=Path, help='Original scenes.json or smartdronescan-dataset-v1 manifest.')
    parser.add_argument('--asset-root', type=Path, action='append', help='Authorized directory for local assets. May be repeated.')
    parser.add_argument('--default-scene', help='Scene ID to open on startup.')
    parser.add_argument('--reconstruction-root', type=Path, help='Local directory from which a mapper may publish Gaussian PLY snapshots.')
    parser.add_argument('--launch', action='store_true', help='Open the workbench and reuse a matching local server if it is already running.')
    parser.add_argument('--no-browser', action='store_true', help='Skip opening a browser when using --launch.')
    args = parser.parse_args()
    manifest = args.manifest
    if not manifest and not args.launch:
        manifest = os.environ.get('SMARTDRONESCAN_DATASET_MANIFEST') or next(
            (path for path in (WORKBENCH / '.local-scenes.json', WORKBENCH / 'simulator_app/web/scenes.json') if path.is_file()), None,
        )
    try:
        if not manifest and (args.asset_root or args.default_scene):
            parser.error('Set --manifest to configure dataset roots or a default scene.')
        # Ship a furnished room through exactly the same loader as a user's own scan collection.
        catalog = load_catalog(manifest or WORKBENCH / 'examples/gallery/scenes.json',
                               args.asset_root, args.default_scene)
        reconstruction_root = args.reconstruction_root.resolve(strict=True) if args.reconstruction_root else None
        if reconstruction_root is not None and not reconstruction_root.is_dir():
            parser.error('The reconstruction root must be a directory.')
        try:
            server = WorkbenchServer(args.port, catalog, reconstruction_root, exclusive_port=args.launch)
        except OSError as error:
            if not args.launch or error.errno not in (EADDRINUSE, 10048):
                raise
            existing = running_catalog(args.port)
            if existing is None or existing != catalog.response() or reconstruction_root is not None:
                parser.error(f'Port {args.port} is already in use. Choose another with --port.')
            print(f'SmartDroneScan is already running at http://127.0.0.1:{args.port}/', flush=True)
            open_workbench(args.port, not args.no_browser)
            return
        with server:
            print(f'SmartDroneScan at http://127.0.0.1:{server.server_port}/ ({len(catalog.scenes)} local scenes)', flush=True)
            open_workbench(server.server_port, args.launch and not args.no_browser)
            # A supervising process can request a clean shutdown without a new HTTP endpoint.
            marker = os.environ.get('HUB_STOP_FILE')
            if marker:
                server.timeout = .5
                while not Path(marker).exists():
                    server.handle_request()
            else:
                server.serve_forever()
    except (ValueError, OSError) as error:
        parser.error(str(error))
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
