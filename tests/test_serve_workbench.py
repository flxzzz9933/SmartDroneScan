import json
import os
from pathlib import Path
import struct
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from serve_workbench import DATASET_SCHEMA, SceneCatalog, WorkbenchHandler, WorkbenchServer, load_catalog


def write_glb(path, **manifest):
    data = json.dumps({'asset': {'version': '2.0'}, **manifest}).encode('utf-8')
    data += b' ' * (-len(data) % 4)
    path.write_bytes(struct.pack('<4sIII4s', b'glTF', 2, 20 + len(data), len(data), b'JSON') + data)
    return path


class CatalogTests(unittest.TestCase):
    def test_index_and_modules_can_update_without_restarting_the_server(self):
        from serve_workbench import CATALOG_META, FLIGHT_META, FLIGHT_API_META
        html = self.root / 'index.html'
        markup = CATALOG_META + FLIGHT_META
        html.write_bytes(markup + b'old')
        catalog = load_catalog(self.write_manifest([{'id': 'room', 'mesh': write_glb(self.root / 'room.glb').name}]))
        with patch('serve_workbench.WORKBENCH', self.root), WorkbenchServer(0, catalog) as server:
            self.assertTrue(server.index.endswith(b'old'))
            html.write_bytes(markup + b'new')
            updated = server.index
            self.assertTrue(updated.endswith(b'new'))
            self.assertIn(FLIGHT_API_META, updated)
            self.assertIn(b'./api/scenes', updated)

    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.manifest = self.root / 'scenes.json'

    def write_manifest(self, scenes, **fields):
        self.manifest.write_text(json.dumps({'schema': DATASET_SCHEMA, 'scenes': scenes, **fields}), encoding='utf-8')
        return self.manifest

    def test_modern_catalog_resolves_roots_and_exports_only_scene_urls(self):
        assets = self.root / 'assets'
        assets.mkdir()
        write_glb(assets / 'room.glb')
        write_glb(assets / 'hall.glb')
        (assets / 'room.json').write_text('{}', encoding='utf-8')
        manifest = self.write_manifest([
            {'id': 'room', 'name': 'Living room', 'mesh': 'room.glb', 'navigation': 'room.json'},
            {'id': 'hall', 'mesh': 'hall.glb', 'upAxis': 'Y', 'navigationOptions': {'floorY': -8, 'cellSize': .25}},
        ], dataset='My Building', upAxis='Z', defaultScene='hall')

        catalog = load_catalog(manifest, [assets])
        self.assertEqual(catalog.default_scene, 'hall')
        self.assertEqual(load_catalog(manifest, [assets], 'room').default_scene, 'room')
        first, second = catalog.response()['scenes']
        self.assertEqual(first['dataset'], 'My Building')
        self.assertEqual(first['upAxis'], 'Z')
        self.assertEqual(first['modelUrl'], './api/scenes/room/model.glb')
        self.assertEqual(first['navigationUrl'], './api/scenes/room/navigation.json')
        self.assertEqual(second['navigationOptions'], {'floorY': -8, 'cellSize': .25})
        self.assertEqual(second['upAxis'], 'Y')
        self.assertNotIn(str(assets), json.dumps(catalog.response()))

    def test_original_manifest_ignores_missing_scenes_and_old_navmesh(self):
        assets = self.root / 'models'
        assets.mkdir()
        write_glb(assets / 'office.glb')
        write_glb(assets / 'room.glb')
        self.manifest.write_text(json.dumps({
            'schemaVersion': 1,
            'coordinateSystem': 'habitat_metric_y_up',
            'visualSourceUp': '+Z',
            'scenes': [
                {'id': 'absent', 'visualGlb': 'models/missing.glb'},
                {'id': 'replica-room_0', 'visualGlb': 'models/room.glb', 'visualSourceUp': '+Y'},
                {'id': 'replica-office_1', 'visualGlb': 'models/office.glb', 'navmesh': 'old.navmesh'},
            ],
        }), encoding='utf-8')
        catalog = load_catalog(self.manifest)
        self.assertEqual(catalog.default_scene, 'replica-office_1')
        self.assertEqual([scene.up_axis for scene in catalog.scenes], ['Y', 'Z'])
        self.assertEqual(set(catalog.asset_routes()), {
            '/api/scenes/replica-room_0/model.glb', '/api/scenes/replica-office_1/model.glb',
        })

    def test_catalog_rejects_outside_root_duplicate_and_external_glb(self):
        assets = self.root / 'assets'
        assets.mkdir()
        write_glb(self.root / 'outside.glb')
        manifest = self.write_manifest([{'id': 'office', 'mesh': '../outside.glb'}])
        with self.assertRaisesRegex(ValueError, 'outside the configured'):
            load_catalog(manifest, [assets])
        write_glb(assets / 'office.glb', images=[{'uri': 'https://example.org/texture.jpg'}])
        manifest = self.write_manifest([{'id': 'office', 'mesh': 'office.glb'}])
        with self.assertRaisesRegex(ValueError, 'textures must be embedded'):
            load_catalog(manifest, [assets])
        write_glb(assets / 'office.glb')
        manifest = self.write_manifest([{'id': 'office', 'mesh': 'office.glb'}] * 2)
        with self.assertRaisesRegex(ValueError, 'Duplicate scene ID'):
            load_catalog(manifest, [assets])


class WindowsLauncherTests(unittest.TestCase):
    @unittest.skipUnless(os.name == 'nt', 'Windows permits a second socket with the default reuse setting.')
    def test_launcher_cannot_bind_over_a_running_workbench(self):
        with WorkbenchServer(0, SceneCatalog()) as running:
            with self.assertRaises(OSError):
                with WorkbenchServer(running.server_port, SceneCatalog(), exclusive_port=True):
                    pass


class RouteScopeTests(unittest.TestCase):
    def request(self, path, host='127.0.0.1:8000', fetch_site='same-origin'):
        calls = []
        handler = object.__new__(WorkbenchHandler)
        handler.path = path
        handler.headers = {'Host': host, 'Sec-Fetch-Site': fetch_site}
        handler.server = SimpleNamespace(
            server_port=8000, catalog_json=b'{}', index=b'index',
            assets={'/api/scenes/test/model.glb': (Path('model.glb'), 'model/gltf-binary')},
        )
        handler.send_error = lambda status, message: calls.append(status)
        handler.send_bytes = lambda data, kind, body: calls.append(data)
        handler.send_asset = lambda path, kind, body: calls.append(path)
        handler.do_GET()
        return calls

    def test_serve_allows_named_loopback_reads_only(self):
        self.assertEqual(self.request('/api/scenes'), [b'{}'])
        self.assertEqual(self.request('/api/scenes/test/model.glb'), [Path('model.glb')])
        self.assertEqual(self.request('/api/scenes/test/model.glb', host='unrelated.example'), [403])
        self.assertEqual(self.request('/api/scenes', fetch_site='cross-site'), [403])
        self.assertEqual(self.request('/api/scenes/../test/model.glb'), [404])
        self.assertEqual(self.request('/api/scenes/test/mesh_semantic.navmesh'), [404])
        self.assertEqual(self.request('/.local-scenes.json'), [404])
        self.assertEqual(self.request('/.git/config'), [404])


if __name__ == '__main__':
    unittest.main()
