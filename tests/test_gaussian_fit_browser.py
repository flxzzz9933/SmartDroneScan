"""Exercise real flight-to-PLY fitting and isolated UI error recovery."""

import base64
from contextlib import contextmanager
from importlib.util import find_spec
import os
from pathlib import Path
import re
import struct
import subprocess
import sys
from threading import Thread
import unittest

from serve_workbench import SceneCatalog, WorkbenchServer, load_catalog


BROWSER = os.environ.get('SMARTDRONESCAN_TEST_BROWSER')


def gaussian_fixture():
    fields = 'x y z f_dc_0 f_dc_1 f_dc_2 opacity scale_0 scale_1 scale_2 rot_0 rot_1 rot_2 rot_3'
    header = 'ply\nformat binary_little_endian 1.0\nelement vertex 1\n'
    header += ''.join(f'property float {field}\n' for field in fields.split()) + 'end_header\n'
    point = struct.pack('<14f', 0, 0, 0, 1, 0, 0, 3, -3, -3, -3, 1, 0, 0, 0)
    return base64.b64encode(header.encode() + point).decode()


@unittest.skipUnless(BROWSER and find_spec('playwright'), 'Set SMARTDRONESCAN_TEST_BROWSER and install Playwright.')
class GaussianFitBrowserTests(unittest.TestCase):
    @contextmanager
    def workbench(self, catalog=SceneCatalog()):
        from playwright.sync_api import sync_playwright

        with WorkbenchServer(0, catalog) as server, sync_playwright() as playwright:
            Thread(target=server.serve_forever, daemon=True).start()
            browser = playwright.chromium.launch(executable_path=BROWSER, args=[
                '--use-angle=swiftshader', '--enable-unsafe-swiftshader', '--disable-gpu-shader-disk-cache',
            ])
            try:
                page = browser.new_page(viewport={'width': 1440, 'height': 960})
                url = f'http://127.0.0.1:{server.server_port}'
                page.goto(url + '/?mode=external')
                yield page, url
            finally:
                browser.close()
                server.shutdown()

    @unittest.skipUnless(find_spec('numpy') and find_spec('PIL'), 'Install requirements-3dgs.txt to test fitting.')
    def test_atelier_benchmark_from_bundled_catalog(self):
        from playwright.sync_api import expect

        catalog = load_catalog(Path(__file__).resolve().parents[1] / 'examples/gallery/scenes.json')
        with self.workbench(catalog) as (page, url):
            expect(page.locator('#phase')).to_have_text('Live', timeout=20000)
            expect(page.locator('#selectedTask')).to_have_text('Atelier')
            page.get_by_role('button', name='Run NBV').click()
            expect(page.locator('#spatialApi')).to_have_text('Run complete', timeout=90000)
            expect(page.locator('#metricStep')).to_have_text('12')
            with page.expect_response(url + '/api/flight/v1/fit-gaussians', timeout=125000) as response:
                page.get_by_role('button', name='Fit 3DGS').click()
            report = response.value.json()['report']
            self.assertEqual(report['observationIds'], list(range(13)))
            self.assertLess(report['finalLoss'], report['initialLoss'])
            expect(page.locator('#reconstructionView')).to_be_visible()
            expect(page.locator('#fitStatus')).to_contain_text('13 views')
            if screenshot := os.environ.get('SMARTDRONESCAN_ATELIER_SCREENSHOT'):
                page.mouse.move(0, 0)
                page.screenshot(path=screenshot, full_page=True)

    @unittest.skipUnless(find_spec('numpy') and find_spec('PIL'), 'Install requirements-3dgs.txt to test fitting.')
    def test_inspection_lab_flight_to_ply(self):
        from playwright.sync_api import expect

        with self.workbench() as (page, url):
            errors = []
            page.on('pageerror', lambda error: errors.append(str(error)))
            expect(page.locator('#phase')).to_have_text('Live', timeout=20000)
            expect(page.locator('#selectedTask')).to_have_text('Inspection Lab')
            page.get_by_role('button', name='Run NBV').click()
            expect(page.locator('#spatialApi')).to_have_text('Run complete', timeout=90000)
            expect(page.locator('#metricStep')).to_have_text('12')
            with page.expect_response(url + '/api/flight/v1/fit-gaussians', timeout=125000) as response:
                page.get_by_role('button', name='Fit 3DGS').click()
            result = response.value.json()
            self.assertTrue(response.value.ok, result.get('error'))
            report = result['report']
            self.assertEqual(report['observationIds'], list(range(13)))
            self.assertEqual(report['trainingViews'], 13)
            self.assertGreater(report['gaussians'], 0)
            self.assertLess(report['finalLoss'], report['initialLoss'])
            viewer = page.locator('#reconstructionView')
            expect(viewer).to_be_visible()
            expect(page.locator('#fitStatus')).to_contain_text('13 views')
            expect(page.locator('#fourViews canvas:visible')).to_have_count(4)
            with page.expect_download() as download:
                page.locator('#saveFit').click()
            ply = download.value.path().read_bytes()
            self.assertTrue(ply.startswith(b'ply\nformat binary_little_endian'))
            self.assertEqual(ply, base64.b64decode(result['plyBase64']))
            slider = page.locator('#scrubber')
            slider.press('Home')
            expect(viewer).to_be_hidden()
            expect(page.locator('#observedView')).to_be_visible()
            expect(page.locator('#saveFit')).to_be_hidden()
            expect(page.locator('#fitStatus')).to_be_empty()
            slider.press('End')
            expect(viewer).to_be_visible()
            self.assertEqual(errors, [])

    @unittest.skipUnless(find_spec('numpy') and find_spec('PIL'), 'Install requirements-3dgs.txt to test fitting.')
    def test_bundled_replay_fit(self):
        from playwright.sync_api import expect

        with self.workbench() as (page, url):
            expect(page.locator('#phase')).to_have_text('Live', timeout=20000)
            replay = Path(__file__).resolve().parents[1] / 'examples' / 'inspection-lab-flight.json'
            page.locator('#spatialLoad').set_input_files(replay)
            expect(page.locator('#phase')).to_have_text('Replay')
            page.locator('#scrubber').press('End')
            with page.expect_response(url + '/api/flight/v1/fit-gaussians', timeout=125000) as response:
                page.locator('#fitGaussians').click()
            report = response.value.json()['report']
            self.assertEqual(report['observationIds'], list(range(7)))
            self.assertLess(report['finalLoss'], report['initialLoss'])
            expect(page.locator('#reconstructionView')).to_be_visible()
            expect(page.locator('#fitStatus')).to_contain_text('7 views')
            if screenshot := os.environ.get('SMARTDRONESCAN_FIT_SCREENSHOT'):
                page.mouse.move(0, 0)
                page.screenshot(path=screenshot, full_page=True)
            canvas = page.locator('#reconstructionView')
            original = canvas.screenshot()
            page.locator('[popovertarget=splatOptions]').click()
            page.locator('#splatExposure').click()
            page.keyboard.press('Escape')
            expect(page.locator('#previewExposure')).to_have_attribute('aria-pressed', 'true')
            self.assertNotEqual(canvas.screenshot(), original)
            with page.expect_download() as download:
                page.locator('#saveFit').click()
            self.assertEqual(download.value.path().read_bytes(), base64.b64decode(response.value.json()['plyBase64']))

    @unittest.skipUnless(find_spec('numpy') and find_spec('PIL'), 'Install requirements-3dgs.txt to test fitting.')
    def test_cli_publishes_and_replays_two_separate_maps(self):
        from playwright.sync_api import expect

        with self.workbench() as (page, url):
            expect(page.locator('#phase')).to_have_text('Live', timeout=20000)
            page.get_by_role('button', name='Connect your algorithm').click()
            expect(page.locator('#mappingCommand')).to_have_value(
                re.compile(r'.*--map-every 3.*'), timeout=10000)
            # Run exactly the public client in its own interpreter, with an external body-only policy.
            root = Path(__file__).resolve().parents[1]
            result = subprocess.run(
                [sys.executable, '-B', 'examples/spatial-strategy.py', '--url', url, '--policy',
                 'examples/body-only.py', '--steps', '4', '--map-every', '2', '--holdout'],
                capture_output=True, text=True, cwd=root, timeout=120,
            )
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            self.assertEqual(result.stdout.count('Held-out observation'), 2)
            state = page.request.get(url + '/api/flight/v1/state').json()
            maps = state['reconstructions']
            self.assertEqual([m['observationId'] for m in maps], [2, 4])
            for entry in maps:
                self.assertNotIn(entry['report']['heldOut']['observationId'], entry['report']['observationIds'])
                self.assertTrue(page.request.get(url + entry['url']).body().startswith(b'ply\n'))
            link = page.locator('#saveFit')
            expect(link).to_have_attribute('href', maps[1]['url'], timeout=10000)
            page.get_by_role('button', name='Previous viewpoint').click()
            expect(link).to_have_attribute('href', maps[0]['url'])
            page.locator('#scrubber').press('Home')
            expect(link).to_be_hidden()

    def test_fit_retry_timeline_and_reset(self):
        from playwright.sync_api import expect

        requests = []

        def respond(route):
            requests.append(route.request.post_data_json['frames'])
            if len(requests) == 1:
                route.fulfill(status=503, json={'error': 'Install the optional fitter.'})
            else:
                route.fulfill(json={'plyBase64': gaussian_fixture(), 'report': {
                    'gaussians': 1, 'iterations': 8, 'initialLoss': .21, 'finalLoss': .04, 'seconds': .5,
                }})

        with self.workbench() as (page, url):
            page.route('**/api/flight/v1/fit-gaussians', respond)
            fit = page.locator('#fitGaussians')
            viewer = page.locator('#reconstructionView')
            status = page.locator('#fitStatus')
            slider = page.locator('#scrubber')
            expect(page.locator('#phase')).to_have_text('Live', timeout=15000)
            expect(fit).to_be_disabled()
            self.assertIn('--steps 6 --map-every 3', page.locator('#mappingCommand').input_value())
            page.locator('#stepAlgorithm').click()
            expect(slider).to_be_enabled(timeout=15000)
            state = page.request.get(url + '/api/flight/v1/state').json()['camera']
            self.assertEqual(len(state['depth']['values']), 16 * 9)
            self.assertEqual(len(state['mappingDepth']['values']), 96 * 54)
            replay = page.request.get(url + '/api/flight/v1/replay').body()
            camera = page.locator('#cameraViewer')
            pose = camera.get_attribute('data-position')
            fit.evaluate('(button) => { button.click(); button.click(); }')
            expect(fit).to_have_text('Fit 3DGS')
            fit.click()
            expect(status).to_contain_text('Install the optional fitter')
            fit.click()
            expect(viewer).to_be_visible()
            expect(status).to_contain_text('2 views')
            expect(status).to_contain_text('train RGB MSE')
            self.assertEqual(camera.get_attribute('data-position'), pose)
            self.assertEqual(len(requests), 2)
            self.assertEqual([frame['observationId'] for frame in requests[1]], [0, 1])
            for frame in requests[1]:
                sensor = frame['camera']
                self.assertTrue(sensor['rgbDataUrl'].startswith('data:image/png;base64,'))
                self.assertEqual((sensor['depth']['width'], sensor['depth']['height']), (96, 54))
                self.assertEqual(len(sensor['depth']['values']), 96 * 54)
            expect(page.locator('#saveFit')).to_be_visible()
            page.locator('#toggleFit').click()
            expect(page.locator('#observedView')).to_be_visible()
            page.locator('#toggleFit').click()
            expect(viewer).to_be_visible()
            slider.press('Home')
            expect(viewer).to_be_hidden()
            expect(page.locator('#saveFit')).to_be_hidden()
            expect(status).to_be_empty()
            slider.press('End')
            expect(viewer).to_be_visible()
            page.locator('#spatialLoad').set_input_files({
                'name': 'same-run.json', 'mimeType': 'application/json', 'buffer': replay,
            })
            expect(page.locator('#phase')).to_have_text('Replay')
            slider.press('End')
            expect(viewer).to_be_hidden()
            expect(status).to_be_empty()
            fit.click()
            expect(viewer).to_be_visible()
            self.assertEqual(requests[-1], requests[1])
            page.locator('#spatialReset').click()
            expect(fit).to_be_disabled()
            expect(status).to_be_empty()
            expect(viewer).to_be_hidden()
