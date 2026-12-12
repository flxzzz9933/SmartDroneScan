"""Run with Python Playwright and SMARTDRONESCAN_TEST_BROWSER set to a Chromium executable."""

import json
import os
from threading import Thread
import unittest
from urllib.request import Request, urlopen

from serve_workbench import SceneCatalog, WorkbenchServer


BROWSER = os.environ.get('SMARTDRONESCAN_TEST_BROWSER')


@unittest.skipUnless(BROWSER, 'Set SMARTDRONESCAN_TEST_BROWSER to run the browser regression.')
class SpatialReplayBrowserTests(unittest.TestCase):
    def test_scrubber_can_reach_the_exact_end_of_a_spatial_replay(self):
        from playwright.sync_api import expect, sync_playwright

        with WorkbenchServer(0, SceneCatalog()) as server:
            thread = Thread(target=server.serve_forever, daemon=True)
            thread.start()
            url = f'http://127.0.0.1:{server.server_port}/'

            def request(endpoint, payload=None):
                body = None if payload is None else json.dumps(payload).encode('utf-8')
                req = Request(url + 'api/flight/v1/' + endpoint, body, headers={'Content-Type': 'application/json'})
                with urlopen(req, timeout=5) as response:
                    return json.load(response)

            try:
                with sync_playwright() as playwright:
                    browser = playwright.chromium.launch(executable_path=BROWSER, args=[
                        '--use-angle=swiftshader', '--enable-unsafe-swiftshader',
                    ])
                    try:
                        page = browser.new_page(viewport={'width': 1280, 'height': 800})
                        page.goto(url + '?mode=external')
                        page.get_by_role('button', name='Connect your algorithm').click(timeout=15000)
                        expect(page.locator('#spatialApi')).to_have_text('Waiting for your program', timeout=15000)
                        page.locator('[popovertarget="splatOptions"]').click()
                        page.locator('#showObservations').check()
                        page.keyboard.press('Escape')
                        state = request('state')
                        attached = request('strategy/attach', {'runId': state['runId'], 'name': 'Replay regression'})
                        position = state['pose']['position']
                        request('commands', {
                            'runId': state['runId'], 'observationId': state['observationId'],
                            'strategyId': attached['id'], 'strategyToken': attached['strategyToken'],
                            'position': {'x': position['x'] + .52, 'y': position['y'] + .12, 'z': position['z'] + .15},
                            'bodyYaw': state['pose']['bodyYaw'], 'cameraYaw': .21, 'cameraPitch': -.14,
                        })
                        readout = page.locator('#viewerInfo')
                        expect(readout).to_contain_text('2 viewpoints', timeout=10000)

                        request('strategy/release', {
                            'runId': state['runId'], 'strategyId': attached['id'], 'strategyToken': attached['strategyToken'],
                        })
                        slider = page.locator('#scrubber')
                        expect(slider).to_be_enabled()
                        end = slider.get_attribute('max')
                        self.assertNotAlmostEqual(float(end) * 1000, round(float(end) * 1000), places=5)
                        canvases = page.locator('#fourViews canvas')
                        final_views = canvases.evaluate_all('(panes) => panes.map((pane) => pane.toDataURL())')

                        slider.press('Home')
                        expect(readout).to_contain_text('1 viewpoint')
                        slider.press('End')
                        self.assertAlmostEqual(float(slider.input_value()), float(end), places=9)
                        expect(readout).to_contain_text('2 viewpoints')
                        self.assertEqual(canvases.evaluate_all('(panes) => panes.map((pane) => pane.toDataURL())'), final_views)

                        slider.press('Home')
                        size = slider.bounding_box()
                        slider.click(position={'x': size['width'] - 2, 'y': size['height'] / 2})
                        self.assertAlmostEqual(float(slider.input_value()), float(end), places=9)
                        expect(readout).to_contain_text('2 viewpoints')

                        page.locator('[data-flight-mode="grid"]').click()
                        expect(slider).to_have_attribute('step', '1')
                    finally:
                        browser.close()
            finally:
                server.shutdown()
