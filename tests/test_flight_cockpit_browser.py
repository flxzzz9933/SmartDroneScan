"""Browser regressions for the local cockpit and external controller boundary."""

from contextlib import contextmanager
import json
import os
import re
from struct import pack
from threading import Thread
import unittest
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from serve_workbench import SceneAsset, SceneCatalog, WORKBENCH, WorkbenchServer


BROWSER = os.environ.get('SMARTDRONESCAN_TEST_BROWSER')


@unittest.skipUnless(BROWSER, 'Set SMARTDRONESCAN_TEST_BROWSER to run the cockpit browser regressions.')
class FlightCockpitBrowserTests(unittest.TestCase):
    @contextmanager
    def workbench(self, catalog=SceneCatalog(), mode=None):
        from playwright.sync_api import sync_playwright

        with WorkbenchServer(0, catalog) as server, sync_playwright() as playwright:
            thread = Thread(target=server.serve_forever, daemon=True)
            thread.start()
            url = f'http://127.0.0.1:{server.server_port}/'
            browser = playwright.chromium.launch(executable_path=BROWSER, args=[
                '--use-angle=swiftshader', '--enable-unsafe-swiftshader', '--disable-gpu-shader-disk-cache',
            ])

            def request(endpoint, payload=None):
                body = None if payload is None else json.dumps(payload).encode('utf-8')
                req = Request(url + 'api/flight/v1/' + endpoint, body, headers={'Content-Type': 'application/json'})
                with urlopen(req, timeout=5) as response:
                    return json.load(response)

            try:
                page = browser.new_page(viewport={'width': 1280, 'height': 900})
                page.goto(url + (f'?mode={mode}' if mode else ''))
                yield page, request
            finally:
                browser.close()
                server.shutdown()

    def test_flight_axes_gimbal_and_read_only_replay(self):
        from playwright.sync_api import expect

        with self.workbench(mode='spatial') as (page, request):
            camera = page.locator('#cameraViewer')
            phase = page.locator('#phase')
            expect(phase).to_have_text('Live', timeout=15000)
            expect(page.locator('#selectedTask')).to_have_text('Inspection Lab')
            self.assertEqual(page.locator('#fourViews > section').count(), 4)
            expect(page.locator('#reconstructionEmpty')).to_be_hidden()
            expect(page.locator('#observedView')).to_be_visible()
            expect(page.get_by_role('heading', name='Ground truth')).to_be_visible()
            with self.assertRaises(HTTPError) as manual_has_no_lease:
                request('state')
            self.assertEqual(manual_has_no_lease.exception.code, 404)

            page.locator('#scene').select_option('studio')
            expect(page.locator('#selectedTask')).to_have_text('Design Studio')
            expect(phase).to_have_text('Live')
            position = camera.get_attribute('data-position')
            initial = tuple(map(float, position.split(', ')))
            body = camera.get_attribute('data-body-yaw')
            page.locator('#spatialKeyboard').click()
            expect(camera).to_be_focused()
            camera.evaluate("""
                (canvas) => {
                  for (const key of ['w', 'd', 'r', 'e']) canvas.dispatchEvent(new KeyboardEvent('keydown', {key}));
                  for (const key of ['w', 'd', 'r', 'e']) canvas.dispatchEvent(new KeyboardEvent('keyup', {key}));
                }
            """)
            page.wait_for_function("""
                ([startX, startY, startZ, startYaw]) => {
                  const { position, bodyYaw } = document.querySelector('#cameraViewer').dataset;
                  const [x, y, z] = position.split(', ').map(Number);
                  const yaw = Number(startYaw) * Math.PI / 180;
                  const dx = x - startX;
                  const dz = z - startZ;
                  const forward = dx * Math.cos(yaw) + dz * Math.sin(yaw);
                  const right = -dx * Math.sin(yaw) + dz * Math.cos(yaw);
                  return forward > .05 && right > .05 && y > startY + .05 && bodyYaw !== startYaw;
                }
            """, arg=[*initial, body], timeout=12000)
            expect(phase).to_have_text('Live')

            def drag():
                camera.scroll_into_view_if_needed()
                box = camera.bounding_box()
                x, y = box['x'] + box['width'] / 2, box['y'] + box['height'] / 2
                page.mouse.move(x, y)
                page.mouse.down()
                page.mouse.move(x + 55, y - 40, steps=6)
                page.mouse.up()

            body = camera.get_attribute('data-body-yaw')
            pitch = camera.get_attribute('data-pitch')
            drag()
            expect(camera).not_to_have_attribute('data-pitch', pitch)
            expect(phase).to_have_text('Live')
            expect(camera).to_have_attribute('data-body-yaw', body)
            expect(camera).not_to_have_attribute('data-heading', body)

            page.locator('#gimbalToggle').click()
            expect(phase).to_have_text('Live')
            expect(camera).to_have_attribute('data-pitch', '0')
            expect(camera).to_have_attribute('data-heading', body)
            drag()
            expect(camera).not_to_have_attribute('data-body-yaw', body)
            expect(phase).to_have_text('Live')
            page.wait_for_function("""
                () => {
                  const { heading, bodyYaw } = document.querySelector('#cameraViewer').dataset;
                  return heading === bodyYaw;
                }
            """)
            expect(camera).to_have_attribute('data-pitch', '0')

            fields = 'x y z scale_0 scale_1 scale_2 rot_0 rot_1 rot_2 rot_3 f_dc_0 f_dc_1 f_dc_2 opacity'
            header = 'ply\nformat binary_little_endian 1.0\nelement vertex 2\n'
            header += ''.join(f'property float {field}\n' for field in fields.split()) + 'end_header\n'
            gaussians = pack('<28f', 0, 0, 0, -1, -2, -2, 1, 0, 0, 0, 1, 0, 0, 6,
                             1, 1, 1, -1, -2, -2, 1, 0, 0, 0, 0, 1, 0, 6)
            page.locator('#reconstructionFile').set_input_files({
                'name': 'test-reconstruction.ply', 'mimeType': 'application/octet-stream',
                'buffer': header.encode() + gaussians,
            })
            expect(page.locator('#reconstructionView')).to_be_visible(timeout=10000)
            expect(page.locator('#reconstructionStatus')).to_contain_text('2 Gaussians')
            page.locator('#reconstructionCutaway').check()

            slider = page.locator('#scrubber')
            slider.press('Home')
            expect(phase).to_have_text('Replay')
            expect(page.locator('#reconstructionView')).to_be_hidden()
            expect(page.locator('#gimbalToggle')).to_be_disabled()
            expect(page.locator('#spatialKeyboard')).to_be_disabled()
            replay_position = camera.get_attribute('data-position')
            camera.focus()
            page.keyboard.press('w')
            expect(camera).to_have_attribute('data-position', replay_position)
            page.locator('#latest').click()
            expect(phase).to_have_text('Live')
            expect(page.locator('#reconstructionView')).to_be_visible()

            live_position = camera.get_attribute('data-position')
            page.get_by_role('button', name='Import your scene').click()
            expect(page.locator('#sceneFile')).to_be_visible()
            expect(page.locator('#sceneUpAxis')).to_be_focused()
            page.locator('#sceneUpAxis').press('ArrowDown')
            expect(camera).to_have_attribute('data-position', live_position)
            page.locator('#sample-scene').click()
            expect(page.locator('#selectedTask')).to_have_text('Inspection Lab', timeout=15000)
            expect(phase).to_have_text('Live')
            expect(page.locator('#gimbalToggle')).to_have_text('Gimbal off')
            expect(camera).to_have_attribute('data-pitch', '0')
            expect(page.locator('#reconstructionView')).to_be_hidden()
            page.locator('#spatialLoad').set_input_files(WORKBENCH / 'examples' / 'inspection-lab-flight.json')
            expect(page.locator('#spatialStatus')).to_contain_text('Replay loaded')
            expect(phase).to_have_text('Replay')
            expect(page.locator('#latest')).to_have_text('Last frame')
            page.locator('#latest').click()
            expect(phase).to_have_text('Replay')
            expect(page.locator('#spatialKeyboard')).to_be_disabled()
            page.set_viewport_size({'width': 390, 'height': 844})
            self.assertTrue(page.evaluate("document.documentElement.scrollWidth === innerWidth"))

    def test_external_mode_keeps_the_scene_and_rejects_prior_run_commands(self):
        from playwright.sync_api import expect

        with self.workbench(mode='spatial') as (page, request):
            expect(page.locator('#phase')).to_have_text('Live', timeout=15000)
            selected = page.locator('#scene').input_value()
            expect(page.get_by_role('button', name='External algorithm')).to_be_enabled()
            page.get_by_role('button', name='External algorithm').click()
            expect(page.locator('#scene')).to_have_value(selected)
            expect(page.locator('#spatialControls')).to_be_hidden()
            expect(page.locator('#spatialApi')).to_have_text('Ready for an algorithm')
            page.get_by_role('button', name='Connect your algorithm').click()
            page.get_by_text('Connection address and example commands').click()
            expect(page.locator('#bridgeEndpoint code')).to_have_text(re.compile(r'/api/flight/v1/$'))
            expect(page.get_by_label('Python flight client', exact=True)).to_have_value(re.compile(r'examples/spatial-strategy.py --url'))
            expect(page.get_by_label('Python client with a custom policy file')).to_have_value(re.compile(r'--policy examples/survey-strategy.py$'))
            expect(page.get_by_role('link', name='Flight API documentation')).to_be_visible()
            expect(page.locator('#spatialApi')).to_have_text('Ready for your program to connect', timeout=10000)
            state = request('state')
            self.assertEqual(state['controlMode'], 'external')
            strategy = request('strategy/attach', {'runId': state['runId'], 'name': 'Browser regression'})
            expect(page.locator('#spatialApi')).to_contain_text('Algorithm connected · Browser regression')
            expect(page.locator('#algorithmSummary')).to_contain_text('Waiting for the first viewpoint')
            expect(page.get_by_role('button', name='Run example algorithm')).to_be_disabled()
            state = request('state')
            command = {
                'runId': state['runId'], 'observationId': state['observationId'],
                **{field: state['pose'][field] for field in ('position', 'bodyYaw', 'cameraYaw', 'cameraPitch')},
                'strategyId': strategy['id'], 'strategyToken': strategy['strategyToken'],
            }
            command['cameraYaw'] = .4
            camera = page.locator('#cameraViewer')
            heading = camera.get_attribute('data-heading')
            response = request('commands', command)
            self.assertEqual(response['status'], 'queued')
            expect(camera).not_to_have_attribute('data-heading', heading)
            expect(page.locator('#phase')).to_have_text('Live')
            request('strategy/release', {field: command[field] for field in ('runId', 'strategyId', 'strategyToken')})
            expect(page.get_by_role('button', name='Replay this algorithm flight')).to_be_enabled()
            page.get_by_role('button', name='Free flight').click()
            expect(page.locator('#phase')).to_have_text('Live')
            expect(page.locator('#scene')).to_have_value(selected)
            expect(page.locator('#spatialControls')).to_be_visible()
            page.get_by_role('button', name='External algorithm').click()
            page.locator('#connectAlgorithm').click()
            expect(page.locator('#spatialApi')).to_have_text('Ready for your program to connect', timeout=10000)
            self.assertNotEqual(request('state')['runId'], command['runId'])
            with self.assertRaises(HTTPError) as stale_command:
                request('commands', command)
            self.assertEqual(stale_command.exception.code, 409)

    def test_browser_example_sends_real_viewpoints_and_can_replay_from_the_top_action(self):
        from playwright.sync_api import expect

        with self.workbench() as (page, request):
            expect(page.locator('#phase')).to_have_text('Live', timeout=20000)
            expect(page.get_by_role('button', name='External algorithm')).to_have_attribute('aria-pressed', 'true')
            example = page.get_by_role('button', name='Run example algorithm')
            replay_button = page.get_by_role('button', name='Replay this algorithm flight')
            surface = page.locator('#observedView')
            initial_faces = int(surface.get_attribute('data-rgbd-faces'))
            self.assertGreater(initial_faces, 0)
            page.get_by_role('button', name='Preview next waypoint').click()
            expect(page.locator('#waypointStatus')).to_contain_text('Waypoint 1')
            expect(example).to_be_visible()
            expect(page.get_by_role('button', name='Connect your algorithm')).to_be_visible()
            expect(page.get_by_role('button', name='Import your scene')).to_be_visible()
            expect(replay_button).to_be_disabled()
            protocol = []
            page.on('response', lambda response: protocol.append((response.url, response.status))
                    if '/api/flight/v1/' in response.url and response.request.method == 'POST' else None)
            example.click()
            expect(page.locator('#spatialApi')).to_have_text('Example flight complete', timeout=45000)
            expect(page.locator('#algorithmSummary')).to_contain_text('6 viewpoints recorded')
            expect(replay_button).to_be_enabled()
            endpoints = [(url.split('/api/flight/v1/')[1], status) for url, status in protocol]
            self.assertIn(('strategy/attach', 201), endpoints)
            self.assertIn(('strategy/release', 200), endpoints)
            self.assertGreaterEqual(endpoints.count(('commands', 202)), 6)
            flight = request('replay')
            self.assertEqual(len(flight['segments']), 6)
            self.assertGreater(int(surface.get_attribute('data-rgbd-faces')), initial_faces)
            expect(surface).to_have_attribute('data-rgbd-frames', '7')
            self.assertEqual(sum(record['source'] == 'model' and record['status'] == 'arrived'
                                 for record in flight['commandHistory']), 6)
            self.assertTrue(any(
                segment['from']['position'] != segment['to']['position'] and
                segment['from']['cameraPitch'] != segment['to']['cameraPitch'] and
                segment['from']['cameraYaw'] != segment['to']['cameraYaw']
                for segment in flight['segments']
            ))
            slider = page.locator('#scrubber')
            end = float(slider.get_attribute('max'))
            replay_button.click()
            expect(page.locator('#phase')).to_have_text('Replay')
            self.assertLess(float(slider.input_value()), end)
            expect(page.locator('#play')).to_have_text('Pause replay')
            expect(page.locator('#play')).to_have_text('Play replay', timeout=15000)
            self.assertAlmostEqual(float(slider.input_value()), end, places=8)
            slider.press('Home')
            expect(surface).to_have_attribute('data-rgbd-faces', str(initial_faces))
            expect(surface).to_have_attribute('data-rgbd-frames', '1')
            page.locator('#latest').click()
            strategy = request('strategy/attach', {'runId': flight['runId'], 'name': 'Follow-up controller'})
            expect(page.locator('#spatialApi')).to_have_text('Algorithm connected · Follow-up controller')
            expect(page.locator('#algorithmSummary')).to_contain_text('Waiting for the first viewpoint')
            expect(replay_button).to_be_disabled()
            request('strategy/release', {
                'runId': flight['runId'], 'strategyId': strategy['id'], 'strategyToken': strategy['strategyToken'],
            })
            expect(replay_button).to_be_enabled()

    def test_bare_url_opens_3d_catalog_default_and_lists_other_scenes(self):
        from playwright.sync_api import expect

        sample = WORKBENCH / 'examples' / 'inspection-lab.glb'
        catalog = SceneCatalog((
            SceneAsset('catalog-lab', 'Catalog Lab', 'Local scene library', 'Y', sample, None, {}),
            SceneAsset('catalog-second', 'Second room', 'Local scene library', 'Y', sample, None, {}),
        ), 'catalog-lab')
        with self.workbench(catalog) as (page, _):
            expect(page.locator('#phase')).to_have_text('Live', timeout=25000)
            expect(page.get_by_role('button', name='External algorithm')).to_have_attribute('aria-pressed', 'true')
            expect(page.locator('#scene')).to_have_value('dataset:catalog-lab')
            expect(page.locator('#scene-source')).to_have_text('Local scene library')
            page.get_by_label('Scene', exact=True).select_option('dataset:catalog-second')
            expect(page.locator('#selectedTask')).to_have_text('Second room', timeout=20000)
            expect(page.locator('#phase')).to_have_text('Live')
            expect(page.locator('#cameraViewer')).to_have_attribute('data-position', re.compile(r'[-\d., ]+'))
