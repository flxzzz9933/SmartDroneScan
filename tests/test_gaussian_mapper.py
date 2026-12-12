import base64
from io import BytesIO
import json
import math
import unittest

from flight_bridge import check_gaussian_header

try:
    import numpy as np
    from PIL import Image
except ImportError:
    np = None
else:
    from gaussian_mapper import fit, _loss_gradient


def _intrinsics(w, h):
    focal = w / (2 * math.tan(math.radians(37)))
    return dict(width=w, height=h, fx=focal, fy=focal, cx=(w - 1) / 2, cy=(h - 1) / 2)


def frame(w=16, h=9, index=0):
    image = BytesIO()
    Image.new('RGB', (320, 180), (140, 80, 30)).save(image, format='PNG')
    depth = dict(_intrinsics(w, h), values=[2.] * (w * h), convention='optical-z', units='meters', maxDepth=12)
    return dict(observationId=index, camera=dict(
        position=dict(x=1, y=2, z=3 + index * .03), forward=dict(x=1, y=0, z=0),
        up=dict(x=0, y=1, z=0), right=dict(x=0, y=0, z=1), intrinsics=_intrinsics(320, 180),
        depth=depth, rgbDataUrl='data:image/png;base64,' + base64.b64encode(image.getvalue()).decode()))


def textured_frame(index, w=32, h=18):
    sample = frame(w, h, index)
    camera = sample['camera']
    # Two independently textured fronto-parallel planes at optical z = 2, 4.
    def planes(width, height):
        y, x = np.mgrid[:height, :width]
        u = (x - (width - 1) / 2) / _intrinsics(width, height)['fx']
        v = (y - (height - 1) / 2) / _intrinsics(width, height)['fy']
        offset = camera['position']['z'] - 3
        z = np.where(2 * u + offset < 0, 2, 4)
        return z, u * z + offset, v * z

    camera['depth']['values'] = planes(w, h)[0].ravel().tolist()
    z, x, y = planes(320, 180)
    rgb = np.stack((z * 60, 125 + 100 * np.cos(6 * x), 125 + 100 * np.sin(6 * y)), axis=2)
    image = BytesIO()
    Image.fromarray(rgb.astype('uint8')).save(image, format='PNG')
    camera['rgbDataUrl'] = 'data:image/png;base64,' + base64.b64encode(image.getvalue()).decode()
    return sample


@unittest.skipIf(np is None, 'Install requirements-3dgs.txt for the optional mapper.')
class MapperTests(unittest.TestCase):
    def test_multiview_optimization_and_y_up_ply(self):
        ply, report = fit([frame(), frame(index=1)])
        json.dumps(report, allow_nan=False)
        self.assertLess(report['finalLoss'], report['initialLoss'] * .75)
        self.assertEqual(report['trainingPixels'], 288)
        check_gaussian_header(BytesIO(ply))
        vertices = np.frombuffer(ply.split(b'end_header\n', 1)[1], '<f4').reshape(-1, 14)
        self.assertEqual(len(vertices), report['gaussians'])
        self.assertTrue(np.isfinite(vertices).all())
        np.testing.assert_allclose(vertices[:, 0], 3)
        spacing = 2 / _intrinsics(16, 9)['fx']
        self.assertAlmostEqual(float(vertices[:, 1].max()), 2 + 4 * spacing, places=5)
        self.assertAlmostEqual(float(vertices[:, 2].min()), 3 - 7.5 * spacing, places=5)
        self.assertTrue(np.all(vertices[:, 9] < vertices[:, 7]))
        np.testing.assert_allclose(vertices[:, 10:14], np.tile([.5**.5, 0, .5**.5, 0], (len(vertices), 1)), atol=1e-6)
        self.assertGreater(float(np.std(vertices[:, 6])), .001)
        self.assertGreater(float(np.std(vertices[:, 3])), .001)

    def test_sparse_dense_camera_keeps_missing_depth_empty(self):
        sample = frame(96, 54)
        depth = sample['camera']['depth']
        depth['values'] = [None] * (96 * 54)
        depth['values'][0] = 1.5
        ply, report = fit([sample, sample])
        self.assertEqual(report['gaussians'], 1)
        vertex = np.frombuffer(ply[-56:], '<f4')
        np.testing.assert_allclose(vertex[7:10], vertex[7])
        np.testing.assert_allclose(vertex[10:14], [1, 0, 0, 0])
        self.assertLess(report['finalLoss'], report['initialLoss'])

    def test_alpha_compositing_gradient_matches_finite_differences(self):
        params = np.array([[.9, .1, .2, .7], [.1, .2, .8, .65]])
        rays = (np.array([[0, 1], [1, 0]]), np.array([[1., .8], [.3, .5]]),
                np.array([[.7, .1, .3], [.4, .3, .6]]))
        _, gradient = _loss_gradient(params, rays)
        for index in np.ndindex(params.shape):
            delta = np.zeros_like(params)
            delta[index] = 1e-5
            plus = _loss_gradient(params + delta, rays)[0]
            minus = _loss_gradient(params - delta, rays)[0]
            self.assertAlmostEqual(gradient[index], (plus - minus) / 2e-5, places=7)

    def test_textured_depth_boundary(self):
        ply, report = fit([textured_frame(i) for i in range(4)])
        self.assertLess(report['finalLoss'], .8 * report['initialLoss'])
        vertices = np.frombuffer(ply.split(b'end_header\n', 1)[1], '<f4').reshape(-1, 14)
        np.testing.assert_array_equal(np.unique(vertices[:, 0]), [3., 5.])
        self.assertTrue(np.any(vertices[:, 9] == vertices[:, 7]))
        self.assertTrue(np.any(vertices[:, 9] < vertices[:, 7]))

    def test_holdout_does_not_affect_fitting_or_selection(self):
        train = [textured_frame(0), textured_frame(1)]
        expected, training = fit(train)
        test = textured_frame(2)
        ply, report = fit(train, holdout=test)
        held = report.pop('heldOut')
        self.assertEqual((ply, report), (expected, training))
        self.assertEqual((held['observationId'], held['pixels']), (2, 32 * 18))
        self.assertAlmostEqual(held['psnrDb'], -10 * math.log10(held['finalLoss']))
        test['camera']['rgbDataUrl'] = frame()['camera']['rgbDataUrl']
        ply, report = fit(train, holdout=test)
        changed = report.pop('heldOut')
        self.assertEqual((ply, report), (expected, training))
        self.assertNotEqual(changed['finalLoss'], held['finalLoss'])
        with self.assertRaises(ValueError):
            fit(train, holdout=train[0])

    def test_holdout_counts_uncovered_pixels_and_ignores_missing_depth(self):
        test = frame(index=1)
        test['camera']['position']['x'] = 10
        test['camera']['depth']['values'][0] = None
        _, report = fit([frame()], holdout=test)
        held = report['heldOut']
        self.assertEqual(held['pixels'], 143)
        background = np.array([.035, .06, .095])
        target = np.array([140, 80, 30]) / 255
        self.assertAlmostEqual(held['finalLoss'], np.mean((target - background)**2))
        self.assertEqual(held['initialLoss'], held['finalLoss'])
        test['camera']['depth']['values'] = [None] * 144
        with self.assertRaises(ValueError):
            fit([frame()], holdout=test)

    def test_bad_frames(self):
        for field, value in [('position', {'x': True, 'y': 1, 'z': 0}), ('right', dict(x=0, y=0, z=-1)),
                             ('intrinsics', {}), ('depth', None), ('rgbDataUrl', 'data:image/png;base64,broken!'),
                             ('rgbDataUrl', 'data:image/png;base64,' + 'A' * 524288)]:
            sample = frame()
            sample['camera'][field] = value
            with self.subTest(field=field), self.assertRaises(ValueError):
                fit([sample])
        for values in [[None]*144, [float('nan')]*144, [2]*145, [13]*144, [True]*144]:
            sample = frame()
            sample['camera']['depth']['values'] = values
            with self.assertRaises(ValueError):
                fit([sample])
        sample = frame()
        sample['camera']['rgbDataUrl'] = sample['camera']['rgbDataUrl'][:-8]
        with self.assertRaises(ValueError):
            fit([sample])
        for batch in [None, [], [frame()] * 14, [1]]:
            with self.assertRaises(ValueError):
                fit(batch)
