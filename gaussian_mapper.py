"""Small CPU RGB-D Gaussian mapper for the workbench's calibrated flight frames.

Depth anchors surface-aligned 3D Gaussians. Cache their projected footprints and
differentiate front-to-back compositing to fit shared RGB and opacity across
views. The loss is training RGB MSE at valid depth pixels, not scene coverage.
"""

import base64
from dataclasses import dataclass
from io import BytesIO
from math import log10
import struct
import zlib

import numpy as np
from PIL import Image


_BACKGROUND = np.array([.035, .06, .095], np.float32)
_THICKNESS = .35
_LAYERS = 24
_STEPS = 10


def _require(condition, message):
    if not condition:
        raise ValueError(message)


def _number(value):
    return type(value) in (int, float) and abs(value) <= 1e5


def _rgb(url, size):
    prefix = 'data:image/png;base64,'
    _require(isinstance(url, str) and len(url) <= 512 * 1024 and url.startswith(prefix),
             'Expected a PNG data URL up to 512 KiB.')
    raw = base64.b64decode(url[len(prefix):], validate=True)
    _require(raw.startswith(b'\x89PNG\r\n\x1a\n' + struct.pack('>I4sII', 13, b'IHDR', 320, 180))
             and raw.endswith(b'\x00\x00\x00\x00IEND\xaeB\x60\x82'), 'Expected a complete 320 by 180 PNG.')
    try:
        with Image.open(BytesIO(raw), formats=['PNG']) as image:
            image.verify()
        with Image.open(BytesIO(raw), formats=['PNG']) as image:
            _require(image.mode in ('RGB', 'RGBA') and not image.is_animated, 'Expected a single RGB frame.')
            pixels = image.convert('RGB').resize(size, Image.Resampling.BOX)
            return np.asarray(pixels, np.float32).reshape(-1, 3) / 255
    except (OSError, SyntaxError, struct.error, EOFError, zlib.error, OverflowError) as error:
        raise ValueError('Unreadable PNG frame.') from error


def _calibration(data, sizes):
    _require(isinstance(data, dict), 'Missing camera intrinsics.')
    w, h = data.get('width'), data.get('height')
    _require(type(w) is int and type(h) is int and (w, h) in sizes, 'Unsupported image dimensions.')
    f = w / (2 * np.tan(np.deg2rad(37)))
    for key, expected in zip(('fx', 'fy', 'cx', 'cy'), (f, f, (w - 1) / 2, (h - 1) / 2)):
        _require(_number(data.get(key)) and abs(data[key] - expected) < .001, 'Invalid flight calibration.')
    return w, h, float(f)


@dataclass
class _View:
    origin: np.ndarray
    basis: np.ndarray
    width: int
    height: int
    focal: float
    depth: np.ndarray
    rgb: np.ndarray


def _view(frame):
    _require(isinstance(frame, dict) and type(frame.get('observationId')) is int
             and 0 <= frame['observationId'] < 2**53, 'Expected a flight observation ID.')
    camera = frame.get('camera')
    _require(isinstance(camera, dict), 'Missing camera.')

    def vector(key):
        data = camera.get(key)
        _require(isinstance(data, dict) and all(_number(data.get(k)) for k in 'xyz'), 'Invalid camera vector.')
        return np.array([data[k] for k in 'xyz'])

    origin = vector('position')
    basis = np.array([vector('right'), -vector('up'), vector('forward')])
    _require(np.allclose(basis @ basis.T, np.eye(3), atol=1e-5) and np.linalg.det(basis) > 0,
             'Expected orthonormal flight camera axes.')
    _calibration(camera.get('intrinsics'), [(320, 180)])
    depth = camera.get('depth')
    w, h, focal = _calibration(depth, [(16, 9), (32, 18), (96, 54)])
    _require(depth.get('convention') == 'optical-z' and depth.get('units') == 'meters'
             and depth.get('maxDepth') == 12, 'Expected flight optical-z depth in meters.')
    values = depth.get('values')
    _require(isinstance(values, list) and len(values) == w * h and
             all(d is None or (_number(d) and .001 <= d <= 12) for d in values), 'Invalid depth samples.')
    z = np.array([d or 0 for d in values], np.float64)
    return _View(origin, basis, w, h, focal, z, _rgb(camera.get('rgbDataUrl'), (w, h)))


def _seeds(view):
    pixels = np.flatnonzero(view.depth)
    y, x = np.divmod(pixels, view.width)
    z = view.depth[pixels]
    spacing = z / view.focal
    offsets = np.column_stack(((x - (view.width - 1) / 2) * spacing,
                               (y - (view.height - 1) / 2) * spacing, z))
    # Estimate a tangent plane only within continuous depth neighborhoods.
    grid = np.zeros((view.height, view.width, 3))
    grid[y, x] = offsets
    dy, dx = np.gradient(grid, axis=(0, 1))
    normal = np.cross(dx[y, x], dy[y, x]) @ view.basis
    length = np.linalg.norm(normal, axis=1)
    depth = np.pad(grid[:, :, 2], 1, mode='edge')
    jump = np.maximum.reduce([abs(depth[y + j, x + i] - z)
                              for j, i in ((1, 0), (1, 2), (0, 1), (2, 1))])
    reliable = (jump < 2 * spacing) & (length > 1e-12)
    normal[~reliable] = 0
    normal[reliable] /= length[reliable, None]
    normal[normal[:, 2] < 0] *= -1
    return np.column_stack((view.origin + offsets @ view.basis, .72 * spacing, view.rgb[pixels], normal))



def _footprints(view, centers, scales, normals):
    """Approximate each ray with the nearest 24 hits in a 7x7 stencil."""
    x, y, z = ((centers - view.origin) @ view.basis.T).T
    ids = np.flatnonzero(z > .0005)
    ids = ids[np.argsort(z[ids], kind='stable')]
    u, v = x[ids] / z[ids], y[ids] / z[ids]
    px = u * view.focal + (view.width - 1) / 2
    py = v * view.focal + (view.height - 1) / 2
    visible = (px > -4) & (py > -4) & (px < view.width + 3) & (py < view.height + 3)
    ids, u, v, px, py = (a[visible] for a in (ids, u, v, px, py))

    # Project s²(I - (1 - thickness²) n nᵀ) through the pinhole Jacobian.
    # A zero normal recovers an isotropic footprint.
    nx, ny, nz = (normals[ids] @ view.basis.T).T
    tx, ty = nx - u*nz, ny - v*nz
    shrink = 1 - _THICKNESS**2
    variance = (scales[ids] * view.focal / z[ids]) ** 2
    a = variance * (1 + u*u - shrink*tx*tx) + .20
    b = variance * (u*v - shrink*tx*ty)
    c = variance * (1 + v*v - shrink*ty*ty) + .20
    determinant = a*c - b*b
    rows = np.cumsum(view.depth > 0) - 1
    shape = (np.count_nonzero(view.depth), _LAYERS)
    indices = np.zeros(shape, np.int32)
    weights = np.zeros(shape, np.float32)
    counts = np.zeros(shape[0], np.int32)
    oy, ox = np.mgrid[-3:4, -3:4].reshape(2, -1)
    for start in range(0, len(ids), 4096):
        chunk = slice(start, start + 4096)
        ix = np.rint(px[chunk, None]).astype(int) + ox
        iy = np.rint(py[chunk, None]).astype(int) + oy
        source, offset = np.nonzero((ix >= 0) & (ix < view.width) & (iy >= 0) & (iy < view.height))
        ix, iy = ix[source, offset], iy[source, offset]
        source += start
        pixel = iy * view.width + ix
        dx, dy = ix - px[source], iy - py[source]
        radius = (c[source]*dx*dx - 2*b[source]*dx*dy + a[source]*dy*dy) / determinant[source]
        hit = (radius <= 9) & (view.depth[pixel] > 0) & (counts[rows[pixel]] < _LAYERS)
        row = rows[pixel[hit]]
        if not len(row):
            continue
        # Stable grouping preserves front-to-back order within each pixel.
        order = np.argsort(row, kind='stable')
        row = row[order]
        n = np.bincount(row, minlength=len(counts))
        layer = counts[row] + np.arange(len(row)) - (n.cumsum() - n)[row]
        counts += n
        keep = layer < _LAYERS
        dest = row[keep], layer[keep]
        indices[dest] = ids[source[hit][order[keep]]]
        weights[dest] = np.exp(-.5 * radius[hit][order[keep]])
    return indices, weights, view.rgb[view.depth > 0]


def _loss_gradient(params, rays, *, backward=True):
    """Differentiate RGB MSE with respect to color and peak alpha."""
    ids, kernels, target = rays
    alpha = kernels * params[ids, 3]
    through = np.cumprod(1 - alpha, axis=1)
    before = np.ones_like(through)
    before[:, 1:] = through[:, :-1]
    weight = before * alpha
    gradient = np.zeros_like(params) if backward else None
    loss = 0.
    for channel in range(3):
        color = params[ids, channel]
        contribution = weight * color
        predicted = contribution.sum(1) + through[:, -1] * _BACKGROUND[channel]
        error = predicted - target[:, channel]
        loss += float(np.sum(error**2, dtype=np.float64))
        if not backward:
            continue
        gradient[:, channel] = np.bincount(ids.ravel(), (2 * error[:, None] * weight).ravel(),
                                           minlength=len(params))
        # Raising alpha adds local light and attenuates every later contribution.
        tail = predicted[:, None] - contribution.cumsum(1)
        derivative = kernels * (before * color - tail / (1 - alpha))
        gradient[:, 3] += np.bincount(ids.ravel(), (2 * error[:, None] * derivative).ravel(),
                                      minlength=len(params))
    return loss / target.size, gradient / target.size if backward else None


def _ply(centers, scales, normals, params):
    fields = 'x y z f_dc_0 f_dc_1 f_dc_2 opacity scale_0 scale_1 scale_2 rot_0 rot_1 rot_2 rot_3'
    header = f'ply\nformat binary_little_endian 1.0\nelement vertex {len(centers)}\n'
    header += ''.join(f'property float {key}\n' for key in fields.split()) + 'end_header\n'
    data = np.zeros((len(centers), 14), '<f4')
    data[:, :3] = centers
    data[:, 3:6] = (params[:, :3] - .5) / .28209479177387814
    data[:, 6] = np.log(params[:, 3] / (1 - params[:, 3]))
    data[:, 7:10] = np.log(scales[:, None])
    data[np.any(normals, axis=1), 9] += np.log(_THICKNESS)
    # Unit quaternion wxyz rotating the local short axis +Z to the normal.
    data[:, 10] = 1 + normals[:, 2]
    data[:, 11] = -normals[:, 1]
    data[:, 12] = normals[:, 0]
    data[:, 10:] /= np.linalg.norm(data[:, 10:], axis=1, keepdims=True)
    return header.encode('ascii') + data.tobytes()


def fit(frames, *, holdout=None):
    """Return Y-up Gaussian PLY bytes and training diagnostics. No scene access."""
    _require(isinstance(frames, list) and 1 <= len(frames) <= 13, 'Provide 1 to 13 flight observations.')
    views = [_view(frame) for frame in frames]
    if holdout is not None:
        evaluation = _view(holdout)
        _require(all(f['observationId'] != holdout['observationId'] for f in frames),
                 'Held-out observation must be excluded from training.')
        _require(evaluation.depth.any(), 'No valid depth pixels in held-out observation.')
    views = [v for v in views if v.depth.any()]
    _require(views, 'No usable depth measurements.')
    seeds = np.concatenate([_seeds(v) for v in views])
    # Repeated captures should not make a stationary surface more opaque.
    _, unique = np.unique(seeds[:, :3].round(4), axis=0, return_index=True)
    unique.sort()
    centers, scales = seeds[unique, :3], seeds[unique, 3]
    params = np.full((len(unique), 4), .70, np.float32)
    params[:, :3] = seeds[unique, 4:7]
    initial_params = params.copy()
    normals = seeds[unique, 7:]
    rays = tuple(np.concatenate(parts) for parts in zip(*(_footprints(v, centers, scales, normals) for v in views)))
    first, second = np.zeros_like(params), np.zeros_like(params)
    best = float('inf')
    for step in range(_STEPS + 1):
        loss, gradient = _loss_gradient(params, rays)
        if step == 0:
            initial = loss
        if loss < best:
            best, fitted = loss, params.copy()
        if step == _STEPS:
            break
        # Projected Adam, with a decreasing step near the end of this short fit.
        first = .9 * first + .1 * gradient
        second = .999 * second + .001 * gradient**2
        rate = min(.035, initial**.5 * .5) * (1 - step / _STEPS)
        rate *= np.sqrt(1 - .999**(step + 1)) / (1 - .9**(step + 1))
        params -= rate * first / (np.sqrt(second) + 1e-10)
        np.clip(params[:, :3], 0, 1, out=params[:, :3])
        np.clip(params[:, 3], .01, .99, out=params[:, 3])
    report = {
        'gaussians': len(centers), 'iterations': _STEPS, 'initialLoss': initial, 'finalLoss': best,
        'trainingPixels': len(rays[0]), 'trainingViews': len(views),
    }
    if holdout is not None:
        # Evaluate only after checkpoint selection. Depth supplies a validity
        # mask only. Rays missing the fitted map still see the background.
        test_rays = _footprints(evaluation, centers, scales, normals)
        before, _ = _loss_gradient(initial_params, test_rays, backward=False)
        after, _ = _loss_gradient(fitted, test_rays, backward=False)
        report['heldOut'] = {
            'observationId': holdout['observationId'], 'pixels': len(test_rays[0]),
            'initialLoss': before, 'finalLoss': after, 'psnrDb': -10 * log10(after) if after else None,
        }
    return _ply(centers, scales, normals, fitted), report
