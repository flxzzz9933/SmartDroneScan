"""A depth-based baseline with no gimbal commands or privileged map access."""

import math


STRATEGY_NAME = 'Depth frontier · body only'


def choose_viewpoints(state, turn):
    """Steer toward open depth sectors. Look elsewhere after a low-gain observation."""
    pose, camera = state['pose'], state['camera']
    origin, depth = pose['position'], camera['depth']
    metrics = state.get('metrics') or {}
    # Avoid continuing down the same corridor after an uninformative view.
    few_new = metrics.get('newVoxels', 100) < max(8, metrics.get('depthHits', 0) * .2)
    width, height = depth['width'], depth['height']
    candidates = []
    for x in range(1, width - 1, 2):
        y = height // 2
        patch = [depth['values'][row * width + col]
                 for row in range(y - 1, y + 2) for col in range(x - 1, x + 2)]
        known = [d for d in patch if d is not None]
        if len(known) < 5:
            continue
        offset = (x - depth['cx']) / depth['fx']
        dx, dz = [camera['forward'][a] + offset * camera['right'][a] for a in 'xz']
        heading = math.atan2(dz, dx)
        clearance = min(known) - state['scene']['bodyRadius'] - .13
        if clearance > .15:
            candidates.append((min(2.5, clearance) - .2 * abs(offset), heading, min(.48, clearance)))
    yaw = pose['bodyYaw'] + math.radians(68)
    scan = {'position': origin, 'bodyYaw': math.atan2(math.sin(yaw), math.cos(yaw))}
    if few_new:
        yield scan
    for _, heading, length in sorted(candidates, reverse=True)[:3]:
        yield {'bodyYaw': heading, 'position': {
            'x': origin['x'] + length * math.cos(heading),
            'y': origin['y'],
            'z': origin['z'] + length * math.sin(heading),
        }}
    if not few_new:
        yield scan
