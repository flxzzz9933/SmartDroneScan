"""Independent in-place panorama policy for the external flight transport."""

import math


STRATEGY_NAME = 'Panoramic survey'


def choose_viewpoints(state, turn):
    """Acquire independent headings at one position without relying on scene geometry or depth."""
    pose = state['pose']
    heading = pose['bodyYaw'] + math.pi / 4
    yield {
        'runId': state['runId'],
        'observationId': state['observationId'],
        'position': pose['position'],
        'bodyYaw': math.atan2(math.sin(heading), math.cos(heading)),
        'cameraYaw': 0,
        'cameraPitch': 0 if state.get('gimbalEnabled') is False else (.18 if turn % 2 else -.18),
    }
