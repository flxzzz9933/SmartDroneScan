"""Example NBV policy. Load with examples/spatial-strategy.py --policy examples/look-around.py."""

import math

STRATEGY_NAME = "Look around"


def choose_viewpoints(state, turn):
    """Try a short move along the viewing direction, then a turn in place."""
    pose = state["pose"]
    position = pose["position"]
    camera = state["camera"]
    depth = camera["depth"]

    # A small gain means the last view mostly repeated known surfaces.
    turn_degrees = 75 if state["metrics"]["newVoxels"] < 70 else 35
    yaw = pose["bodyYaw"] + math.radians(turn_degrees)
    angles = {"bodyYaw": math.atan2(math.sin(yaw), math.cos(yaw))}

    # Alternate between looking down and up, if the camera can move independently.
    even_turn = turn % 2 == 0
    if state["gimbalEnabled"]:
        angles["cameraYaw"] = math.radians(20 if even_turn else -15)
        angles["cameraPitch"] = math.radians(-22 if even_turn else 8)

    # Use one central ray as a hint. The simulator checks the whole flight path.
    center = (depth["height"] // 2) * depth["width"] + depth["width"] // 2
    distance = depth["values"][center] or 0
    step = min(0.45, max(0, distance - 0.55))
    forward = camera["forward"]
    target = {
        "x": position["x"] + step * forward["x"],
        "y": position["y"] + (0.12 if even_turn else -0.12),
        "z": position["z"] + step * forward["z"],
    }
    yield {"position": target, **angles}

    # The client asks for this fallback only if the first candidate is rejected.
    yield {"position": position, **angles}
