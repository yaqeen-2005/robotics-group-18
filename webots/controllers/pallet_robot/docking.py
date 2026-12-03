"""Visual servo for paired Webots station markers in chassis axes."""
import math


# Match the dock camera pose in PalletRobot.proto and the marker offsets in build_final_world.py.
DOCK_CAMERA_X = .48
DOCK_CAMERA_PITCH = .18
COARSE_STANDOFF = .70
NEAR_STANDOFF = .95


def _pair_offset(marks, centre_offset):
    if len(marks) != 2:
        return None
    left, right = marks["L"], marks["R"]
    dx, dy = left[0]-right[0], left[1]-right[1]
    yaw = math.atan2(-dx, dy)
    x = (left[0]+right[0])/2 - centre_offset*math.cos(yaw)
    y = (left[1]+right[1])/2 - centre_offset*math.sin(yaw)
    return x, y, yaw


def _station_offsets(camera, station):
    coarse, near = {}, {}
    c, s = math.cos(DOCK_CAMERA_PITCH), math.sin(DOCK_CAMERA_PITCH)
    for obj in camera.getRecognitionObjects():
        label = obj.getModel()
        if isinstance(label, bytes):
            label = label.decode()
        if label in (station+"_L", station+"_R"):
            pair = coarse
        elif label in (station+"_NEAR_L", station+"_NEAR_R"):
            pair = near
        else:
            continue
        x, y, z = obj.getPosition()
        pair[label[-1]] = (DOCK_CAMERA_X+c*x-s*z, y)
    return _pair_offset(near, NEAR_STANDOFF), _pair_offset(coarse, COARSE_STANDOFF)


def station_offset(camera, station):
    near, coarse = _station_offsets(camera, station)
    return near if near is not None else coarse


def dock_command(camera, station):
    near, coarse = _station_offsets(camera, station)
    offset = near if near is not None else coarse
    if offset is None or (near is None and math.hypot(*offset[:2]) < 1.25):
        # High markers are for approach only. Final docking requires both low markers.
        return 0., .35, False
    x, y, yaw = offset
    dist = math.hypot(x,y)
    if dist < .022:
        if abs(yaw)<.028:
            return 0.,0.,True
        return 0.,max(-.28,min(.28,1.8*yaw)),False
    # Follow the centreline ahead of the chassis before entering the narrow rails.
    along = x*math.cos(yaw) + y*math.sin(yaw)
    lead = max(0., along-.65)
    bearing = math.atan2(y-lead*math.sin(yaw),x-lead*math.cos(yaw))
    speed = min(.30,.8*dist)*max(0.,math.cos(bearing)) if abs(bearing)<.45 else 0.
    spin = max(-.38,min(.38,2.8*bearing-.7*yaw))
    return speed,spin,False
