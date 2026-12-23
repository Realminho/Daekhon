"""Fresh Adapter VDA5050 location for charge decisions, never current_station."""
from collections.abc import Mapping
import math
import time


def bind_adapter_vda_position(adapter, vehicle):
    """Read the same state/lastNodeId that the Adapter publishes to VDA."""
    version = None
    updated_at = 0.0

    def provider():
        nonlocal version, updated_at
        state = getattr(adapter, 'state', None)
        if state is None:
            return None
        current_version = (id(state), getattr(adapter, 'state_header_id', None))
        if current_version != version:
            version, updated_at = current_version, time.monotonic()
        pose = getattr(state, 'agv_position', None)
        return {
            'last_node_id': str(getattr(state, 'last_node_id', '') or '').strip(),
            'x': getattr(pose, 'x', None), 'y': getattr(pose, 'y', None),
            'theta': getattr(pose, 'theta', None),
            'position_initialized': bool(getattr(pose, 'position_initialized', False))
                                     and bool(getattr(vehicle, '_location_known', False)),
            'updated_at_mono': updated_at,
            'driving': bool(getattr(state, 'driving', False)),
            'map_id': str(getattr(pose, 'map_id', '') or ''),
        }

    vehicle._vda_position_provider = provider


def state_sample(vehicle):
    """Fresh published VDA node/driving state, even before pose initialization.

    Node identity is already supplied by VDA; direct charging at that node
    must not require a previous charging session or a measured dock anchor.
    """
    provider = getattr(vehicle, '_vda_position_provider', None)
    if not callable(provider):
        return None
    try:
        sample = provider()
        if not isinstance(sample, Mapping):
            return None
        age = time.monotonic() - float(sample['updated_at_mono'])
        if not 0.0 <= age <= 3.0:
            return None
        return dict(sample, source='VDA5050', age_s=age)
    except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
        return None


def location(vehicle, *, sample=None):
    sample = state_sample(vehicle) if sample is None else sample
    if sample is None or not sample.get('position_initialized'):
        return None
    try:
        pose = (float(vehicle.position_to_native(float(sample['x']))),
                float(vehicle.position_to_native(float(sample['y']))),
                float(vehicle.angle_to_native(float(sample['theta']))))
        if not all(math.isfinite(value) for value in pose):
            return None
        return dict(sample, pose_native=pose)
    except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
        return None


def mapped_pose(vehicle, point):
    nodes = getattr(vehicle, '_map_nodes', {})
    node = nodes.get(point) if isinstance(nodes, Mapping) else None
    try:
        if isinstance(node, (tuple, list)) and len(node) >= 3:
            values = (vehicle.position_to_native(float(node[0])),
                      vehicle.position_to_native(float(node[1])),
                      vehicle.angle_to_native(float(node[2])))
            if all(math.isfinite(value) for value in values):
                return values
        raw = getattr(vehicle, '_map_raw', {})
        for item in raw.get('advancedPointList', []) if isinstance(raw, Mapping) else []:
            if isinstance(item, Mapping) and str(item.get('instanceName', '')).strip() == point:
                values = (float(item['pos']['x']), float(item['pos']['y']), float(item.get('dir', 0.)))
                if all(math.isfinite(value) for value in values):
                    return values
    except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
        pass
    return None


def point_match(vehicle, point, distance_mm=75., angle_deg=5.):
    sample = location(vehicle)
    if sample is None:
        return False, 'VDA_POSITION_UNAVAILABLE', None
    if sample.get('driving'):
        return False, 'VDA_MOVING', None
    target = mapped_pose(vehicle, point)
    error = None
    if target is not None:
        current = sample['pose_native']
        error = (math.hypot(current[0]-target[0], current[1]-target[1])*1000.,
                 abs(math.degrees((current[2]-target[2]+math.pi) % (2*math.pi)-math.pi)))
    node = sample['last_node_id']
    if node:
        return node == point, 'VDA_LAST_NODE', error
    return (bool(error is not None and error[0] <= distance_mm and error[1] <= angle_deg),
            'VDA_AGV_POSITION', error)
