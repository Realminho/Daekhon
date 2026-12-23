"""Direct charging at the configured VDA point, independent of approach LM."""
import math

from .vda_position import location, mapped_pose, state_sample


def match(manager):
    """Use one fresh VDA sample; never substitute controller current_station.

    A direct-CP start owns the stationary position until an explicit departure
    or measured movement. Missing/changing lastNodeId alone cannot turn a
    pending manual START into a new camera approach to the landmark.
    """
    vehicle, config = manager.client, manager.config
    point = str(config.charge_cp or '').strip()
    sample = state_sample(vehicle)
    positioned = location(vehicle, sample=sample) if sample is not None else None
    held = getattr(manager, '_cp_direct_position', None)
    if held and (held['point'] != point or manager._external_departure_override
                 or manager._charger_cp_departure_requested):
        manager._cp_direct_position = held = None
    source, matched, error = 'VDA_POSITION_UNAVAILABLE', False, None
    if sample is not None:
        source = 'VDA_MOVING' if sample.get('driving') is not False else 'VDA_LAST_NODE'
        node = str(sample.get('last_node_id') or '').strip()
        target = mapped_pose(vehicle, point)
        if target is not None and positioned is not None:
            pose = positioned['pose_native']
            error = (math.hypot(pose[0]-target[0], pose[1]-target[1])*1000.,
                     abs(math.degrees((pose[2]-target[2]+math.pi) % (2*math.pi)-math.pi)))
        if sample.get('driving') is False:
            if node:
                matched = bool(point and node.casefold() == point.casefold())
                dock=getattr(vehicle,'_dock_charge_status',{}) or {}
                if (not matched and config.mode=='dock_charge' and dock.get('state')=='failed'
                        and dock.get('camera_aligned') is True
                        and dock.get('error_code') in {'CHARGING_TIMEOUT','CONTACT_PUSH_CHARGER_START_UNCONFIRMED'}
                        and error is not None and manager._robot_stopped()
                        and error[0]<=config.dock_position_tolerance_mm
                        and error[1]<=config.dock_angle_tolerance_deg):
                    matched,source=True,'VDA_CP_POSE_AFTER_CHARGE_FAILURE'
            else:
                source = 'VDA_AGV_POSITION'
                matched = bool(error is not None and error[0] <= config.dock_position_tolerance_mm
                               and error[1] <= config.dock_angle_tolerance_deg)
    # Keep the existing standalone classic mode only when no VDA provider is
    # bound. A connected Adapter always bases CP charging on its VDA state.
    elif config.mode != 'dock_charge' and not callable(getattr(vehicle, '_vda_position_provider', None)):
        source = 'CONTROLLER_LEGACY'
        matched = str(getattr(vehicle, '_station', '') or '').strip() == point
    pending = False
    if held and not matched:
        if sample is None:
            pending, source = True, 'CP_DIRECT_VDA_WAIT'
        elif sample.get('driving') or not manager._robot_stopped():
            manager._cp_direct_position = held = None
        elif positioned is None or held['pose'] is None:
            pending, source = True, 'CP_DIRECT_VDA_POSE_WAIT'
        else:
            delta = manager._pose_delta(positioned['pose_native'], held['pose'])
            departed = (delta[0] > config.dock_release_position_tolerance_mm
                        or delta[1] > config.dock_release_angle_tolerance_deg)
            if departed:
                if held.get('stamp') != sample['updated_at_mono']:
                    held['stamp'] = sample['updated_at_mono']
                    held['departed'] = held.get('departed', 0) + 1
                if held.get('departed', 0) >= 2:
                    manager._cp_direct_position = held = None
                else:
                    pending, source = True, 'CP_DIRECT_DEPARTURE_VERIFY'
            else:
                held['departed'] = 0
                if held.get('start_requested'):
                    matched, source = True, 'CP_DIRECT_STATIONARY_POSE'
                else:
                    pending, source = True, 'CP_DIRECT_NODE_WAIT'
    manager._cp_location_status = dict(configured_cp=point, approach_landmark=config.dock_charge_landmark,
        vda_point=str(sample.get('last_node_id') or '') if sample else '',
        vda_available=sample is not None, pose_available=positioned is not None,
        vda_age_s=sample.get('age_s') if sample is not None else None,
        vda_driving=sample.get('driving') if sample is not None else None,
        at_charge_cp=matched, source=source,
        direct_position_held=held is not None,
        approach_blocked=bool(matched or pending or sample is None
            or sample.get('driving') is not False
            or not str(sample.get('last_node_id') or '').strip()
            or (point and str(sample.get('last_node_id') or '').strip().casefold() == point.casefold())),
        position_error_mm=error[0] if error else None, angle_error_deg=error[1] if error else None)
    return matched


def arm(manager):
    if manager.config.mode != 'dock_charge':
        return
    held = getattr(manager, '_cp_direct_position', None)
    if held and held['point'] == str(manager.config.charge_cp).strip():
        return
    sample = state_sample(manager.client)
    if sample is not None and not sample.get('driving'):
        positioned = location(manager.client, sample=sample)
        manager._cp_direct_position = dict(point=str(manager.config.charge_cp).strip(),
            pose=positioned['pose_native'] if positioned else None, departed=0, stamp=None,
            start_requested=False)


def approach_blocked(manager):
    if manager.config.mode != 'dock_charge':
        return False
    match(manager)
    return bool(manager._cp_location_status['approach_blocked'])
