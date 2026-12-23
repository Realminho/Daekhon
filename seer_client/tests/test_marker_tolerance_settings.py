"""Editable marker tolerance config must drive both raw completion and motion."""
from __future__ import annotations
import json
from pathlib import Path

import pytest

from seer_client.marker_target import (
    load_tolerances, save_tolerances, load_target, save_from_capture,
    evaluate, target_path,
)
from seer_client.marker_creep import propose, NearDockYawHysteresis

IP = '192.0.2.100'


def _capture():
    return {
        'stable': True, 'samples': 20,
        'x_m': -.003, 'y_m': .020, 'z_m': .345, 'yaw_deg': .50,
        'spread_x_mm': .6, 'spread_z_mm': .5, 'spread_yaw_deg': .13,
    }


def _gate(target, dx_mm, dz_mm, yaw_deg):
    return evaluate(target, x_m=target['x_m']+dx_mm/1000,
                    z_m=target['z_m']+dz_mm/1000,
                    yaw_deg=target['yaw_deg']+yaw_deg,
                    tag_valid=True, source='ARUCO_PNP')


def test_persisted_separate_config_survives_load_and_changes_completion(tmp_path: Path):
    path = target_path(tmp_path)
    save_from_capture(path, _capture(), robot_ip=IP, tag_id=4,
                      marker_dictionary='DICT_4X4_50')
    initial_target = load_target(path, robot_ip=IP, tag_id=4)
    assert initial_target['x_tolerance_m'] == pytest.approx(.0015)
    assert not _gate(initial_target, 1.8, 1.2, 1.2)['ok']
    save_tolerances(tmp_path, robot_ip=IP, x_tolerance_mm=2.0,
                    z_tolerance_mm=1.5, yaw_tolerance_deg=1.4)
    after = load_target(path, robot_ip=IP, tag_id=4)
    assert (after['x_m'], after['z_m'], after['yaw_deg']) == (
        initial_target['x_m'], initial_target['z_m'], initial_target['yaw_deg'])
    assert _gate(after, 1.8, 1.2, 1.2)['ok']
    assert not _gate(after, 2.2, 1.2, 1.2)['ok']
    assert not _gate(after, 1.8, 1.6, 1.2)['ok']
    assert not _gate(after, 1.8, 1.2, 1.5)['ok']
    assert _gate(after, 1.8, 1.2, 1.2)['x_tolerance_mm'] == pytest.approx(2.0)
    assert json.loads(path.read_text())['x_tolerance_m'] == pytest.approx(.0015)


def test_final_alignment_respects_new_x_z_and_yaw_limits():
    base = {'x_m':-.003,'z_m':.345,'yaw_deg':.5}
    measure = {'x_m':-.0012,'z_m':.350,'yaw_deg':1.7}
    before = propose(base, measure)
    assert before.v_mps == .001875 and not before.at_target
    new = dict(base, x_tolerance_m=.002, z_tolerance_m=.001,
               yaw_tolerance_deg=1.4)
    p = propose(new,measure)
    assert p.v_mps == .001875 and not p.at_target
    z_tight = dict(new,z_tolerance_m=.0055)
    assert propose(z_tight,measure).v_mps == .0 # within all tolerances
    z_small = dict(new,z_tolerance_m=.0002)
    assert propose(z_small, dict(measure,z_m=.3453)).v_mps == .001875


def test_dynamic_yaw_hysteresis():
    h = NearDockYawHysteresis(engage_deg=.7, release_deg=.45, yaw_tolerance_deg=.6)
    target = {'x_m':0,'z_m':.3,'yaw_deg':0}
    m = {'x_m':0,'z_m':.31,'yaw_deg':.71, 'angle_reliable':True}
    assert h.prepare(target,m)['yaw_correction_active']
    m['yaw_deg'] = .5
    assert h.prepare(target,m)['yaw_correction_active']
    m['yaw_deg'] = .44
    assert not h.prepare(target,m)['yaw_correction_active']


@pytest.mark.parametrize('yaw', [.15, .035, .009, 5.1])
def test_yaw_decimal_is_used_by_live_marker_gate(tmp_path, yaw):
    path = target_path(tmp_path, dock_mode='marker_charge_creep')
    save_from_capture(path, _capture(), robot_ip=IP, tag_id=4, marker_dictionary='DICT_4X4_50')
    save_tolerances(tmp_path, robot_ip=IP, x_tolerance_mm=1.5, z_tolerance_mm=1., yaw_tolerance_deg=str(yaw))
    target = load_target(path, robot_ip=IP, tag_id=4)
    assert target['yaw_tolerance_deg'] == yaw
    latch = NearDockYawHysteresis.for_tolerance(target['yaw_tolerance_deg'])
    assert 0 <= latch.release_deg < yaw < latch.engage_deg
    assert _gate(target, 0., 0., yaw * .99)['ok']
    assert not _gate(target, 0., 0., yaw * 1.01)['ok']


@pytest.mark.parametrize('values', [
    {'x_tolerance_mm':0,'z_tolerance_mm':1,'yaw_tolerance_deg':1},
    {'x_tolerance_mm':11,'z_tolerance_mm':1,'yaw_tolerance_deg':1},
    {'x_tolerance_mm':1.5,'z_tolerance_mm':float('nan'),'yaw_tolerance_deg':1},
    {'x_tolerance_mm':1.5,'z_tolerance_mm':1,'yaw_tolerance_deg':0},
    {'x_tolerance_mm':1.5,'z_tolerance_mm':1,'yaw_tolerance_deg':-.15},
    {'x_tolerance_mm':1.5,'z_tolerance_mm':1,'yaw_tolerance_deg':float('inf')},
])
def test_invalid_tolerances_rejected_atomically(tmp_path, values):
    with pytest.raises(ValueError):
        save_tolerances(tmp_path,robot_ip=IP,**values)
    assert not (tmp_path/'seer-docking-marker-tolerances.json').exists()


def test_wrong_robot_ip_fails_closed(tmp_path):
    save_tolerances(tmp_path, robot_ip=IP, x_tolerance_mm=2,
                    z_tolerance_mm=1, yaw_tolerance_deg=1)
    with pytest.raises(ValueError, match='schema/IP'):
        load_tolerances(tmp_path,robot_ip='192.0.2.101')
