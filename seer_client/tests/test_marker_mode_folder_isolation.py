"""Mode-2/mode-3 target separation, legacy migration, and contact-docking checks."""
import json
import time
from pathlib import Path
from types import SimpleNamespace
import pytest

import seer_client.dock_charge as docking
from mode3_test_helpers import stub_mode3_charger

pytestmark = pytest.mark.usefixtures("stub_mode3_charger")
from seer_client.marker_target import target_path, save_from_capture, load_target
from seer_client.dock_charge import run_dock_charge, DockChargeError
from mode3_test_helpers import legacy_distance_dock
run_dock_charge = legacy_distance_dock(run_dock_charge)

IP = "192.0.2.9"

def capture(z):
    return dict(stable=True, samples=20, x_m=-.002, y_m=.02,
                z_m=z, yaw_deg=.7, base_wall_distance_m=None,
                spread_x_mm=.4, spread_z_mm=.7, spread_yaw_deg=.2)

def save(path, z):
    save_from_capture(path,capture(z),robot_ip=IP,tag_id=4,
                      marker_dictionary="DICT_4X4_50")

def test_independent_folders_and_pose_values(tmp_path):
    p2=target_path(tmp_path,dock_mode="marker")
    p3=target_path(tmp_path,dock_mode="marker_charge_creep")
    assert p2.parent != p3.parent and "02_" in p2.parent.name and "03_" in p3.parent.name
    save(p2,.150)
    assert load_target(p3,robot_ip=IP,tag_id=4) is None
    save(p3,.222)
    assert load_target(p2,robot_ip=IP,tag_id=4)["z_m"] == pytest.approx(.150)
    assert load_target(p3,robot_ip=IP,tag_id=4)["z_m"] == pytest.approx(.222)
    save(p3,.242)
    assert load_target(p2,robot_ip=IP,tag_id=4)["z_m"] == pytest.approx(.150)
    assert load_target(p3,robot_ip=IP,tag_id=4)["z_m"] == pytest.approx(.242)

def test_mode2_legacy_migration_copy_never_mode3(tmp_path):
    legacy=tmp_path/"seer-docking-marker-target.json"
    save(legacy,.110)
    p2=target_path(tmp_path,dock_mode="marker")
    assert p2.exists() and legacy.exists() and p2 != legacy
    assert json.loads(p2.read_text())["z_m"] == pytest.approx(.110)
    p3=target_path(tmp_path,dock_mode="marker_charge_creep")
    assert not p3.exists()
    save(p3,.320)
    assert json.loads(legacy.read_text())["z_m"] == pytest.approx(.110)
    assert json.loads(p2.read_text())["z_m"] == pytest.approx(.110)

def test_bad_mode_rejected(tmp_path):
    with pytest.raises(ValueError,match="unknown marker"):
        target_path(tmp_path,dock_mode="classic")

class IO:
    def __init__(self,robot):
        self.robot=robot;self.calls=[];self.do2_on=False;self.queries=0
    async def set_do(self,pin,on):
        self.calls.append((pin,on))
        if pin==2:self.do2_on=bool(on)
    async def query(self):
        self.queries+=1
        return {"ret_code":0,"DO":[{"id":2,"status":self.do2_on,"valid":True}]}
class Vehicle:
    def __init__(self):
        self._station="OTHER";self._dock_charge_in_progress=False
        self._emergency=False;self._blocked=False;self._charging=False
        self._charging_status_seq=0;self._x=0.;self._y=0.
        self.io=IO(self);self.navigation=SimpleNamespace(goto_station=self.goto)
        self.auto_charge=None;self.steps=[]
        self._location_known=True;self._th=0.
        self._vda_position_provider=lambda: {
            'last_node_id':getattr(self,'_vda_node',self._station),
            'x':self._x,'y':self._y,'theta':self._th,
            'position_initialized':True,'updated_at_mono':time.monotonic(),'driving':False}
    def position_to_native(self,v):return v
    def angle_to_native(self,v):return v
    async def get_localization_info(self):
        return {'x':self._x, 'y':self._y, 'angle':self._th, 'ret_code':0}
    async def goto(self,name): raise AssertionError("camera_only must not navigate")
    async def move_straight_mm(self,mm,speed):
        assert speed in (.02, .005)
        self.steps.append(mm); self._x+=mm/1000
        if len(self.steps)>=3:
            self._charging=True;self._charging_status_seq+=1
    async def read_imu_heading_rad(self): return 0.42
    async def move_straight_imu_mm(self, mm, speed, *, reference_yaw_rad, allow_charging=False):
        assert reference_yaw_rad == pytest.approx(0.42)
        assert (.001 <= speed <= .02) if allow_charging else speed == .02
        return await self.move_straight_mm(mm, speed)
    async def stop_motion(self): return None
    async def send_command(self, command, **kwargs):
        assert command == "stop"
        self.stopped=True
        return {"ok":True}

@pytest.mark.asyncio
async def test_mode3_uses_own_target_and_stops_on_charging():
    v=Vehicle(); modes=[]
    async def runner(_vehicle,**kw):
        modes.append((kw['dock_mode'],kw.get('marker_target_mode')))
        assert v.io.calls == [(2, False)]  # mode 3: DO2 enabled AFTER camera PASS
        return SimpleNamespace(success=True)
    out=await run_dock_charge(v,landmark='camera-direct',camera_only=True,
        dock_mode='marker_charge_creep',dock_runner=runner,
        contact_push_max_mm=70.0,charging_timeout_s=1.0)
    assert 'charging=true' in out
    assert modes==[('marker','marker_charge_creep')]
    assert len(v.steps)==4 and sum(v.steps)==pytest.approx(3.5)
    assert v._dock_charge_status['post_charge_push_commanded_mm'] == pytest.approx(2.0)
    assert v.io.calls[0] == (2,False) and v.io.calls[1] == (2,True)
    assert v.io.queries >= 1 and v.io.do2_on

@pytest.mark.asyncio
async def test_mode3_no_odom_fails_closed():
    v=Vehicle(); del v._x
    async def runner(*args,**kwargs):return SimpleNamespace(success=True)
    with pytest.raises(DockChargeError,match='CONTACT_PUSH_ODOM_UNAVAILABLE'):
        await run_dock_charge(v,landmark='camera-direct',camera_only=True,
            dock_mode='marker_charge_creep',dock_runner=runner,
            contact_push_max_mm=70,charging_timeout_s=1.0)
    assert v.steps == [] and v.io.calls[-1] == (2,False)

def test_camera_ui_and_live_routes_have_separate_modes():
    root=Path(__file__).resolve().parents[1]/'src'/'seer_client'
    web=(root/'webui.py').read_text()
    bridge=(root/'bridge.py').read_text()
    dock=(root/'docking_action.py').read_text()
    assert 'marker_target_path(Path(m_status_path).parent, dock_mode=target_mode)' in web
    assert 'status.get("marker_target_mode", "marker")' in web
    assert 'preview_target_mode if not live else "marker"' in bridge
    assert 'marker_target_path(status_path.parent, dock_mode=marker_target_mode)' in dock
    assert 'contact_push_max_mm' not in web
    assert 'contact_push_max_mm' not in bridge
    recipe=(root/'recipe_builder.py').read_text()
    assert 'FieldSpec("contact_push_max_mm"' not in recipe

@pytest.mark.asyncio
@pytest.mark.parametrize('observed_ratio', [0.0, 0.2])
@pytest.mark.parametrize('seating_mm', [0.0, 2.0, 3.2])
async def test_mode3_low_xy_displacement_continues_until_charge_then_seats(observed_ratio, seating_mm):
    v=Vehicle()
    async def contact_motion(mm,speed):
        assert v.io.do2_on and v.io.queries > 0
        v.steps.append(mm)
        # Reproduce observed=1.6mm at sent=8mm, or completely frozen XY.
        v._x += mm / 1000 * (1.0 if v._charging else observed_ratio)
        if len(v.steps) >= 20:
            v._charging=True;v._charging_status_seq+=1
    v.move_straight_imu_mm=lambda mm, speed, *, reference_yaw_rad, **_opts: contact_motion(mm, speed)
    async def runner(*args,**kwargs): return SimpleNamespace(success=True)
    result=await run_dock_charge(v,landmark="camera-direct",camera_only=True,
        dock_mode="marker_charge_creep",dock_runner=runner,
        post_charge_push_distance_mm=seating_mm,charging_timeout_s=1.0)
    assert 'charging=true' in result
    assert sum(v.steps)==pytest.approx(10.0+seating_mm)
    status=v._dock_charge_status
    assert status['state']=='success' and status['charging_contact_seen']
    if seating_mm:
        assert status['observed_mm']==pytest.approx(10.0*observed_ratio+seating_mm)
        assert status['post_charge_push_measured_mm']==pytest.approx(seating_mm)
    assert status['post_charge_push_commanded_mm']==pytest.approx(seating_mm)
    assert status['post_charge_push_completed']
    assert v.io.do2_on and v.stopped

@pytest.mark.asyncio
async def test_mode3_low_xy_displacement_during_timeout_recovery_can_finish():
    v=Vehicle();stops=[]
    original_send=v.send_command
    async def stop(command,**kwargs):
        stops.append(len(v.steps))
        return await original_send(command,**kwargs)
    v.send_command=stop
    async def contact_motion(mm,speed):
        v.steps.append(mm)  # Pre-contact XY remains frozen; seating has real displacement.
        if v._charging:
            v._x += mm/1000
        if len(v.steps)==18:
            raise TimeoutError('CONTACT_PUSH_IMU_TIMEOUT: simulated delayed API1014')
        if len(v.steps)>=20:
            v._charging=True;v._charging_status_seq+=1
    v.move_straight_imu_mm=lambda mm,speed,**_opts: contact_motion(mm,speed)
    async def runner(*args,**kwargs):return SimpleNamespace(success=True)
    await run_dock_charge(v,camera_only=True,dock_mode='marker_charge_creep',
        dock_runner=runner,charging_timeout_s=1)
    assert 18 in stops  # Confirmed STOP before continuing the recovery path.
    status=v._dock_charge_status
    assert status['state']=='success' and status['recovery_count']==1
    assert status['observed_mm']==pytest.approx(2.)
    assert status['commanded_mm']==pytest.approx(12.0)
    assert status['post_charge_push_commanded_mm']==pytest.approx(2.0)
    assert v.io.do2_on

@pytest.mark.asyncio
async def test_mode3_frozen_xy_without_charging_still_obeys_deadline(monkeypatch):
    v=Vehicle();clock=[0.0]
    monkeypatch.setattr(docking,'time',SimpleNamespace(time=time.time,monotonic=lambda:clock[0]))
    async def contact_motion(mm,speed):
        v.steps.append(mm)
        clock[0]+=.05
    v.move_straight_imu_mm=lambda mm,speed,**_opts: contact_motion(mm,speed)
    async def runner(*args,**kwargs):return SimpleNamespace(success=True)
    with pytest.raises(DockChargeError,match='CONTACT_PUSH_TIMEOUT'):
        await run_dock_charge(v,landmark="camera-direct",camera_only=True,
            dock_mode="marker_charge_creep",dock_runner=runner,
            contact_push_max_mm=70,charging_timeout_s=1.0)
    assert 8.0 < sum(v.steps) <= 10.5
    assert v._dock_charge_status['error_code']=='CONTACT_PUSH_TIMEOUT'
    assert not v._dock_charge_status['charging_contact_seen']
    assert v.io.calls[-1]==(2,False) and v.stopped

@pytest.mark.asyncio
@pytest.mark.parametrize('interlock',['_emergency','_blocked','do2_off'])
async def test_mode3_low_xy_displacement_does_not_bypass_other_stops(interlock):
    v=Vehicle()
    async def contact_motion(mm,speed):
        v.steps.append(mm)
        if len(v.steps)==20:
            if interlock=='do2_off':v.io.do2_on=False
            else:setattr(v,interlock,True)
    v.move_straight_imu_mm=lambda mm,speed,**_opts: contact_motion(mm,speed)
    async def runner(*args,**kwargs):return SimpleNamespace(success=True)
    code='CONTACT_PUSH_DO2_OFF' if interlock=='do2_off' else 'CONTACT_PUSH_SAFETY_STOP'
    with pytest.raises(DockChargeError,match=code):
        await run_dock_charge(v,camera_only=True,dock_mode='marker_charge_creep',
            dock_runner=runner,charging_timeout_s=1)
    assert sum(v.steps)==pytest.approx(10)
    assert v.io.calls[-1]==(2,False) and v.stopped

@pytest.mark.asyncio
async def test_mode3_no_distance_limit_even_if_legacy_setting_is_small():
    v=Vehicle()
    async def push_far(mm,speed):
        assert v.io.do2_on and v.io.queries > 0
        v.steps.append(mm);v._x += mm/1000
        if sum(v.steps) > 71.0:
            v._charging=True;v._charging_status_seq+=1
    v.move_straight_imu_mm=lambda mm,speed,*,reference_yaw_rad, **_opts: push_far(mm,speed)
    async def runner(*args,**kwargs):return SimpleNamespace(success=True)
    result=await run_dock_charge(v,landmark='camera-direct',camera_only=True,
            dock_mode='marker_charge_creep',dock_runner=runner,
            contact_push_max_mm=0.5,charging_timeout_s=2)
    assert 'charging=true' in result
    assert sum(v.steps) > 70.0
    assert v.io.do2_on

@pytest.mark.asyncio
async def test_mode3_does_not_move_if_do2_readback_is_off():
    v=Vehicle()
    async def never_on():
        v.io.queries += 1
        return {"ret_code":0,"DO":[{"id":2,"status":False,"valid":True}]}
    v.io.query=never_on
    async def runner(*args,**kwargs):return SimpleNamespace(success=True)
    with pytest.raises(DockChargeError,match='CONTACT_PUSH_DO2_OFF'):
        await run_dock_charge(v,landmark='camera-direct',camera_only=True,
            dock_mode='marker_charge_creep',dock_runner=runner,
            charging_timeout_s=1)
    assert v.steps==[] and v.io.calls[-1]==(2,False)

@pytest.mark.asyncio
async def test_mode3_does_not_move_without_do_feedback():
    v=Vehicle();v.io.query=None
    async def runner(*args,**kwargs):return SimpleNamespace(success=True)
    with pytest.raises(DockChargeError,match='CONTACT_PUSH_DO_FEEDBACK_UNAVAILABLE'):
        await run_dock_charge(v,landmark='camera-direct',camera_only=True,
            dock_mode='marker_charge_creep',dock_runner=runner,
            charging_timeout_s=1)
    assert v.steps==[] and v.io.calls[-1]==(2,False)

@pytest.mark.asyncio
async def test_mode3_aborts_if_do2_drops_during_contact_push():
    v=Vehicle()
    async def push_with_relay_drop(mm,speed):
        v.steps.append(mm);v._x+=mm/1000
        if len(v.steps)==4:v.io.do2_on=False
    v.move_straight_imu_mm=lambda mm,speed,*,reference_yaw_rad, **_opts: push_with_relay_drop(mm,speed)
    async def runner(*args,**kwargs):return SimpleNamespace(success=True)
    with pytest.raises(DockChargeError,match='CONTACT_PUSH_DO2_OFF'):
        await run_dock_charge(v,landmark='camera-direct',camera_only=True,
            dock_mode='marker_charge_creep',dock_runner=runner,
            charging_timeout_s=1)
    assert sum(v.steps) <= 5.0
    assert v.io.calls[-1]==(2,False)

@pytest.mark.asyncio
async def test_mode3_failure_does_not_energize_do2_during_camera():
    v=Vehicle()
    async def runner(*args, **kwargs):
        assert v.io.calls == [(2, False)]
        return SimpleNamespace(success=False, phase='NO_MARKER', message='failed')
    with pytest.raises(DockChargeError,match='camera docking failed'):
        await run_dock_charge(v, landmark='camera-direct', camera_only=True,
            dock_mode='marker_charge_creep', dock_runner=runner)
    assert v.io.calls == [(2, False)]

@pytest.mark.asyncio
async def test_mode3_refuses_missing_imu_and_disables_charger():
    v=Vehicle()
    v.read_imu_heading_rad=None
    async def runner(*args,**kwargs): return SimpleNamespace(success=True)
    with pytest.raises(DockChargeError, match="CONTACT_PUSH_IMU_UNAVAILABLE"):
        await run_dock_charge(v, landmark='camera-direct', camera_only=True,
                              dock_mode='marker_charge_creep', dock_runner=runner)
    assert not v.steps and v.io.calls[-1]==(2, False)

@pytest.mark.asyncio
async def test_mode3_postdock_monitor_called_only_after_camera_success():
    v=Vehicle(); calls=[]
    async def runner(*args,**kwargs):
        assert not calls
        return SimpleNamespace(success=True)
    await run_dock_charge(v,landmark='camera-direct',camera_only=True,
                          dock_mode='marker_charge_creep',dock_runner=runner,
                          charging_timeout_s=1.0,on_camera_aligned=lambda: calls.append('started'))
    assert calls==['started']

