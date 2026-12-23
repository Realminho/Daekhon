"""Mock only ChargerApp IO in tests devoted to camera/contact motion."""
import pytest


def legacy_distance_dock(function):
    """Keep prior SDK distance-policy regressions explicit after ΔZ became default."""
    async def run(*args, **kwargs):
        kwargs.setdefault('post_charge_target_dz_mm', None)
        return await function(*args, **kwargs)
    return run

@pytest.fixture
def stub_mode3_charger(monkeypatch):
    async def early(vehicle,*,action_id,remaining,diagnostics,publish):
        vehicle._mode3_early_charger={'action_id':str(action_id),'start_verified':True}
        diagnostics['mode3_early_charger_start_verified']=True
        return {'start_verified':True}
    async def start(vehicle, *, confirm_do2, verify_start=False, remaining=None,
                    diagnostics=None, publish=None):
        from seer_client.mode3_output_guard import mode6_return_ready
        assert vehicle._dock_charge_in_progress and (vehicle._dock_charge_camera_aligned or mode6_return_ready(vehicle))
        assert await confirm_do2()
        return {"manual_mode_verified": True, "start_acknowledged": True,
                "start_verified": bool(verify_start)}
    async def stop(vehicle, **kwargs):
        pass
    monkeypatch.setattr("seer_client.mode3_charger.start_manual_contact_charger", start)
    monkeypatch.setattr("seer_client.mode3_charger.stop_manual_contact_charger", stop)
    monkeypatch.setattr("seer_client.mode3_early_charger.start_before_camera", early)

