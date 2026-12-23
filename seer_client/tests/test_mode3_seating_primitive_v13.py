"""Bounded configurable-speed post-charge motion, without hardware or network."""
import asyncio
import math
from types import SimpleNamespace
from unittest.mock import AsyncMock

import pytest

from seer_client.client import SeerClient


def robot(*, yaw=0.0, charging=True, response=None):
    command_response = {} if response is None else response
    return SimpleNamespace(
        _emergency=False,
        _blocked=False,
        _charging=charging,
        read_imu_heading_rad=AsyncMock(return_value=yaw),
        control=SimpleNamespace(drive_native=AsyncMock(return_value=command_response)),
    )


@pytest.mark.asyncio
@pytest.mark.parametrize("speed, distance", [(0.02, 2.0), (0.005, 0.5), (0.001, 0.1)])
async def test_configured_seating_speed_uses_hundred_ms_pulse_then_zero(speed, distance):
    vehicle = robot()
    result = await SeerClient.move_straight_imu_mm(
        vehicle, distance, speed, reference_yaw_rad=0, allow_charging=True
    )
    sent = vehicle.control.drive_native.await_args_list
    assert len(sent) == 2
    assert sent[0].kwargs["vx_mps"] == speed
    assert sent[0].kwargs["duration_ms"] == 100
    assert sent[1].kwargs["vx_mps"] == 0
    assert result["distance_mm"] == distance  # commanded; caller measures the pose


@pytest.mark.asyncio
@pytest.mark.parametrize("speed", [0, 0.000999, 0.020001, 0.021])
async def test_out_of_range_seating_speed_is_rejected(speed):
    vehicle = robot()
    with pytest.raises(ValueError, match="IMU contact speed"):
        await SeerClient.move_straight_imu_mm(
            vehicle, 0.5, speed, reference_yaw_rad=0, allow_charging=True
        )
    assert not vehicle.control.drive_native.await_count


@pytest.mark.asyncio
@pytest.mark.parametrize("speed, distance", [(0.001, 0.100002), (0.005, 0.500002), (0.02, 2.000002)])
async def test_seating_duration_above_hundred_ms_is_rejected(speed, distance):
    vehicle = robot()
    with pytest.raises(ValueError, match="IMU contact step"):
        await SeerClient.move_straight_imu_mm(
            vehicle, distance, speed, reference_yaw_rad=0, allow_charging=True
        )
    assert not vehicle.control.drive_native.await_count


@pytest.mark.asyncio
async def test_seating_distance_accepts_float_rounding_noise_only():
    vehicle = robot()
    await SeerClient.move_straight_imu_mm(
        vehicle, 0.1000000001, 0.001, reference_yaw_rad=0, allow_charging=True
    )
    assert vehicle.control.drive_native.await_args_list[0].kwargs["duration_ms"] == 100


@pytest.mark.asyncio
async def test_contact_search_keeps_twenty_mm_speed():
    vehicle = robot(charging=False)
    with pytest.raises(ValueError, match="IMU contact speed"):
        await SeerClient.move_straight_imu_mm(
            vehicle, 0.5, 0.005, reference_yaw_rad=0
        )
    assert not vehicle.control.drive_native.await_count


@pytest.mark.asyncio
async def test_contact_search_does_not_accept_extended_seating_distance():
    vehicle = robot(charging=False)
    with pytest.raises(ValueError, match="IMU contact step"):
        await SeerClient.move_straight_imu_mm(
            vehicle, 2.0, 0.02, reference_yaw_rad=0
        )
    assert not vehicle.control.drive_native.await_count


@pytest.mark.asyncio
async def test_fractional_seating_uses_shorter_bounded_tail():
    vehicle = robot()
    await SeerClient.move_straight_imu_mm(
        vehicle, 0.25, 0.02, reference_yaw_rad=0, allow_charging=True
    )
    assert vehicle.control.drive_native.await_args_list[0].kwargs["duration_ms"] == 12


@pytest.mark.asyncio
@pytest.mark.parametrize("yaw", [float("nan"), float("inf"), -float("inf")])
async def test_invalid_imu_heading_prevents_motion(yaw):
    vehicle = robot(yaw=yaw)
    with pytest.raises(RuntimeError, match="CONTACT_PUSH_IMU_UNAVAILABLE"):
        await SeerClient.move_straight_imu_mm(
            vehicle, 2.0, 0.02, reference_yaw_rad=0, allow_charging=True
        )
    assert not vehicle.control.drive_native.await_count


@pytest.mark.asyncio
async def test_seating_preserves_heading_and_safety_guards():
    vehicle = robot(yaw=math.radians(2.1))
    with pytest.raises(RuntimeError, match="CONTACT_PUSH_IMU_DEVIATION"):
        await SeerClient.move_straight_imu_mm(
            vehicle, 2.0, 0.02, reference_yaw_rad=0, allow_charging=True
        )
    assert not vehicle.control.drive_native.await_count
    vehicle.read_imu_heading_rad.return_value = 0

    async def emergency_during_feedback():
        vehicle._emergency = True
        return 0

    vehicle.read_imu_heading_rad.side_effect = emergency_during_feedback
    with pytest.raises(RuntimeError, match="CONTACT_PUSH_SAFETY_STOP"):
        await SeerClient.move_straight_imu_mm(
            vehicle, 2.0, 0.02, reference_yaw_rad=0, allow_charging=True
        )
    assert not vehicle.control.drive_native.await_count


@pytest.mark.asyncio
@pytest.mark.parametrize("response", [{"ret_code": 52204}, [], "invalid"])
async def test_seating_ack_rejection_still_sends_zero(response):
    vehicle = robot(response=response)
    with pytest.raises(RuntimeError, match="CONTACT_PUSH_MOTION_REJECTED"):
        await SeerClient.move_straight_imu_mm(
            vehicle, 2.0, 0.02, reference_yaw_rad=0, allow_charging=True
        )
    sent = vehicle.control.drive_native.await_args_list
    assert len(sent) == 2
    assert sent[-1].kwargs["vx_mps"] == 0


@pytest.mark.asyncio
async def test_missing_seating_ack_is_not_counted_as_motion():
    vehicle = robot()
    vehicle.control.drive_native.return_value = None
    with pytest.raises(RuntimeError, match="CONTACT_PUSH_MOTION_REJECTED"):
        await SeerClient.move_straight_imu_mm(
            vehicle, 2.0, 0.02, reference_yaw_rad=0, allow_charging=True
        )
    assert vehicle.control.drive_native.await_args_list[-1].kwargs["vx_mps"] == 0


@pytest.mark.asyncio
async def test_seating_rejection_remains_visible_if_zero_ack_times_out():
    vehicle = robot()
    vehicle.control.drive_native.side_effect = [
        {"ret_code": 7}, TimeoutError("zero ACK lost")
    ]
    with pytest.raises(RuntimeError, match="CONTACT_PUSH_MOTION_REJECTED") as error:
        await SeerClient.move_straight_imu_mm(
            vehicle, 2.0, 0.02, reference_yaw_rad=0, allow_charging=True
        )
    assert "CONTACT_PUSH_ZERO_TIMEOUT" in str(error.value)
    assert not isinstance(error.value, TimeoutError)


@pytest.mark.asyncio
async def test_cancellation_during_seating_ack_still_sends_zero():
    vehicle = robot()

    async def command(**kwargs):
        if kwargs["vx_mps"]:
            raise asyncio.CancelledError
        return {}

    vehicle.control.drive_native.side_effect = command
    with pytest.raises(asyncio.CancelledError):
        await SeerClient.move_straight_imu_mm(
            vehicle, 2.0, 0.02, reference_yaw_rad=0, allow_charging=True
        )
    assert vehicle.control.drive_native.await_args_list[-1].kwargs["vx_mps"] == 0


@pytest.mark.asyncio
async def test_post_imu_camera_guard_can_skip_motion_without_sending_velocity():
    vehicle = robot()
    result = await SeerClient.move_straight_imu_mm(
        vehicle, 2., .02, reference_yaw_rad=0, allow_charging=True,
        before_motion=lambda: False,
    )
    assert result == {"distance_mm": 0., "speed_mps": 0.}
    assert vehicle.read_imu_heading_rad.await_count == 1
    assert not vehicle.control.drive_native.await_count


@pytest.mark.asyncio
async def test_invalid_camera_frame_after_imu_prevents_positive_velocity():
    from seer_client.marker_charge_observer import Mode3DzSampleError
    vehicle = robot()

    def require_current_camera():
        raise Mode3DzSampleError("CONTACT_PUSH_CAMERA_DZ_STALE: frame expired during IMU")

    with pytest.raises(Mode3DzSampleError, match="CAMERA_DZ_STALE"):
        await SeerClient.move_straight_imu_mm(
            vehicle, 2., .02, reference_yaw_rad=0, allow_charging=True,
            before_motion=require_current_camera,
        )
    assert vehicle.read_imu_heading_rad.await_count == 1
    assert not vehicle.control.drive_native.await_count


@pytest.mark.asyncio
async def test_camera_guard_observes_change_that_arrives_during_imu_read():
    vehicle = robot()
    camera_state = {"valid": True}

    async def delayed_imu():
        camera_state["valid"] = False
        return 0.

    vehicle.read_imu_heading_rad.side_effect = delayed_imu
    result = await SeerClient.move_straight_imu_mm(
        vehicle, 2., .02, reference_yaw_rad=0, allow_charging=True,
        before_motion=lambda: camera_state["valid"],
    )
    assert result["distance_mm"] == 0.
    assert not vehicle.control.drive_native.await_count
