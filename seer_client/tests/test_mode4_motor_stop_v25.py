"""A motor fault terminates the new mode-4 stream as well as legacy mode 3."""
import pytest

from test_pin_insertion_v24 import PinChassis


@pytest.mark.asyncio
async def test_motor_fault_ends_mode4_insertion_without_automatic_resumption():
    robot = PinChassis()
    original = robot.control.drive_native
    async def fault_after_two_commands(**kwargs):
        result = await original(**kwargs)
        if robot.count == 2:
            robot._motor_fault_present = True
            robot._motor_recovery_epoch = 1
        return result
    robot.control.drive_native = fault_after_two_commands
    with pytest.raises(RuntimeError, match='MOTOR_RECOVERY_STOP'):
        await robot.run()
    assert robot.count == 2
    assert robot.events[-1][0] == 'stop'
