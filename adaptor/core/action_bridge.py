"""Bridge status-updating built-in actions into awaitable registry actions."""

from __future__ import annotations

from protocol.vda_2_0_0.vda5050_2_0_0_state import ActionStatus

from core.action_registry import ActionResult, ActionSpec, InlineActionContext
from core.motion_primitives import (
    run_goto_nearest_node,
    run_jibot_motion_rule,
    run_localize,
    run_manual_move,
    run_manual_stop,
    run_rotate_to,
    run_switch_map,
    stop_motion,
)
_MOTION = {"manualMove", "jibotMotionRule", "gotoNearestNode", "rotateTo"}


def _handler(primitive):
    async def handle(ctx: InlineActionContext) -> ActionResult:
        return await primitive(ctx.adapter, ctx.action)

    return handle


async def _cancel_motion(ctx: InlineActionContext) -> None:
    await stop_motion(ctx.adapter, ctx.action.action_id)


async def _manual_stop(ctx: InlineActionContext) -> ActionResult:
    return await run_manual_stop(ctx.adapter)


async def _switch_map(ctx: InlineActionContext) -> ActionResult:
    map_id = str(ctx.params.get("mapId") or "").strip()
    return await run_switch_map(ctx.adapter, map_id)


def _set_sound_volume(ctx: InlineActionContext) -> ActionResult:
    """노드 액션으로 스피커 음량/음소거를 바꾼다(정숙 구역 진입·해제).

    instant 핸들러와 달리 startup_volume 을 config.toml 에 남기지 않는다
    (adapter_jibot._apply_sound_volume 의 주석 참고). 그 구분 때문에 instant
    핸들러를 그대로 부르지 않고 적용 부분만 공유한다.

    volume/mute 를 둘 다 안 주면 FAILED 로 돌린다. 아무것도 안 하고 FINISHED 를
    주면 바인딩에 값을 안 넣은 실수가 "음량 바꿨음"으로 보고돼 현장에서 안 드러난다.
    """
    if "volume" not in ctx.params and ctx.params.get("mute") is None:
        return ActionResult(
            ActionStatus.FAILED, "setSoundVolume needs a volume or mute parameter"
        )
    volume = ctx.adapter._apply_sound_volume(ctx.params)
    return ActionResult(
        ActionStatus.FINISHED,
        "sound volume updated" if volume is None else f"sound volume {volume}",
    )


def action_specs() -> tuple[ActionSpec, ...]:
    bridged = tuple(
        ActionSpec(
            action_type=action_type,
            handler=_handler(primitive),
            cancel_handler=_cancel_motion if action_type in _MOTION else None,
            timeout_sec=0.0,
            motion=action_type in _MOTION,
            label=action_type,
        )
        for action_type, primitive in (
            ("manualMove", run_manual_move),
            ("jibotMotionRule", run_jibot_motion_rule),
            ("gotoNearestNode", run_goto_nearest_node),
            # Turn in place to an absolute heading. Built-in rather than a site
            # recipe because the arrival heading is a fleet-wide need: the map
            # cannot express a per-order heading, and every site would otherwise
            # copy the same recipe into recipes.hcl.
            ("rotateTo", run_rotate_to),
        )
    )
    return bridged + (
        ActionSpec(
            "manualStop",
            handler=_manual_stop,
            cancel_handler=_cancel_motion,
            motion=False,
            label="manualStop",
        ),
        ActionSpec(
            "switchMap",
            handler=_switch_map,
            motion=False,
            label="switchMap",
        ),
        # 음량은 instant 로만 바꿀 수 있었다. 정숙 구역·야간 구역처럼 "이 노드에서
        # 조용히"는 자리마다 정해지는 값이라 운영자가 매번 누르게 둘 수 없어서,
        # 노드 액션으로도 실행되도록 여기에 등록한다. 로봇이 움직이지 않으므로
        # motion=False — 확인 키/오더 중 차단 대상이 아니다.
        ActionSpec(
            "setSoundVolume",
            handler=_set_sound_volume,
            motion=False,
            label="setSoundVolume",
        ),
        # Re-anchor via the contract localize() (JIBOT UmLocalize / SEER reloc).
        # motion=True to match the built-in localize classification; no cancel
        # handler because a re-anchor is a fast command, not a drive to stop.
        ActionSpec(
            "localize",
            handler=_handler(run_localize),
            motion=True,
            label="localize",
        ),
    )
