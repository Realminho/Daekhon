"""Low-speed teach-and-repeat visual docking proposal.

This does NOT operate a motor or override collision/safety protection. All
commands must pass through the existing SEER vehicle/safety/FOV filters.
Steering polarity defaults are provisional; physical direction must be checked during supervised slow trials.
"""
from __future__ import annotations
from dataclasses import dataclass
from collections import deque
from statistics import median
from math import inf, isfinite, nextafter, radians
from typing import Mapping

from .marker_target import X_TOLERANCE_M, Z_TOLERANCE_M, YAW_TOLERANCE_DEG, effective_tolerances, effective_final_approach_speed_mps, wrap_deg

MODE3_APPROACH_SPEED_SCALE = 1.25
MODE3_NEAR_APPROACH_DISTANCE_M = 0.012
MODE3_NEAR_APPROACH_SPEED_MPS = 0.0015 * MODE3_APPROACH_SPEED_SCALE
FINAL_YAW_CONFIRM_FRAMES = 5
TIGHT_HEADING_DISTANCE_M = 0.040
TIGHT_HEADING_MAX_SPREAD_DEG = 0.10


def uses_tight_heading(marker_target_mode: str, yaw_tolerance_deg: float) -> bool:
    return marker_target_mode in ('marker', 'marker_charge_creep') and yaw_tolerance_deg <= .25


class Mode3NearApproachSpeedGuard:
    """Keep one LIVE's near approach slow across fresh-pose reacquisition.

    The caller supplies only current filtered measurements. Missing or invalid
    poses cannot newly arm this latch, and never clear an already armed one.
    Safety and target completion still own every zero command independently.
    """

    def __init__(self, target: Mapping[str, float]):
        self.target_z_m = float(target['z_m'])
        if not isfinite(self.target_z_m):
            raise ValueError('mode3 near approach requires a finite target Z')
        self.cap_mps = min(MODE3_NEAR_APPROACH_SPEED_MPS,
                           effective_final_approach_speed_mps(target))
        self.active = False

    def observe(self, measurement: Mapping[str, float] | None) -> None:
        if self.active or measurement is None:
            return
        try:
            if bool(measurement.get('display_held', False)):
                return
            z = float(measurement['z_m'])
            coordinates = [z] + [float(measurement[key])
                                 for key in ('x_m', 'y_m', 'yaw_deg') if key in measurement]
            if not all(map(isfinite, coordinates)):
                return
        except (KeyError, TypeError, ValueError, OverflowError):
            return
        if z - self.target_z_m <= MODE3_NEAR_APPROACH_DISTANCE_M + 1e-12:
            self.active = True

    def limit_speed(self, v_mps: float) -> float:
        speed = float(v_mps)
        if not isfinite(speed):
            raise ValueError('mode3 near approach speed must be finite')
        return min(speed, self.cap_mps) if self.active and speed > 0.0 else speed


@dataclass(frozen=True)
class CreepProposal:
    v_mps: float
    w_rps: float
    reason: str
    at_target: bool = False
    x_component_rps: float = 0.0
    yaw_component_rps: float = 0.0


def propose(target: Mapping[str, float], measurement: Mapping[str, float] | None,
            *, x_steering_sign: float = -1.0, yaw_steering_sign: float = -1.0,
            marker_target_mode: str = 'marker') -> CreepProposal:
    """Bounded forward-only camera correction; never commands reverse.

    Inputs are same-camera-frame ArUco PnP X/Z and horizontal face angle (degrees).
    Direction signs use provisional defaults until the operator reports observed movement.
    """
    # Mode 5's final stage also clamps the outgoing command using its DO2 speed setting.
    if marker_target_mode == 'marker_two_stage_final':
        # Stage 2 gets its user speed ceiling from dock_charge's DO2 setting.
        # Keep the existing gentle near profile independent of the 1~6mm UI.
        target = dict(target, final_approach_speed_mps=.010)
    if measurement is None:
        return CreepProposal(0.0, 0.0, 'MARKER_LOST')
    try:
        dx = float(measurement['x_m']) - float(target['x_m'])
        dz = float(measurement['z_m']) - float(target['z_m'])
        yaw = (float(measurement['yaw_deg'])-float(target['yaw_deg'])+180.0)%360.0-180.0
        if not all(map(isfinite,(dx,dz,yaw))):
            return CreepProposal(0.0, 0.0, 'MARKER_NONFINITE')
    except (KeyError, ValueError, TypeError):
        return CreepProposal(0.0, 0.0, 'MARKER_INVALID')
    x_tol, z_tol, yaw_tol = effective_tolerances(target)
    if x_steering_sign not in (-1.0, 1.0) or yaw_steering_sign not in (-1.0, 1.0):
        return CreepProposal(0.0, 0.0, 'STEERING_UNCALIBRATED')
    # No artificial launch gate on Z standoff, initial X, or initial yaw.
    # The SEER blocked/e-stop/motor, optical validity, FOV and final overshoot
    # checks remain in the main motion pipeline. Large error only reduces speed.
    if dz < -z_tol:
        return CreepProposal(0.0, 0.0, 'TARGET_DEPTH_OVERSHOOT')
    if bool(measurement.get('angle_reliable', True)) and abs(dx)<=x_tol + 1e-12 and abs(dz)<=z_tol + 1e-12 and abs(yaw)<=yaw_tol + 1e-12:
        return CreepProposal(0.0, 0.0, 'POSE_IN_TOLERANCE', True)
    # If the stand-off is reached before lateral/yaw convergence, stop rather
    # than rotate against a fixture or reverse unexpectedly.
    if dz<=z_tol:
        return CreepProposal(0.0, 0.0, 'AT_DEPTH_BUT_MISALIGNED')
    # Both pose errors participate in the SAME curvature decision.  Use a
    # lookahead-scaled X term (a given 3mm misalignment is harder to recover
    # with only 10mm left than with 100mm left) and an independent yaw term.
    # Angular deadbands reduce motor chatter from sub-mm optical jitter.
    # Signs are mount/vehicle dependent; they MUST be checked on the real AMR.
    lookahead = max(0.040, min(0.20, dz))
    x_deadband_m = 0.001 if marker_target_mode == 'marker' else 0.0004
    corrected_x = 0.0 if abs(dx) <= x_deadband_m + 1e-12 else dx
    # Both 540mm OUTSIDE and INSIDE stages steer with X and yaw. Far-field
    # PnP yaw is an uncertain *provisional* estimate: apply lower gain and
    # rotation cap only when multiple frames agree (yaw_usable). If the PnP
    # angle jumps, withhold only the yaw term, while still tracking X/Z.
    reliable_yaw = bool(measurement.get('angle_reliable', True))
    yaw_usable = bool(measurement.get('yaw_usable', reliable_yaw))
    stage = str(measurement.get('control_stage', 'APPROACH_XZ_YAW' if float(measurement['z_m']) > 0.540 else 'PRECISION_XZ_YAW'))
    distant = stage == 'APPROACH_XZ_YAW'
    if not reliable_yaw and dz <= 0.030:
        return CreepProposal(0.0, 0.0, 'WAIT_RELIABLE_YAW_NEAR_DOCK')
    # At the docking fixture a 1.00-degree crossing may be camera jitter.
    # The stateful Schmitt trigger (1.10 deg ON / 0.85 deg OFF) is supplied
    # by NearDockYawHysteresis; never relax the independent raw-pose success gate.
    near_yaw_active = bool(measurement.get('yaw_correction_active', abs(yaw) > yaw_tol + 0.10))
    yaw_deadband_deg = 0.6 if distant else (0.25 if dz > 0.030 else (0.0 if near_yaw_active else yaw_tol + 0.10))
    recent_yaws = measurement.get('recent_yaw_deg')
    tight_heading = uses_tight_heading(marker_target_mode, yaw_tol) and dz <= TIGHT_HEADING_DISTANCE_M
    yaw_unstable = False
    if (marker_target_mode in ('marker', 'marker_charge_creep') and not distant
            and reliable_yaw and yaw_usable and recent_yaws is not None
            and (tight_heading or dz <= MODE3_NEAR_APPROACH_DISTANCE_M + 1e-12)
            and abs(dx) <= x_tol + 1e-12):
        # When lateral alignment is already good, turn only on a sustained yaw error.
        samples = recent_yaws[-FINAL_YAW_CONFIRM_FRAMES:]
        yaw_sign = 1.0 if yaw > 0.0 else -1.0
        yaw_target = float(target['yaw_deg'])
        errors = [wrap_deg(sample - yaw_target) for sample in samples]
        sustained = (len(errors) == FINAL_YAW_CONFIRM_FRAMES and abs(yaw) > yaw_tol + 1e-12
                     and all(yaw_sign * error > yaw_tol + 1e-12 for error in errors))
        aligned_x = False
        if tight_heading:
            recent_x = measurement.get('recent_x_m', ())
            aligned_x = (len(recent_x) == FINAL_YAW_CONFIRM_FRAMES
                         and all(abs(x - float(target['x_m'])) <= x_tol + 1e-12 for x in recent_x))
            if aligned_x:
                corrected_x = 0.0
            # Several consecutive samples can exceed the limit during a PnP
            # fluctuation. Steer only when their angle estimates also agree.
            sustained = (sustained
                         and max(errors) - min(errors) <= min(TIGHT_HEADING_MAX_SPREAD_DEG, yaw_tol) + 1e-12)
            yaw_unstable = not sustained and abs(yaw) > yaw_tol + 1e-12
        if sustained:
            if not tight_heading or aligned_x:
                corrected_x = 0.0
            # Before the final crawl, tighten the confirmation without turning
            # on yaw below the existing approach deadband.
            if dz <= MODE3_NEAR_APPROACH_DISTANCE_M + 1e-12:
                yaw_deadband_deg = yaw_tol
        else:
            yaw_deadband_deg = inf
    corrected_yaw = 0.0 if (not yaw_usable or abs(yaw) <= yaw_deadband_deg) else radians(yaw)
    if distant:
        x_w = x_steering_sign * (0.45 * corrected_x + 0.040 * corrected_x / max(0.30, lookahead))
        yaw_w = yaw_steering_sign * (0.050 if not reliable_yaw else 0.080) * corrected_yaw
    else:
        x_w = x_steering_sign * (0.6 * corrected_x + 0.055 * corrected_x / lookahead)
        yaw_w = yaw_steering_sign * 0.18 * corrected_yaw
    # Up to one degree per second per component; total steering is clamped below.
    max_turn_rps = radians(1.0)
    x_w = max(-max_turn_rps, min(max_turn_rps, x_w))
    far_yaw_limit = radians(0.25 if not reliable_yaw else 0.50) if distant else max_turn_rps
    yaw_w = max(-far_yaw_limit, min(far_yaw_limit, yaw_w))
    # Opposed X/Yaw demands close to the fixture must not cancel each other
    # indefinitely or cause an instantaneous hard fault at e.g. 1.01 deg.
    # Select ONE correction axis per frame by its *excess over tolerance*.
    # A small 0.25 normalized margin keeps the previously selected axis from
    # toggling on optical noise. A separate raw-pose convergence guard stops
    # sustained divergence; no motor / SEER safety checks are removed.
    reason = 'FORWARD_CREEP_YAW_UNSTABLE' if yaw_unstable else 'FORWARD_CREEP'
    conflict = (reliable_yaw and dz < 0.020 and abs(dx) > x_tol and abs(yaw) > yaw_tol
                and x_w * yaw_w < 0.0 and min(abs(x_w), abs(yaw_w)) > 0.0010)
    if conflict:
        if dz <= 0.004:
            return CreepProposal(0.0, 0.0, 'NEAR_TARGET_NO_ROOM_FOR_CONFLICT', False, x_w, yaw_w)
        x_excess = max(0.0, (abs(dx) - x_tol) / x_tol)
        yaw_excess = max(0.0, abs(yaw) / yaw_tol - 1.0)
        previous = str(measurement.get('steering_priority_hint', '')).upper()
        if previous in ('X', 'YAW') and abs(x_excess-yaw_excess) <= 0.25:
            priority = previous
        else:
            priority = 'X' if x_excess >= yaw_excess else 'YAW'
        if priority == 'X':
            yaw_w = 0.0
            reason = 'FORWARD_CREEP_X_PRIORITY'
        else:
            x_w = 0.0
            reason = 'FORWARD_CREEP_YAW_PRIORITY'
    w = max(-max_turn_rps, min(max_turn_rps, x_w + yaw_w))
    # The original 1.5-4 mm/s crawl can be imperceptible or below the
    # chassis minimum useful speed.  Request up to 50 mm/s ONLY when there is
    # enough Z standoff to decelerate; keep the camera steering term live at
    # every speed.  This is a maximum, never an unconditional drive command.
    # FOV, SEER BLOCKED, motor and emergency checks still apply.
    # The separate Python RealSense ROI depth stop is disabled only in marker mode.
    if dz > 0.100:
        speed = 0.050
    elif dz > 0.060:
        speed = 0.025
    elif dz > 0.030:
        speed = 0.010
    elif dz > 0.012:
        speed = 0.004
    else:
        speed = 0.0015
    # At approximately 540 mm camera Z, switch into slower precision approach.
    # This is a speed cap, not a new START_TOO_FAR movement gate.
    if not distant:
        speed = min(speed, 0.020)
    speed *= MODE3_APPROACH_SPEED_SCALE
    if dz <= MODE3_NEAR_APPROACH_DISTANCE_M + 1e-12:
        # The operator setting can lower the near speed before camera PASS.
        speed = min(speed, MODE3_NEAR_APPROACH_SPEED_MPS,
                    effective_final_approach_speed_mps(target))
    # Large lateral/yaw errors: retain translation+rotation, but reduce
    # velocity so the small angular correction has time to converge.
    if abs(dx) > 0.010 or (yaw_usable and abs(yaw) > 3.0):
        speed = min(speed, 0.010)
    elif abs(dx) > 0.005 or (yaw_usable and abs(yaw) > 1.5):
        speed = min(speed, 0.025)
    # If two corrections opposed each other, make the near-field crawl even
    # gentler while still allowing adjustment with 19 mm left to approach.
    if conflict:
        speed = min(speed, 0.0020)
    return CreepProposal(speed, w, reason, False, x_w, yaw_w)


class NearDockYawHysteresis:
    """Schmitt latch for *steering*, not for target completion.

    It operates on the already-median-filtered yaw. The configured angle gate
    remains authoritative for DOCKED, and camera/target loss resets the latch.
    """

    def __init__(self, engage_deg: float = 1.10, release_deg: float = 0.85,
                 yaw_tolerance_deg: float = 1.0):
        if not 0 <= release_deg < yaw_tolerance_deg < engage_deg:
            raise ValueError('yaw hysteresis must surround the configured angle tolerance')
        self.yaw_tolerance_deg = yaw_tolerance_deg
        self.engage_deg = engage_deg
        self.release_deg = release_deg
        self.active = False
        self.priority = ''

    @classmethod
    def for_tolerance(cls, tolerance_deg: float):
        release = max(.01, tolerance_deg - .15) if tolerance_deg > .01 else tolerance_deg / 2.
        engage = max(tolerance_deg + .10, nextafter(tolerance_deg, inf))
        if release >= tolerance_deg:
            release = nextafter(tolerance_deg, 0.)
        return cls(engage_deg=engage, release_deg=release, yaw_tolerance_deg=tolerance_deg)

    def reset(self):
        self.active = False
        self.priority = ''

    def prepare(self, target: Mapping[str, float] | None,
                measurement: Mapping[str, float] | None) -> dict | None:
        if target is None or measurement is None:
            self.reset()
            return None
        prepared = dict(measurement)
        try:
            dz = float(prepared['z_m']) - float(target['z_m'])
            yaw = (float(prepared['yaw_deg'])-float(target['yaw_deg'])+180)%360-180
            if not isfinite(dz) or not isfinite(yaw):
                raise ValueError('non-finite marker')
        except (KeyError, TypeError, ValueError):
            self.reset()
            return prepared
        if dz > .030 or not bool(prepared.get('angle_reliable', True)):
            self.reset()
        else:
            if self.active:
                if abs(yaw) <= self.release_deg:
                    self.active = False
            elif abs(yaw) >= self.engage_deg:
                self.active = True
        prepared['yaw_correction_active'] = self.active
        prepared['steering_priority_hint'] = self.priority
        return prepared

    def observe(self, proposal: CreepProposal):
        if proposal.reason == 'FORWARD_CREEP_X_PRIORITY':
            self.priority = 'X'
        elif proposal.reason == 'FORWARD_CREEP_YAW_PRIORITY':
            self.priority = 'YAW'
        elif proposal.reason not in ('FORWARD_CREEP', 'POSE_IN_TOLERANCE'):
            self.priority = ''


class NearDockConflictGuard:
    """Raw-pose drift check when one of two opposed turns is prioritized.

    Evaluate over an observation window to avoid reacting to single-frame PnP
    jitter. Never substitutes for blocked, e-stop, FOV, or depth overshoot.
    """

    def __init__(self):
        self.anchor = None
        self.state = 'IDLE'

    def reset(self):
        self.anchor = None
        self.state = 'IDLE'

    def observe(self, timestamp: float, target: Mapping[str, float] | None,
                raw: Mapping[str, float] | None, proposal: CreepProposal) -> str:
        if not target or not raw or proposal.reason not in (
            'FORWARD_CREEP_X_PRIORITY', 'FORWARD_CREEP_YAW_PRIORITY'
        ) or proposal.v_mps <= 0:
            self.reset()
            return self.state
        try:
            dx = abs(float(raw['x_m']) - float(target['x_m']))
            yaw = abs((float(raw['yaw_deg'])-float(target['yaw_deg'])+180)%360-180)
            ts = float(timestamp)
            if not all(map(isfinite,(dx,yaw,ts))):
                raise ValueError('nonfinite')
        except (ValueError, TypeError, KeyError):
            self.reset()
            return self.state
        if self.anchor is None or self.anchor[1] != proposal.reason:
            self.anchor = (ts, proposal.reason, dx, yaw)
            self.state = 'MONITORING_PRIORITY'
            return self.state
        start, _, x0, yaw0 = self.anchor
        if ts - start < 1.5:
            return self.state
        if proposal.reason == 'FORWARD_CREEP_X_PRIORITY':
            # A yaw deterioration of >0.6deg while X remains unrecovered
            # requires a stop: the pose cannot safely be solved by pushing on.
            diverged = yaw-yaw0 > .60 and dx >= x0-.0003
        else:
            diverged = dx-x0 > .0025 and yaw >= yaw0-.25
        self.anchor = (ts, proposal.reason, dx, yaw)
        self.state = 'NEAR_CONFLICT_DIVERGING_STOP' if diverged else 'PRIORITY_MONITOR_OK'
        return self.state


class SteeringTrendVerifier:
    """Motion-confirmed, multi-window lateral divergence monitor.

    The old implementation evaluated a *proposed* steering command against one
    pair of noisy, unfiltered PnP X samples. On a robot with API2010 control
    latency/dead-man pauses this could claim 'reverse steering' even when no
    angular motion had occurred. Only evaluate a trend after a command has
    actually been sent AND angular motion is measured by the chassis. Require
    consistent median X growth over two independent windows before stopping.
    Genuine reversed measured angular motion also triggers a sustained stop.

    This is not a steering calibration and does not disable other stop gates.
    """

    def __init__(self):
        self.state = 'NOT_PHYSICALLY_CALIBRATED'
        self.delta_x_mm = None
        self.samples = deque(maxlen=96)
        self.diverging_windows = 0
        self.command_sign = 0
        self.opposite_since = None

    def reset(self, state='INSUFFICIENT_STEER_EVIDENCE'):
        self.samples.clear()
        self.diverging_windows = 0
        self.command_sign = 0
        self.opposite_since = None
        self.delta_x_mm = None
        self.state = state
        return self.state

    def observe(self, timestamp: float, dx_m: float | None, dz_m: float | None,
                command_w_rps: float, yaw_component_rps: float = 0.0,
                *, sent_w_rps: float | None = None,
                measured_w_rps: float | None = None) -> str:
        """Observe raw X only during actual, X-dominant angular motion.

        `command_w_rps` is the *proposed* angular velocity and is not evidence
        of movement. `sent_w_rps` is the prior dispatched API2010 command and
        `measured_w_rps` is the chassis-reported angular velocity. A zero,
        stale or unavailable measured velocity never proves reversed polarity.
        """
        if (dx_m is None or dz_m is None or sent_w_rps is None
                or measured_w_rps is None
                or not all(map(isfinite, (timestamp, dx_m, dz_m,
                                          command_w_rps, yaw_component_rps,
                                          sent_w_rps, measured_w_rps)))):
            return self.reset('WAIT_ACTUAL_MOTION_EVIDENCE')
        # Far enough from the fixture to have room to stop and re-check;
        # only check X when that component dominates the requested steering.
        if (dz_m <= 0.025 or abs(dx_m) < 0.003 or abs(command_w_rps) < 0.003
                or abs(yaw_component_rps) > 0.30 * abs(command_w_rps)):
            return self.reset()
        # The safety filter may have clamped the requested command to zero,
        # or transport may have delayed it. Neither is a reversed motor.
        if (abs(sent_w_rps) < 0.003 or command_w_rps * sent_w_rps <= 0):
            return self.reset('WAIT_SENT_STEERING')
        if abs(measured_w_rps) < 0.002:
            return self.reset('WAIT_ACTUAL_ROTATION')
        sign = 1 if sent_w_rps > 0 else -1
        if sign != self.command_sign:
            self.samples.clear()
            self.diverging_windows = 0
            self.opposite_since = None
            self.command_sign = sign
        # Check sustained polarity mismatch, not one noisy odometry update.
        if sent_w_rps * measured_w_rps < 0:
            self.samples.clear()
            self.diverging_windows = 0
            if self.opposite_since is None:
                self.opposite_since = timestamp
            if timestamp - self.opposite_since >= 0.8:
                self.state = 'ROTATION_FEEDBACK_OPPOSITE_STOP'
            else:
                self.state = 'CHECKING_ROTATION_FEEDBACK'
            return self.state
        self.opposite_since = None
        self.samples.append((timestamp, abs(dx_m)))
        first_t = self.samples[0][0]
        if timestamp - first_t < 0.9 or len(self.samples) < 6:
            self.state = 'OBSERVING_ACTUAL_X_TREND'
            return self.state
        early = [v for t, v in self.samples if t <= first_t + 0.35]
        recent = [v for t, v in self.samples if t >= timestamp - 0.35]
        if len(early) < 3 or len(recent) < 3:
            self.state = 'WAIT_STABLE_PNP_WINDOW'
            if timestamp - first_t >= 1.6:
                self.samples.clear()
            return self.state
        self.delta_x_mm = (median(recent) - median(early)) * 1000.0
        # Require >=4 mm *median* divergence on TWO successive observation
        # windows. At small commanded rotations, 1 noisy PnP sample is not
        # sufficient to conclude that the motor polarity is reversed.
        if self.delta_x_mm >= 4.0:
            self.diverging_windows += 1
        else:
            self.diverging_windows = 0
        self.samples.clear()  # independent windows; avoid double-counting
        if self.diverging_windows >= 2:
            self.state = 'X_DIVERGING_STOP_CHECK_STEERING_SIGN'
        elif self.diverging_windows:
            self.state = 'X_TREND_CONFIRMING_DIVERGENCE'
        else:
            self.state = 'X_TREND_NOT_DIVERGING_NOT_CALIBRATION'
        return self.state
