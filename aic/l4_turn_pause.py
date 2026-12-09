"""Interlock for a rejected stopping corridor in the L4 turn experiment."""

from metacar import GearMode, VehicleControl

from .route_epoch_recovery import ParkedWindow
from .tasks import TaskOutput


class TurnGuardPause:
    """Brake once, confirm Park, and rearm only after verified clearance."""

    def __init__(self, *, can_rearm):
        self.can_rearm = can_rearm
        self.park_requested = False
        self.stationary = ParkedWindow()
        self.settled_at = None
        self.drive_requested_at = None

    def step(self, st, feedback, conflict, *, now, retained_steering=0.):
        if self.drive_requested_at is not None:
            if conflict is None and now - self.drive_requested_at < 2.0:
                if (feedback.gear == GearMode.DRIVE and abs(st.v) < .06
                        and feedback.throttle <= .002 and feedback.brake >= .02):
                    return None
                return TaskOutput(VehicleControl(gear=GearMode.DRIVE, brake=.06), note="等待起步档位反馈")
            self.drive_requested_at = None
            self.stationary = ParkedWindow()
            self.settled_at = None
            self.can_rearm = False

        if not self.park_requested and abs(st.v) >= .06:
            gear = feedback.gear if feedback.gear in (GearMode.DRIVE, GearMode.PARKING, GearMode.REVERSE) else GearMode.DRIVE
            comms_only = conflict is not None and conflict.get("kind") == "awaiting_fresh_sdk_frames"
            brk = .058 if comms_only else .13
            return TaskOutput(VehicleControl(gear=gear, brake=brk, steering=retained_steering), note="制动至可切入驻车档")
        self.park_requested = True
        park = VehicleControl(gear=GearMode.PARKING, brake=.13 if abs(st.v) >= .06 else 0.)
        stationary = (feedback.gear == GearMode.PARKING and abs(st.v) < .06 and abs(st.a) <= .2
                      and 0 <= feedback.throttle <= .002 and feedback.brake >= .02)
        self.stationary.add(now, st, stationary, st.sim_t)
        if not self.stationary.ready(.30, 5):
            return TaskOutput(park, note="保持驻车，核对实际车速与档位反馈")

        if self.settled_at is None:
            self.settled_at = now
        if conflict is None and self.can_rearm:
            self.drive_requested_at = now
            return TaskOutput(VehicleControl(gear=GearMode.DRIVE, brake=.06), note="净空恢复，等候行驶档确认")

        near_body_refusal = (conflict is not None and conflict.get("kind") == "published_footprint_clearance"
                             and conflict.get("prediction_s") == 0.)
        expired = now - self.settled_at >= 5.0
        if near_body_refusal or expired or not self.can_rearm:
            return TaskOutput(park, note="净空未恢复，驻车结束本次实验", failure="turn_guard_incomplete_parked")
        return TaskOutput(park, note="等待前方冲突解除")
