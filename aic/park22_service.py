"""Apply the tested low-speed actuators to the parallel slot geometry."""
from .park21_service import (
    ContinuousForwardDrive,
    ParkingDrive,
    SmoothVerticalManeuver,
    SmoothVerticalTask,
    clip,
)
from .parking_parallel import ParallelAdjustment, ParallelPastTask


class SmoothParallelManeuver(SmoothVerticalManeuver, ParallelAdjustment):
    max_lane_offset_m = 0.094

    def __init__(self):
        super().__init__()
        self.travel_gear = None

    def step(self, msg, st, dt, goal):
        control, done = super().step(msg, st, dt, goal)
        if (control is None or control.brake != 0.10 or self.plan is not None
                or not self.stationary or self.failure or self.marking_stopped):
            return control, done
        gap = self.stationary["last_feedback"]["closest_obstacle_m"]
        speed = abs(st.v)
        # Keep the original sweep reserve and reserve room for the measured
        # brake delay before requesting service pressure.
        service_need = 1.25 + 0.35 * speed + speed**2 / (2 * 0.95) + 0.08
        if gap is not None and gap > service_need:
            control.brake = clip(0.026 + 0.040 * speed, 0.026, 0.068)
        return control, done

    def _gear_interlock(self, gear, observed, speed, dt):
        if gear != self.travel_gear:
            self.travel_gear = gear
            self.forward = ContinuousForwardDrive()
            self.motion = ParkingDrive()
        return super()._gear_interlock(gear, observed, speed, dt)


class SmoothParallelTask(SmoothVerticalTask, ParallelPastTask):
    title = "22 平行泊车连续低速控制"
    # Preserve the guarded pre-alignment region with the longer swept approach.
    approach_cruise = 0.96
    trace_filename = "park22-motion.jsonl"

    def __init__(self, path, goal, sp, *, static, directory):
        super().__init__(path, goal, sp, static=static, directory=directory)
        self.maneuver = SmoothParallelManeuver()
