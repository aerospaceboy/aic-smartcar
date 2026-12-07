"""Apply the tested low-speed actuators to the parallel slot geometry."""
from .park21_service import ContinuousForwardDrive, ParkingDrive, SmoothVerticalManeuver, SmoothVerticalTask
from .parking_parallel import ParallelAdjustment, ParallelPastTask


class SmoothParallelManeuver(SmoothVerticalManeuver, ParallelAdjustment):
    def __init__(self):
        super().__init__()
        self.travel_gear = None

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
