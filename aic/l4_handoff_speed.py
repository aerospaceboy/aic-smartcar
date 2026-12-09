"""L4-only separation of public limits, target speeds and handoff braking."""

import math

from metacar import GearMode, VehicleControl

from .continuous import _angle_difference
from .params import SPEED_LIMIT_KMH
from .tasks import read_speed_limit


DEFAULT_ROAD_LIMIT = SPEED_LIMIT_KMH / 3.6
MEASURED_SPEED_MARGIN = .15
ROLLING_WINDOW_S = .40
COMFORT_DECEL_MPS2 = 1.8


def road_limit(msg, previous=DEFAULT_ROAD_LIMIT):
    posted = read_speed_limit(msg)
    return min(DEFAULT_ROAD_LIMIT, previous, posted if posted is not None else math.inf)


def comfortable_brake(st, car, speed_target, dt):
    """Use the measured service brake and acceleration to ease out of torque."""
    error = max(0., st.v - speed_target)
    decel = min(COMFORT_DECEL_MPS2, .35 + 1.5 * error)
    brake = decel / 48. if error > .10 and st.a > -decel else 0.
    slew = .20 * min(max(dt, .001), .05)
    return min(COMFORT_DECEL_MPS2 / 48., max(0., car.brake - slew, min(brake, car.brake + slew)))


def limit_cruise_overshoot(output, st, car, dt):
    if st.v > output.v_target + .10 and output.vc.gear == car.gear == GearMode.DRIVE:
        output.vc.throttle = 0.
        output.vc.brake = comfortable_brake(st, car, output.v_target, dt)
    return output


def parked_handoff_budget(speed):
    return max(6., ROLLING_WINDOW_S + max(0., speed) / 1.3 + 2.)


def pending_handoff_control(msg, st, *, coasting, clear):
    car = msg.main_vehicle
    if abs(st.v) < .06 and car.throttle <= .002:
        return VehicleControl(gear=GearMode.PARKING)
    steering = getattr(car, "steering", math.nan)
    if car.gear == GearMode.DRIVE and math.isfinite(steering):
        brake = car.brake if coasting and clear else comfortable_brake(st, car, 0., 1. / 30) if clear else .13
        return VehicleControl(gear=GearMode.DRIVE, brake=brake, steering=steering)
    return VehicleControl(gear=car.gear, brake=.13)


def bounded_forward_increment(last, st, dt, wall_gap, *, slack=.038):
    """Only admit a bounded pose/time mismatch for a second timestamp check."""
    dx, dy = st.x - last.x, st.y - last.y
    forward = dx * math.cos(last.yaw) + dy * math.sin(last.yaw)
    lateral = dy * math.cos(last.yaw) - dx * math.sin(last.yaw)
    delay = max(dt + slack, min(wall_gap, dt + .075)) if 0. < wall_gap <= .30 else dt + slack
    if (not 0. < dt <= .14 or not 0. < forward <= max(last.v, st.v) * delay + .05
            or abs(lateral) > .10 or abs(st.v - last.v) > .40
            or abs(_angle_difference(st.yaw, last.yaw)) > math.radians(2.)):
        return None
    return forward


class MotionClockPair:
    """Keep at most a brief interval of checked travel awaiting its SDK clock."""

    def __init__(self, st, forward, dt, previous_speed, wall_gap):
        self.prior = {"detected_t": st.sim_t, "forward_m": round(forward, 3), "dt_s": round(dt, 4),
                      "speed_mps": round((previous_speed + st.v) / 2., 3), "receive_gap_s": round(wall_gap, 4)}
        self.error = forward - (previous_speed + st.v) * dt / 2.

    def add(self, st, forward, dt, previous_speed):
        self.error += forward - (previous_speed + st.v) * dt / 2.
        if abs(self.error) <= .13:
            self.prior["recovered_t"] = st.sim_t
            return True
        return False

    def expired(self, st):
        return st.sim_t - self.prior["detected_t"] >= .14
