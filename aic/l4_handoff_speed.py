"""L4-only separation of public limits, target speeds and handoff braking."""

import math

from metacar import GearMode, VehicleControl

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
