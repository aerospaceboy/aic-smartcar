"""AI-assisted training probe for stopped L4/L5 SDK recovery and handoff."""

from collections import Counter
import math

from metacar import GearMode

from .continuous import ContinuousRecoveryProbe
from .l5_junction_survey import L5GuardedJunctionSurvey
from .path_tools import project_segment
from .tasks import TaskOutput


ROUTE_EPOCH_MODES = ("guarded-route-epoch", "guarded-route-epoch-retry")
RECOVERY_PAIRS = {"lianxu4": ("连续转弯", "环岛驶入、驶出"),
                  "lianxu5": ("环形转弯", "绿灯禁行")}


class ParkedWindow:
    """Require fresh SDK samples, position stability, and elapsed time on both clocks."""

    def __init__(self):
        self.first = self.last = None
        self.count = 0

    def add(self, now, st, condition, raw_clock=0.0):
        if not condition or not math.isfinite(raw_clock):
            self.first = self.last = None
            self.count = 0
            return
        sample = now, st.sim_t, (st.x, st.y), raw_clock
        if (self.last is None or not 0 < now - self.last[0] <= .25
                or not 0 < st.sim_t - self.last[1] <= .20
                or not 0 < raw_clock - self.last[3] <= .20
                or math.dist(sample[2], self.first[2]) > .30):
            self.first = sample
            self.count = 0
        self.last = sample
        self.count += 1

    def ready(self, seconds, samples):
        return (self.count >= samples and self.last[0] - self.first[0] >= seconds
                and self.last[1] - self.first[1] >= seconds
                and self.last[3] - self.first[3] >= seconds)


class RouteEpochRecovery(L5GuardedJunctionSurvey):
    """A single qualified skip, with optional retry for persistent old-pose evidence."""

    supported_scenes = frozenset(RECOVERY_PAIRS)

    braked_spawn = None

    def __init__(self, scene, mode):
        if scene not in self.supported_scenes or mode not in ROUTE_EPOCH_MODES:
            raise ValueError("Unsupported stopped route recovery experiment")
        super().__init__()
        self.scene = scene
        self.allow_retry = mode == ROUTE_EPOCH_MODES[1]
        self.evidence.update(mode=mode, parked_route_epoch_verified=False, active_retry_count=0)
        self.pre_request = ParkedWindow()
        self.mismatch = ParkedWindow()
        self.entry_stop = ParkedWindow()
        self.source_prefix = self.retry_prefix = ()
        self.after_skip_sim_t = None
        self.last_target_clock = None
        self.retry_reset_clock = None
        self.saw_target_pose = False

    @staticmethod
    def _park_feedback(msg, st):
        car = msg.main_vehicle
        return (car.gear == GearMode.PARKING and abs(st.v) < .06 and abs(st.a) <= .2
                and 0 <= car.throttle <= .002 and car.brake >= .02
                and all(math.isfinite(value) for value in (st.x, st.y, st.yaw, st.sim_t)))

    @staticmethod
    def _prefix(msg):
        points = tuple((p.x, p.y, p.z) for p in msg.trajectory[:20])
        return points if len(points) >= 3 and all(math.isfinite(v) for point in points for v in point) else ()

    def step(self, api, task, msg, st, normal, *, now, sdk_running):
        if self.request_at is None and sdk_running and (self.failure_at is not None or normal.failure):
            self.pre_request.add(now, st, self._park_feedback(msg, st), float(msg.scene_status.used_time))
            if self.failure_at is not None and not self.pre_request.ready(.20, 4):
                control = self._safe_control(msg, st)
                if now - self.failure_at >= 4.0:
                    return self._finish(control, "park_epoch_unconfirmed", "没有连续新鲜P挡与制动反馈")
                return TaskOutput(control, note="等待连续新鲜P挡与制动反馈")
        return super().step(api, task, msg, st, normal, now=now, sdk_running=sdk_running)

    def _prepare(self, task, msg, st):
        index = self.current_index
        if index is None or not 0 <= index < len(task.elements) - 1:
            return "没有可唯一核验的下一公开元素"
        current, next_element = task.elements[index:index + 2]
        if ((current.name, next_element.name) != RECOVERY_PAIRS.get(self.scene)
                or not task.element_records[index].timeout_observed
                or not set(range(index)).issubset(task.elements_completed)
                or index in task.elements_completed):
            return "公开元素身份、真实超时及已完成前驱尚未同时成立"
        return self._prepare_public_transition(task, msg, st, next_element)

    def _prepare_public_transition(self, task, msg, st, next_element):
        if not self.pre_request.ready(.20, 4) or not self._park_feedback(msg, st):
            return "公开P挡与连续制动确认不足"
        deadline, clock = float(msg.scene_status.time_limit), float(msg.scene_status.used_time)
        if not math.isfinite(deadline) or not deadline > clock + 3.0:
            return "当前元素时限未核验或临近自动回退"
        reason = ContinuousRecoveryProbe._prepare(self, task, msg, st)
        if reason:
            return reason
        self.target_route = self._locate_route(task.sections, next_element)
        if self.target_route is None:
            return "下一元素的公开起终点未唯一匹配正向路段"
        self.entry.moved_route, self.entry.target_index = self.target_route, self.target_index
        self.source_prefix = self._prefix(msg)
        index, _, lo, hi = self.target_route
        self.evidence["directed_sdk_route_section"] = {
            "section": index + 1, "start_s_m": round(lo, 3), "end_s_m": round(hi, 3),
        }
        return None

    def _acknowledged(self, task, msg, st):
        clock = float(msg.scene_status.used_time)
        return (self.evidence.get("request_frame_send_completed", False) and 0 <= clock <= 1.5
                and st.sim_t > self.evidence["request_pose"]["elapsed_s"]
                and super()._acknowledged(task, msg, st))

    def _after_confirmation(self, api, task, msg, st, control, parked, now):
        if self.after_skip_sim_t is None:
            self.after_skip_sim_t = st.sim_t
            self._sample("skip_identity_observed", task, msg, st)
        target = task.elements[self.target_index]
        if not self._matches(target, msg.scene_status) or api.get_scene_static_data() is not task.static:
            return self._finish(control, "route_epoch_identity_lost", "后续公开元素身份或底图一致性消失")
        raw = float(msg.scene_status.used_time)
        if not math.isfinite(raw) or raw < 0:
            return self._finish(control, "route_epoch_clock_missing", "缺少可核验的当前元素时钟")
        if self.retry_at is not None:
            return self._wait_for_retry(task, msg, st, control, now, raw)
        if self.last_target_clock is not None and raw + .05 < self.last_target_clock:
            return self._finish(control, "unexpected_clock_reset", "未发重开时目标时钟发生回退")
        self.last_target_clock = raw
        if now - self.confirmed_at >= 4.0 or st.sim_t - self.after_skip_sim_t >= 6.0:
            return self._finish(control, "route_epoch_unverified", "目标路线世代未核验，驻车退出")

        outcome = self._verified_entry(task, msg, st, control, now, self.source_prefix)
        if outcome is not None:
            return outcome
        if not self.allow_retry or self.saw_target_pose:
            return TaskOutput(control, note="保持驻车，等待可独立核验的目标路线世代")

        _, path, lo, hi = self.target_route
        position = st.x, st.y
        projected = project_segment(path, *position, lo, hi)
        old_pose = math.dist(position, self.evidence["request_pose"]["xy_m"]) <= .30
        off_route = projected is not None and math.dist(position, path.point_at(projected[0])) > 5.0
        prefix = self._prefix(msg)
        old_prefix = not prefix or prefix == self.source_prefix or math.dist(position, prefix[0][:2]) <= 3.0
        self.mismatch.add(now, st, self._park_feedback(msg, st) and old_pose and off_route and old_prefix, raw)
        if not self.mismatch.ready(1.0, 6) or raw < 1.0:
            return TaskOutput(control, note="保持驻车，复核是否持续留在与新公开路线不符的旧位")
        if not float(msg.scene_status.time_limit) > raw + 3.0:
            return self._finish(control, "retry_near_deadline", "剩余时限不足以区分主动重开")

        self.retry_at, self.retry_clock = now, raw
        self.retry_prefix = prefix
        self.evidence.update(state="requesting_retry", sdk_calls=2, active_retry_count=1,
                             retry_request=self._sample("persistent_wrong_pose", task, msg, st))
        api.retry_level()
        self.evidence["state"] = "waiting_for_retry_evidence"
        return TaskOutput(control, note="持续原地错位已核验，单次公开同元素重开已排入控制帧")

    def _wait_for_retry(self, task, msg, st, control, now, raw):
        if now - self.retry_at >= 4.0:
            return self._finish(control, "retry_route_epoch_unverified", "主动重开未核验新时钟及路线世代")
        if not self.evidence.get("retry_frame_send_completed"):
            return TaskOutput(control, note="等待公开重开所在控制帧确认")
        if self.retry_reset_clock is None:
            if not (raw <= 1.5 and raw + .20 < self.retry_clock):
                return TaskOutput(control, note="等待同一公开元素的新时钟")
            self.retry_reset_clock = raw
            self.last_target_clock = raw
            self._sample("retry_clock_rollback_observed", task, msg, st)
        elif raw + .05 < self.last_target_clock:
            return self._finish(control, "additional_clock_reset", "重开后再次出现未关联时钟回退")
        self.last_target_clock = raw
        outcome = self._verified_entry(task, msg, st, control, now, self.retry_prefix)
        return outcome or TaskOutput(control, note="重开时钟已核验，等待对应的真实位姿与方向")

    def _verified_entry(self, task, msg, st, control, now, old_prefix):
        target = task.elements[self.target_index]
        position = st.x, st.y
        start_limit = self.braked_spawn.start_limit(task, msg, st, self) if self.braked_spawn is not None else 3.
        near_start = math.dist(position, (target.start_point.x, target.start_point.y)) <= start_limit
        moved = math.dist(position, self.evidence["request_pose"]["xy_m"]) > 5.0
        self.saw_target_pose |= near_start and moved
        prefix = self._prefix(msg)
        credible = near_start and moved and prefix and prefix != old_prefix
        self.entry_stop.add(now, st, bool(credible) and self._park_feedback(msg, st), float(msg.scene_status.used_time))
        if not self.entry_stop.ready(.30, 5):
            return None
        readiness, reason = self.entry._entry_geometry(task, msg, st, start_limit_m=start_limit)
        if readiness is None:
            self.evidence["last_entry_refusal"] = reason
            self.entry_stop.add(now, st, False)
            return None
        self._sample("parked_route_epoch_verified", task, msg, st)
        self.evidence.update(parked_route_epoch_verified=True, verified_entry_lane=readiness[1],
                             published_obstacles_by_type=dict(Counter(o.type.name for o in msg.obstacles)),
                             obstacle_coverage_verified=False)
        return self._handoff_verified_entry(task, msg, st, control, readiness, now)

    def _handoff_verified_entry(self, task, msg, st, control, readiness, now):
        if self.scene == "lianxu5":
            return self._start_stop_line_survey(task, msg, st, control, readiness)
        return self._finish(control, "roundabout_parked_epoch_verified", "环岛真实起点已核验，完整走廊与动态冲突未核验")
