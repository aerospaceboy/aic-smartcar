"""Associate a straight signal with its visible three-head assembly through a live phase change."""
from __future__ import annotations

import math
from collections import deque
from itertools import combinations

import cv2
import numpy as np


def projection(cam, st, xy, *, expected_fov=60.0, horizontal_scale=.665):
    # Effective horizontal focal length fitted to eight mast bearings in the two
    # archived approach views. Only the checked front camera profile is supported.
    if ((cam.image_width, cam.image_height) != (640, 480) or abs(cam.fov - expected_fov) > .2
            or max(abs(v) for v in (cam.orientation.ori_x, cam.orientation.ori_y, cam.orientation.ori_z)) > .2):
        return None
    c, s = math.cos(st.yaw), math.sin(st.yaw)
    dx, dy = xy[0] - st.x, xy[1] - st.y
    depth = c * dx + s * dy - cam.position.x
    if depth <= .5:
        return None
    left = -s * dx + c * dy - cam.position.y
    k = cam.intrinsic_matrix
    return k[2] - horizontal_scale * k[0] * left / depth, k[5] + k[4] * cam.position.z / depth, depth


def signal_mount(msg, lane, x0, y0, yaw):
    """Unique near-mouth roadside support whose published arm spans the receiving lane."""
    c, s = math.cos(yaw), math.sin(yaw)
    matches = []
    for group in msg.traffic_light_groups:
        for light in group.traffic_lights:
            p = light.position
            dx, dy = p.x - x0, p.y - y0
            along, lateral = c * dx + s * dy, -s * dx + c * dy
            if light.road_id != lane.road_id or abs(along) > lane.width or lateral >= -lane.width / 2:
                continue
            fixtures = [o for o in msg.obstacles if o.type.name == "STATIC"
                        and math.hypot(o.pos_x - p.x, o.pos_y - p.y) < .10]
            if len(fixtures) != 1:
                continue
            o = fixtures[0]
            arm_yaw = -math.radians(o.ori_z)
            span, pole = max(o.length, o.width), min(o.length, o.width)
            if (math.sin(arm_yaw - yaw) > .92 and 0 < pole < 1.0 and o.height > 3.5
                    and -lateral + lane.width / 2 < span):
                matches.append((light, o))
    return matches[0] if len(matches) == 1 else (None, None)


def read_heads(gray, pitch_center, span_px, depth, threshold=125, focal_y=415.7):
    """Resolve the three upright housings on the arm, excluding the roadside pole."""
    height, width = gray.shape
    focus = min(70, max(12, round(span_px)))
    left, right = max(0, round(pitch_center) - focus), min(width, round(pitch_center) - 3)
    # Optical search uses physical head heights above a roof camera.
    top = max(0, math.floor(height / 2 - focal_y * 6.7 / depth))
    bottom = min(height, math.ceil(height / 2 - focal_y * 1.55 / depth))
    if right - left < 12 or bottom - top < 7:
        return None
    _, _, components, _ = cv2.connectedComponentsWithStats((gray[top:bottom, left:right] < threshold).astype('uint8'))
    boxes = sorted((int(x + left), int(y + top), int(w), int(h))
                   for x, y, w, h, a in components[1:] if w >= 2 and h > w and h >= 4 and a >= 8)
    triples = []
    for a, b, c in combinations(boxes, 3):
        centers = [x + w // 2 for x, y, w, h in (a, b, c)]
        gaps = np.diff(centers)
        h = (a[3] + c[3]) / 2
        if (max(abs(a[1] - c[1]), abs(a[1] + a[3] - c[1] - c[3])) <= 2
                and abs(b[1] + b[3] - a[1] - a[3]) <= 3
                and min(gaps) >= max(3, .38 * h) and max(gaps) < 1.55 * h
                and .85 * h < pitch_center - centers[2] < 3.6 * h):
            triples.append((centers, round((a[1] + c[1]) / 2), round(h)))
    if len(triples) != 1:
        if not triples and threshold == 125:
            return read_heads(gray, pitch_center, span_px, depth, threshold=106, focal_y=focal_y)
        return None
    centers, y, h = triples[0]
    tile = max(1, round(h / 5))
    samples = [[float(gray[row:row+tile, x-1:x+2].mean()) for row in (y, y+h-tile-1)]
               for x in centers]
    return centers, y, h, np.array(samples)


class HeadWitness:
    expected_fov = 60.0
    horizontal_scale = .665
    focal_y = 415.7

    def _project(self, cam, st, xy):
        return projection(cam, st, xy, expected_fov=self.expected_fov, horizontal_scale=self.horizontal_scale)

    def __init__(self):
        self.identity = None
        self.pose = None
        self.samples = {}
        self.established = False
        self.proof = {}
        self.road_view = -math.inf
        self.arm_clear = False
        self.last_optical_match = -math.inf
        self.last_assembly = -math.inf
        self.stationary_since = None
        self.references = {}

    def _lamp_centers(self, centers):
        return (centers,)

    def observe(self, msg, st, frames, light, mast, mouth, end, left, half_width):
        if light is None:
            return None
        identity = (light.id, light.road_id, light.position.x, light.position.y)
        if self.identity != identity:
            self.__init__()
            self.identity = identity
        cams = {cam.id: cam for cam in msg.sensor.ego_rgb_cams}
        for fr in frames:
            cam, im = cams.get(fr.id), fr.frame
            if cam is None or im is None or im.shape != (cam.image_height, cam.image_width, 3):
                continue
            base = self._project(cam, st, (mast.pos_x, mast.pos_y))
            if not base:
                continue
            gray = cv2.cvtColor(im, cv2.COLOR_BGR2GRAY)
            # Ground support on both sides of the body and at the entrance,
            # midpoint and far edge. Explicit occlusion checks run in the traffic model.
            points = [self._project(cam, st, (mouth[0]+f*(end[0]-mouth[0])+a*left[0]*half_width,
                                          mouth[1]+f*(end[1]-mouth[1])+a*left[1]*half_width))
                      for f in (0, .5, 1) for a in (-1, 0, 1)]
            if all(p is not None and 3 <= p[0] < cam.image_width-3 and 3 <= p[1] < cam.image_height-3
                   for p in points):
                ground = np.array([np.median(im[round(p[1])-1:round(p[1])+2,
                                                round(p[0])-1:round(p[0])+2], axis=(0, 1)) for p in points])
                # Use the same image's unobstructed road and sky as references.
                # Distant asphalt can be mildly blue in the decoded camera.
                road_ref = np.median(im[330:352,308:332], axis=(0,1))
                sky_ref = np.median(im[110:135,308:332], axis=(0,1))
                blue_road, blue_sky = road_ref[0]-road_ref[2], sky_ref[0]-sky_ref[2]
                if (blue_sky-blue_road > 32 and np.all(ground[:,0]-ground[:,2] < (blue_sky+blue_road)/2)
                        and np.all(ground.mean(axis=1) > 45)):
                    self.road_view = st.sim_t
            arm_span_px = self.horizontal_scale * cam.intrinsic_matrix[0] * max(mast.length, mast.width) / base[2]
            data = read_heads(gray, base[0], arm_span_px, base[2], 125, self.focal_y)
            stationary = abs(st.v) <= .025
            pose = (st.x, st.y, st.yaw)
            if not stationary or self.pose is None or math.dist(pose[:2], self.pose[:2]) > .035 or abs(pose[2]-self.pose[2]) > .002:
                self.samples.clear()
                self.references.clear()
                self.stationary_since = st.sim_t if stationary else None
                self.pose = pose if stationary else None
            locked = stationary and self.stationary_since is not None and st.sim_t-self.stationary_since >= .45
            if data is not None:
                xs,y,h,_ = data
                underside = cam.position.z + (cam.intrinsic_matrix[5]-y-h)*base[2]/cam.intrinsic_matrix[4]
                if underside >= msg.main_vehicle.height+.60:
                    self.arm_clear = True
                    self.last_assembly = st.sim_t
                    if locked:
                        key = (tuple(xs),y,h)
                        flanks = np.array([gray[y:y+h,x-1:x+2] for x in (xs[0],xs[2])],dtype=float)
                        # Each alignment comes from an actual unambiguous three-head observation.
                        # A later settled view can recover from one transient suspension pitch.
                        if key not in self.references:
                            self.references[key] = {}
                        self.references[key][light.straight_state.name] = flanks
            if not locked or light.straight_state.name not in ("GREEN","RED"):
                continue
            for (xs,y,h), templates in self.references.items():
                refs = np.array([gray[y:y+h,x-1:x+2] for x in (xs[0],xs[2])],dtype=float)
                if min(np.std(a) for a in refs)<8:
                    continue
                if not any(all(np.median(np.abs(a-b))<=12 for a,b in zip(refs,template))
                           for template in templates.values()):
                    continue
                underside = cam.position.z + (cam.intrinsic_matrix[5]-y-h)*base[2]/cam.intrinsic_matrix[4]
                if underside < msg.main_vehicle.height+.60:
                    continue
                self.last_assembly = st.sim_t
                tile = max(1,round(h/5))
                for centers in self._lamp_centers(xs):
                    if min(centers) < 1 or max(centers) >= gray.shape[1] - 1:
                        continue
                    value = np.array([[gray[j:j+tile,x-1:x+2].mean() for j in (y,y+h-tile-1)]
                                      for x in centers])
                    if self._compare(light, cam.id, st.sim_t, centers, y, h, value, underside, assembly=xs):
                        if centers != xs:
                            self.proof["assembly_centers_px"] = xs
                        return im
        return None

    def _phase_contrast(self, delta, samples):
        top_delta, bottom_delta = delta[1]
        controls = float(np.max(np.abs(delta[[0, 2]])))
        return min(top_delta, -bottom_delta) >= max(5., controls + 1.5)

    def _compare(self, light, camera_id, t, xs, y, h, value, underside, *, assembly):
        phase = light.straight_state.name
        key = (assembly, xs, y, h, light.left_state.name, light.right_state.name)
        by_phase = self.samples.setdefault(key,{})
        by_phase.setdefault(phase,deque(maxlen=12)).append((t,value))
        if not all(len(by_phase.get(k, ())) >= 3 and by_phase[k][-1][0] - by_phase[k][0][0] > .24
                   for k in ('RED', 'GREEN')):
            return False
        red, green = (np.median([v for _, v in by_phase[k]], axis=0) for k in ('RED', 'GREEN'))
        top_delta, bottom_delta = (red-green)[1]
        controls = float(np.max(np.abs((red-green)[[0, 2]])))
        if not self._phase_contrast(red - green, by_phase):
            return False
        current, other = (green, red) if phase == 'GREEN' else (red, green)
        if np.linalg.norm(value[1]-current[1]) + 2.0 >= np.linalg.norm(value[1]-other[1]):
            return False
        self.established = True
        self.last_optical_match = t
        self.proof = dict(light_id=light.id, road_id=light.road_id, t=t, phase=phase,
                          centers_px=xs, upper_y_px=y, height_px=h, arm_clearance_m=round(underside, 2),
                          upper_red_minus_green=round(top_delta, 2), lower_green_minus_red=round(-bottom_delta, 2),
                          reference_max_change=round(controls, 2), camera_id=camera_id)
        return True


class RegisteredPhaseWitness(HeadWitness):
    search_neighbor_centers = True

    def _lamp_centers(self, centers):
        # A dark housing is only a few pixels wide. Allow one pixel of
        # horizontal registration error, using the same shift for all three
        # heads and separate red/green sample histories for each alignment.
        if not self.search_neighbor_centers:
            return super()._lamp_centers(centers)
        return (centers, tuple(x + 1 for x in centers), tuple(x - 1 for x in centers))

    def _phase_contrast(self, delta, samples):
        if super()._phase_contrast(delta, samples):
            return True
        red, green = samples["RED"], samples["GREEN"]
        if any(len(bank) < 8 or bank[-1][0] - bank[0][0] < .55 for bank in (red, green)):
            return False
        # A neighbouring head's lower tile can vary independently of the
        # centre red tile. Compare controls at matching heights and also
        # require separated distributions across the stopped camera frames.
        side_change = np.max(np.abs(delta[[0, 2]]), axis=0)
        sign = np.array([1., -1.])
        if np.any(sign * delta[1] < np.maximum([3.5, 10.], side_change + 1.5)):
            return False
        red_center = np.array([values[1] * sign for _, values in red])
        green_center = np.array([values[1] * sign for _, values in green])
        separation = np.percentile(red_center, 25, axis=0) - np.percentile(green_center, 75, axis=0)
        return bool(np.all(separation >= [1.5, 8.]))
