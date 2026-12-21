"""Explicit bounded worlds and fault schedules; no navigation policy."""
from __future__ import annotations

from copy import deepcopy
import math

from r2b4_orchestration.motion_simulation import motion_scenario, _number
from tools.nav2_navigation_probe import _ray_box

SCHEMA = "R2B4_LOCAL_NAVIGATION_SCENARIO_V1"
FAULTS = {"lidar_drop", "lidar_delay", "imu_drop", "encoder_drop", "command_loss",
          "nav2_loss", "tf_drop", "process_pause", "process_exit", "cpu_load"}
TARGETS = {"slam", "slam_bridge", "bridge", "controller_server", "planner_server",
           "behavior_server", "bt_navigator", "lifecycle_manager", "following_server",
           "following_bridge", "following_lifecycle_manager"}


def validate(value):
    value = deepcopy(value)
    extra = {"schema", "behavior", "walls", "moving_obstacles", "person", "faults", "expect", "provenance", "map_origin", "lidar_scan_duration_s", "skill_phases", "camera_hz"}
    if not isinstance(value, dict) or value.get("schema") != SCHEMA:
        raise ValueError("expected " + SCHEMA)
    if value.get("behavior", "navigate") not in {"navigate", "roomcruise", "followperson", "faceperson"}:
        raise ValueError("behavior must be navigate, roomcruise, followperson or faceperson")
    plant = motion_scenario({k: v for k, v in value.items() if k not in extra}, maximum_duration_s=120.)
    if plant["v3_overrides"]:
        raise ValueError("use an explicit config overlay, not scenario v3_overrides")
    result = {**plant, "schema": SCHEMA, "behavior": value.get("behavior", "navigate")}
    if "camera_hz" in value:
        result["camera_hz"] = _number(value["camera_hz"], "camera_hz", 1., 30.)
    if result["behavior"] in {"followperson", "faceperson"}:
        person = value.get("person")
        fields = {"x_m", "y_m", "vx_mps", "vy_mps", "radius_m"}
        if (not isinstance(person, dict) or not fields | {"occlusion_s"} <= set(person)
                or set(person) - fields - {"occlusion_s", "stop_s", "confidence_s"}):
            raise ValueError("followperson requires person x_m,y_m,vx_mps,vy_mps,radius_m,occlusion_s")
        result["person"] = {key: _number(person[key], "person."+key,
            .05 if key == "radius_m" else -20., .5 if key == "radius_m" else 20.) for key in sorted(fields)}
        spans = []
        for span in _rows(person["occlusion_s"], "person.occlusion_s", 8):
            if not isinstance(span, list) or len(span) != 2:
                raise ValueError("person occlusion requires [start_s,end_s] intervals")
            start, end = [_number(v, "person.occlusion_s", 0., plant["duration_s"]) for v in span]
            if start >= end or spans and start < spans[-1][1]:
                raise ValueError("person occlusions must be ordered, disjoint positive intervals")
            spans.append([start, end])
        result["person"]["occlusion_s"] = spans
        confidence_spans = []
        for span in _rows(person.get("confidence_s", []), "person.confidence_s", 8):
            if not isinstance(span, list) or len(span) != 3:
                raise ValueError("person confidence requires [start_s,end_s,confidence] intervals")
            start, end = [_number(v, "person.confidence_s", 0., plant["duration_s"]) for v in span[:2]]
            confidence = _number(span[2], "person.confidence", 0., 1.)
            if start >= end or confidence_spans and start < confidence_spans[-1][1]:
                raise ValueError("person confidence intervals must be ordered and disjoint")
            confidence_spans.append([start, end, confidence])
        result["person"]["confidence_s"] = confidence_spans
        if "stop_s" in person:
            result["person"]["stop_s"] = _number(person["stop_s"], "person.stop_s", 0., plant["duration_s"])
    elif "person" in value:
        raise ValueError("person requires followperson or faceperson behavior")
    if "skill_phases" in value:
        phases = value["skill_phases"]
        if (not isinstance(phases, list) or not 2 <= len(phases) <= 4 or "person" not in result):
            raise ValueError("skill_phases requires 2..4 phases in a person scenario")
        result["skill_phases"] = []
        for phase in phases:
            if (not isinstance(phase, dict) or set(phase) != {"behavior", "duration_s"}
                    or phase["behavior"] not in {"face_person", "follow_person", "room_cruise"}):
                raise ValueError("unsupported validation phase")
            result["skill_phases"].append({"behavior": phase["behavior"],
                "duration_s": _number(phase["duration_s"], "phase.duration_s", .1, 30)})
        if sum(phase["duration_s"] for phase in result["skill_phases"]) > plant["duration_s"]:
            raise ValueError("phase execution durations exceed scenario budget")
    result["lidar_scan_duration_s"] = _number(value.get("lidar_scan_duration_s", 0.),
        "lidar_scan_duration_s", 0., .1)
    origin = value.get("map_origin", [0., 0., 0.])
    if not isinstance(origin, list) or len(origin) != 3:
        raise ValueError("map_origin requires map-frame [x, y, yaw] truth of the virtual local origin")
    result["map_origin"] = [_number(v, "map_origin", -100, 100) for v in origin]
    result["walls"] = []
    for box in _rows(value.get("walls", []), "walls", 64):
        if not isinstance(box, list) or len(box) != 4:
            raise ValueError("walls must be [xmin,ymin,xmax,ymax] rectangles")
        box = [_number(v, "wall", -20, 20) for v in box]
        if box[0] >= box[2] or box[1] >= box[3]:
            raise ValueError("wall rectangle must have positive area")
        result["walls"].append(box)
    result["moving_obstacles"] = []
    for row in _rows(value.get("moving_obstacles", []), "moving_obstacles", 8):
        if not isinstance(row, dict) or set(row) != {"x_m", "y_m", "radius_m", "vx_mps", "vy_mps"}:
            raise ValueError("moving obstacle requires x_m,y_m,radius_m,vx_mps,vy_mps")
        result["moving_obstacles"].append({k: _number(v, k, .02 if k == "radius_m" else -20,
                                                     1 if k == "radius_m" else 20) for k, v in row.items()})
    result["faults"] = []
    for row in _rows(value.get("faults", []), "faults", 32):
        if not isinstance(row, dict) or set(row) - {"kind", "start_s", "duration_s", "delay_s", "target"}:
            raise ValueError("invalid fault fields")
        if row.get("kind") not in FAULTS:
            raise ValueError("unsupported fault kind")
        fault = {"kind": row["kind"], "start_s": _number(row.get("start_s"), "fault.start_s", 0, plant["duration_s"]),
                 "duration_s": _number(row.get("duration_s", .5), "fault.duration_s", .02, plant["duration_s"])}
        if fault["start_s"] + fault["duration_s"] > plant["duration_s"]:
            raise ValueError("fault must end inside scenario duration")
        if row["kind"] == "lidar_delay":
            fault["delay_s"] = _number(row.get("delay_s", .2), "delay_s", .02, 2)
        elif "delay_s" in row:
            raise ValueError("delay_s only applies to lidar_delay")
        if row["kind"] in {"process_pause", "process_exit"}:
            if row.get("target") not in TARGETS:
                raise ValueError("fault target must name an owned simulation process")
            fault["target"] = row["target"]
        elif "target" in row:
            raise ValueError("target only applies to process faults")
        result["faults"].append(fault)
    expected = value.get("expect", {})
    if not isinstance(expected, dict) or set(expected) - {"goal_reached", "minimum_path_m", "maximum_stationary_s"}:
        raise ValueError("invalid expect fields")
    result["expect"] = {"goal_reached": expected.get("goal_reached", result["behavior"] == "navigate"),
                        "minimum_path_m": _number(expected.get("minimum_path_m", 0), "minimum_path_m", 0, 100),
                        "maximum_stationary_s": _number(expected.get("maximum_stationary_s", 10), "maximum_stationary_s", .02, 30)}
    if type(result["expect"]["goal_reached"]) is not bool:
        raise ValueError("goal_reached must be boolean")
    if "provenance" in value:
        result["provenance"] = value["provenance"]
    return result


def _rows(value, name, limit):
    if not isinstance(value, list) or len(value) > limit:
        raise ValueError(f"{name} must be a list of at most {limit} items")
    return value


def builtin(name="room"):
    value = {"schema": SCHEMA, "kind": "differential_drive", "environment_id": name,
             "duration_s": 20., "seed": 7, "goal": {"x_m": 1., "y_m": .0},
             "room": {"x_min_m": -2., "y_min_m": -2., "x_max_m": 4., "y_max_m": 2.}}
    if name == "corridor":
        value.update(room={"x_min_m": -1., "x_max_m": 4., "y_min_m": -.45, "y_max_m": .45})
    elif name == "dead_end":
        value.update(behavior="roomcruise", walls=[[1.5, -.8, 1.7, .8], [-.5, .8, 1.7, 1.0], [-.5, -1., 1.7, -.8]])
    elif name == "moving_obstacle":
        value.update(moving_obstacles=[dict(x_m=.7, y_m=-1., radius_m=.2, vx_mps=0., vy_mps=.1)])
    elif name == "lidar_dropout":
        value.update(faults=[dict(kind="lidar_drop", start_s=3., duration_s=1.)])
    elif name == "explore":
        value.update(behavior="roomcruise", expect={"minimum_path_m": .1, "maximum_stationary_s": 15.})
    elif name == "face_person":
        value.update(behavior="faceperson", duration_s=8.,
            person=dict(x_m=1.8, y_m=.6, vx_mps=0., vy_mps=.04, radius_m=.18, occlusion_s=[]),
            expect={"minimum_path_m": 0., "maximum_stationary_s": 8.})
    elif name == "patrol_greet":
        value.update(behavior="followperson", duration_s=30., camera_hz=4.,
            person=dict(x_m=3.2, y_m=.1, vx_mps=0., vy_mps=0., radius_m=.18, occlusion_s=[]),
            expect={"minimum_path_m": .2, "maximum_stationary_s": 15.})
    elif name == "composed":
        value.update(behavior="followperson", duration_s=15.,
            person=dict(x_m=1.8, y_m=.3, vx_mps=.03, vy_mps=0., radius_m=.18, occlusion_s=[]),
            skill_phases=[{"behavior": "face_person", "duration_s": 2.},
                          {"behavior": "follow_person", "duration_s": 3.},
                          {"behavior": "room_cruise", "duration_s": 3.}],
            expect={"minimum_path_m": .05, "maximum_stationary_s": 15.})
    elif name in {"follow_person", "follow_person_occluded"}:
        value.update(behavior="followperson", duration_s=12.,
            person=dict(x_m=1.8, y_m=0., vx_mps=.08, vy_mps=.02, radius_m=.18,
                occlusion_s=[[4., 5.]] if name == "follow_person_occluded" else []),
            expect={"minimum_path_m": .15, "maximum_stationary_s": 5.})
    elif name != "room":
        raise ValueError("unknown built-in scenario: " + name)
    return validate(value)


BUILTINS = ("room", "corridor", "dead_end", "moving_obstacle", "lidar_dropout", "explore",
            "follow_person", "follow_person_occluded", "face_person", "composed", "patrol_greet")


class World:
    def __init__(self, scenario, body_bounds):
        self.scenario, self.body_bounds = scenario, body_bounds
        room = scenario["room"]
        self.room = (room["x_min_m"], room["y_min_m"], room["x_max_m"], room["y_max_m"])

    def person_position(self, elapsed):
        person = self.scenario.get("person")
        if person is None:
            return None
        elapsed = max(0., elapsed)
        if "stop_s" in person:
            elapsed = min(elapsed, person["stop_s"])
        return person["x_m"]+person["vx_mps"]*elapsed, person["y_m"]+person["vy_mps"]*elapsed

    def circles(self, elapsed):
        elapsed = max(0., elapsed)  # Rolling rays before mission start see the initial world.
        person = self.person_position(elapsed)
        return [*self.scenario["obstacles"], *([] if person is None else [
            dict(x_m=person[0], y_m=person[1], radius_m=self.scenario["person"]["radius_m"])]), *[
            {"x_m": row["x_m"] + row["vx_mps"] * elapsed,
             "y_m": row["y_m"] + row["vy_mps"] * elapsed, "radius_m": row["radius_m"]}
            for row in self.scenario["moving_obstacles"]]]

    def ray(self, x, y, angle, elapsed):
        dx, dy = math.cos(angle), math.sin(angle)
        distance = _ray_box(x, y, dx, dy, self.room)
        for box in self.scenario["walls"]:
            distance = min(distance, _ray_box(x, y, dx, dy, box))
        for row in self.circles(elapsed):
            cx, cy = x - row["x_m"], y - row["y_m"]
            projection = cx * dx + cy * dy
            discriminant = projection**2 - (cx*cx + cy*cy - row["radius_m"]**2)
            if discriminant >= 0 and -projection + math.sqrt(discriminant) >= 0:
                distance = min(distance, max(0., -projection - math.sqrt(discriminant)))
        return max(0., distance)

    def clearance(self, x, y, yaw, elapsed):
        rear, front, right, left = self.body_bounds
        c, s = math.cos(yaw), math.sin(yaw)
        polygon = [(x+c*a-s*b, y+s*a+c*b) for a, b in ((rear,right),(front,right),(front,left),(rear,left))]
        distance = min(min(px-self.room[0], self.room[2]-px, py-self.room[1], self.room[3]-py) for px, py in polygon)
        for row in self.circles(elapsed):
            a, b = row["x_m"]-x, row["y_m"]-y
            bx, by = c*a+s*b, -s*a+c*b
            distance = min(distance, math.hypot(max(rear-bx, 0., bx-front), max(right-by, 0., by-left))-row["radius_m"])
        minx, maxx = min(px for px, py in polygon), max(px for px, py in polygon)
        miny, maxy = min(py for px, py in polygon), max(py for px, py in polygon)
        for box in self.scenario["walls"]:
            # AABB distance is a lower bound on rectangle distance. Far cells
            # cannot change the current minimum; retain exact SAT/edge checks
            # for every possible closer obstacle or collision.
            if distance > 0. and math.hypot(max(minx-box[2], box[0]-maxx, 0.),
                    max(miny-box[3], box[1]-maxy, 0.)) >= distance:
                continue
            other = [(box[0],box[1]),(box[2],box[1]),(box[2],box[3]),(box[0],box[3])]
            separated = False
            for ax, ay in ((1.,0.),(0.,1.),(c,s),(-s,c)):
                one, two = [ax*a+ay*b for a,b in polygon], [ax*a+ay*b for a,b in other]
                separated |= max(one) < min(two) or max(two) < min(one)
            if not separated:
                return min(0., distance)
            for points, edges in ((polygon, other), (other, polygon)):
                for point in points:
                    for a, b in zip(edges, edges[1:]+edges[:1]):
                        distance = min(distance, _segment_distance(point, a, b))
        return distance


def _segment_distance(point, a, b):
    dx, dy = b[0]-a[0], b[1]-a[1]
    t = max(0., min(1., ((point[0]-a[0])*dx+(point[1]-a[1])*dy)/(dx*dx+dy*dy)))
    return math.hypot(point[0]-a[0]-t*dx, point[1]-a[1]-t*dy)
