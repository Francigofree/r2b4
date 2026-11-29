#!/usr/bin/env python3
"""Offline R2B4 MCAP -> Foxglove MCAP. Python >= 3.10; pip install mcap==1.4.0.

Usage: python3 r2b4_to_foxglove.py capture.mcap
       python3 r2b4_to_foxglove.py --self-test

Source basis: Francigofree/r2b4@6505acf5ad671cb0ac4e77baffc21e821c9ec1d8
v3/{mcap_capture,capture_encoding,capture_compaction,capture_behavior,
    capture_navigation,navigation_map_capture,local_costmap_capture,lidar_geometry,
    nav2_diagnostics}.py; v3/contracts/{messages,localization}.py.
Native JSON schemas follow foxglove-sdk/schemas/jsonschema and
https://docs.foxglove.dev/docs/sdk/schemas . No ROS, SDK, network, or robot access.

This is a derivative for visualization/analysis, NOT native Replay evidence.
The original MCAP remains authoritative. Never overwrite the source.
Original message bytes, topic, encoding, sequence, log and publish times are
copied; original metadata/attachments are copied. Container bytes, channel IDs,
indices and inferred schema IDs can differ. The source clock is monotonic, not UTC.
No missing sensor data, map, yaw, trajectory or ground truth is invented.
Derived topics carry source ordinals (MCAP sequence) and /foxglove/r2b4/lineage.
"""
from __future__ import annotations

import argparse
import base64
import hashlib
import json
import math
import os
import re
import struct
import sys
import tempfile
from collections import Counter
from pathlib import Path
# Foxglove dependencies (no venv)
sys.path.insert(0, str(Path.home() / ".local/share/r2b4-foxglove-deps"))

VERSION = "1.0.0"
SOURCE_REV = "6505acf5ad671cb0ac4e77baffc21e821c9ec1d8"
ROOT = "/foxglove/r2b4"
MAGIC = b"\x89MCAP0\r\n"
NS = 1_000_000_000
LOCAL, GLOBAL, BODY, LIDAR = "R2B4_ODOM_LOCAL", "R2B4_BOOT_ROBOT_MAP", "ROBOT_BASE", "R2B4_LIDAR"
MAX_GRID_CELLS = 1_000_000
MAX_SCHEMA_NODES = 30_000
MAX_SCHEMA_ARRAY = 4096


def dump(value):
    return json.dumps(value, ensure_ascii=False, separators=(",", ":"), allow_nan=False).encode("utf-8")


def parse(raw):
    def pairs(items):
        result = {}
        for k, v in items:
            if k in result:
                raise ValueError(f"duplicate JSON key {k!r}")
            result[k] = v
        return result
    def invalid(value):
        raise ValueError(f"invalid JSON constant {value}")
    obj = json.loads(raw.decode("utf-8"), object_pairs_hook=pairs, parse_constant=invalid)
    if not isinstance(obj, dict):
        raise ValueError("R2B4 JSON message is not an object")
    return obj


def D(x):
    return x if isinstance(x, dict) else {}


def L(x):
    return x if isinstance(x, list) else []


def finite(x):
    return type(x) in (int, float) and math.isfinite(x)


def uint(x):
    return type(x) is int and 0 <= x < (1 << 64)


def stamp(ns):
    if not uint(ns) or ns // NS > 0xffffffff:
        raise ValueError(f"timestamp out of Foxglove range: {ns!r}")
    sec, nsec = divmod(ns, NS)
    return {"sec": sec, "nsec": nsec}


def v3(x=0., y=0., z=0.):
    return dict(x=x, y=y, z=z)


def quat(yaw=0.):
    return dict(x=0., y=0., z=math.sin(yaw/2), w=math.cos(yaw/2))


def pose(x=0., y=0., yaw=0.):
    return dict(position=v3(x, y), orientation=quat(yaw))


def is_pose(p):
    return isinstance(p, dict) and all(finite(p.get(k)) for k in ("x_m", "y_m", "yaw_rad"))


def frame(p):
    f = D(p).get("frame_id")
    return f if isinstance(f, str) and f else None


def topic_part(s):
    # Reversible enough for normal tokens; hash prevents sanitized-name collisions.
    raw = str(s)
    token = re.sub(r"[^A-Za-z0-9_-]+", "_", raw).strip("_")
    if token == raw and len(token) <= 100:
        return token
    return (token[:75] or "unnamed") + "_" + hashlib.sha256(raw.encode()).hexdigest()[:10]


def pairs_to_fields(value):
    """Expand $df and named DataField collections into convenient JSON objects.
    Do not interpret arbitrary arrays of pairs as DataFields.
    """
    if isinstance(value, dict):
        if set(value) == {"$df"}:
            a = value["$df"]
            if isinstance(a, list) and len(a) == 2 and isinstance(a[0], str):
                return {"__type__": "DataField", "key": a[0], "value": pairs_to_fields(a[1])}
        return {k: pairs_to_fields(v) for k, v in value.items()}
    if isinstance(value, list):
        expanded = [pairs_to_fields(v) for v in value]
        if expanded and all(isinstance(v, dict) and v.get("__type__") == "DataField" and
                            isinstance(v.get("key"), str) and "value" in v for v in expanded):
            if len({v["key"] for v in expanded}) == len(expanded):
                return {v["key"]: v["value"] for v in expanded}
        return expanded
    return value


def expand_tick(row):
    """Visualization-only expansion of current capture references (not Replay)."""
    row = pairs_to_fields(row)
    inputs = D(row.get("inputs")); layers = D(D(row.get("expected")).get("layers"))
    ctx = inputs.get("context"); raw = D(inputs.get("raw_devices"))
    for layer in layers.values():
        if isinstance(layer, dict) and layer.get("context") == {"$ref": "input_context"} and ctx is not None:
            layer["context"] = ctx
    l5 = D(layers.get("L5")); l6 = D(layers.get("L6")); l7 = D(layers.get("L7"))
    for name in ("L6", "L7", "L8"):
        a = D(layers.get(name))
        if a.get("constraints") == {"$ref": "l5_constraints"} and "constraints" in l5:
            a["constraints"] = l5["constraints"]
    if l6.get("trajectory_candidates") == {"$ref": "planner_candidates"}:
        x = D(D(inputs.get("planner_input")).get("result")).get("trajectory_candidates")
        if isinstance(x, list): l6["trajectory_candidates"] = x
    ref = D(l7.get("trajectory")); candidates = L(l6.get("trajectory_candidates"))
    if ref.get("$ref") == "l6_candidate" and type(ref.get("index")) is int and 0 <= ref["index"] < len(candidates):
        l7["trajectory"] = candidates[ref["index"]]
    if D(layers.get("L1")).get("__capture_input_reference__") == "RAW_DEVICE_BATCH" and raw:
        layers["L1"] = {"context": ctx, "samples": raw.get("samples"), "io_health": raw.get("device_health")}
    # L2 keeps the native acceptance indices. The accepted observations are not
    # re-created as new authority; exact raw sample data is available separately.
    return row


# Foxglove native JSON schema definitions. Equivalent field structures to the
# official schemas (descriptions shortened). Standard names enable native panels.
NUM = {"type": "number"}; STR = {"type": "string"}; BOOL = {"type": "boolean"}
UINT = {"type": "integer", "minimum": 0}
BYTES = {"type": "string", "contentEncoding": "base64"}


def obj(props, title=None, required=True):
    out = {"type": "object", "properties": props}
    if title: out["title"] = title
    if required: out["required"] = list(props)
    return out


def arr(items): return {"type": "array", "items": items}


def enum(title, names):
    return {"title": title, "oneOf": [{"title": n, "const": i} for i, n in enumerate(names)]}


TIME = obj({"sec": UINT, "nsec": {"type": "integer", "minimum": 0, "maximum": 999999999}}, "time", False)
VEC3 = obj({k: NUM for k in "xyz"}, "foxglove.Vector3")
VEC2 = obj({k: NUM for k in "xy"}, "foxglove.Vector2")
POINT = obj({k: NUM for k in "xyz"}, "foxglove.Point3")
QUAT = obj({k: NUM for k in "xyzw"}, "foxglove.Quaternion")
POSE = obj({"position": VEC3, "orientation": QUAT}, "foxglove.Pose")
FIELD = obj({"name": STR, "offset": UINT, "type": enum("foxglove.NumericType", ["UNKNOWN", "UINT8", "INT8", "UINT16", "INT16", "UINT32", "INT32", "FLOAT32", "FLOAT64", "FLOAT16"])}, "foxglove.PackedElementField")
NATIVE = {}
for name, fields in {
    "FrameTransform": {"timestamp": TIME, "parent_frame_id": STR, "child_frame_id": STR, "translation": VEC3, "rotation": QUAT},
    "PoseInFrame": {"timestamp": TIME, "frame_id": STR, "pose": POSE},
    "PosesInFrame": {"timestamp": TIME, "frame_id": STR, "poses": arr(POSE)},
    "Point3InFrame": {"timestamp": TIME, "frame_id": STR, "point": POINT},
    "PointCloud": {"timestamp": TIME, "frame_id": STR, "pose": POSE, "point_stride": UINT, "fields": arr(FIELD), "data": BYTES},
    "Grid": {"timestamp": TIME, "frame_id": STR, "pose": POSE, "column_count": UINT, "cell_size": VEC2, "row_stride": UINT, "cell_stride": UINT, "fields": arr(FIELD), "data": BYTES},
    "Event": {"start_time": TIME, "end_time": TIME, "metadata": arr(obj({"key": STR, "value": STR}, "foxglove.KeyValuePair"))},
    "Log": {"timestamp": TIME, "level": enum("foxglove.LogLevel", ["UNKNOWN", "DEBUG", "INFO", "WARNING", "ERROR", "FATAL"]), "message": STR, "name": STR, "file": STR, "line": UINT},
}.items():
    NATIVE["foxglove." + name] = obj(fields, "foxglove." + name)


def event_marker(ns, **metadata):
    # Inclusive zero-duration event: a recorded transition, not an inferred episode.
    return {"start_time": stamp(ns), "end_time": stamp(ns),
            "metadata": [{"key": k, "value": str(v)} for k,v in metadata.items() if v is not None]}


def transform(ns, parent, child, p):
    return dict(timestamp=stamp(ns), parent_frame_id=parent, child_frame_id=child,
                translation=v3(p["x_m"], p["y_m"]), rotation=quat(p["yaw_rad"]))


def pointcloud(ns, f, rows, extra=None):
    names = ["x", "y", "z"] + ([extra] if extra else [])
    stride = 4 * len(names)
    data = bytearray()
    for row in rows:
        if len(row) == len(names) and all(finite(v) and abs(v) <= 3.4028234e38 for v in row):
            data += struct.pack("<" + "f" * len(names), *row)
        else:
            raise ValueError("invalid pointcloud sample")
    return dict(timestamp=stamp(ns), frame_id=f, pose=pose(), point_stride=stride,
                fields=[dict(name=n, offset=4*i, type=7) for i, n in enumerate(names)],
                data=base64.b64encode(data).decode("ascii"))


def grid(ns, f, resolution, ox, oy, w, h, rgba):
    if type(w) is not int or type(h) is not int or not 0 < w*h <= MAX_GRID_CELLS or min(w,h) <= 0 or len(rgba) != 4*w*h:
        raise ValueError("grid dimensions invalid or beyond bounded visualization")
    return dict(timestamp=stamp(ns), frame_id=f, pose=pose(ox, oy), column_count=w,
                cell_size={"x": resolution, "y": resolution}, row_stride=w*4, cell_stride=4,
                fields=[dict(name=n, offset=i, type=1) for i,n in enumerate(("red","green","blue","alpha"))],
                data=base64.b64encode(rgba).decode("ascii"))


def sparse_grid(ns, f, resolution, cells):
    if not finite(resolution) or resolution <= 0 or not f or not isinstance(cells,list): return None
    if not cells: return grid(ns, f, resolution, 0, 0, 1, 1, bytes(4))  # transparent: no recorded occupied cells
    tuples = []
    for c in cells:
        if isinstance(c, dict): c = [c.get("grid_x"), c.get("grid_y"), c.get("observation_count")]
        if not isinstance(c,list) or len(c)!=3 or any(type(v) is not int for v in c) or c[2]<=0: return None
        tuples.append(c)
    x0 = min(c[0] for c in tuples); x1 = max(c[0] for c in tuples)
    y0 = min(c[1] for c in tuples); y1 = max(c[1] for c in tuples)
    w, h = x1-x0+1, y1-y0+1
    if w*h > MAX_GRID_CELLS: return None
    rgba = bytearray(w*h*4)  # unknown space is transparent, never free
    for x,y,n in tuples:
        i = 4*((y-y0)*w+(x-x0)); rgba[i:i+4] = bytes((255, 120, 35, 255))
    return grid(ns, f, resolution, x0*resolution, y0*resolution, w,h,rgba)


def nav_grid(ns, value):
    f=frame(value); w=value.get("width"); h=value.get("height"); data=value.get("cells")
    res=value.get("resolution_m", value.get("resolution")); x=value.get("origin_x_m"); y=value.get("origin_y_m")
    if not f or not all(finite(v) for v in (res,x,y)) or res<=0 or type(w) is not int or type(h) is not int or min(w,h)<=0 or w*h>MAX_GRID_CELLS or not isinstance(data,list) or len(data)!=w*h:
        return None
    rgba=bytearray()
    for c in data:
        if type(c) is not int or not -1<=c<=100: return None
        if c<0: rgba += bytes((0,0,0,0))  # unknown
        else: rgba += bytes((round(255*c/100), round(180*(1-c/100)), 30, 180))
    return grid(ns,f,res,x,y,w,h,rgba)


def settings(config, keys):
    """Only use consistent, recorded geometry. No current conf.json fallback."""
    found=set()
    def visit(v):
        if isinstance(v,dict):
            if all(finite(v.get(k)) for k in keys): found.add(tuple(v[k] for k in keys))
            for x in v.values(): visit(x)
        elif isinstance(v,list):
            for x in v: visit(x)
    visit(config)
    return next(iter(found)) if len(found)==1 else None


class Projector:
    def __init__(self, config):
        self.offset = settings(config, ("lidar_x_offset_m", "lidar_y_offset_m"))
        self.footprint = settings(config, ("footprint_length_m", "footprint_width_m", "footprint_center_x_m"))
        self.warnings = Counter()
        self.prev_safety = None

    def project(self, topic, row, log_ns):
        """Yield (topic, native schema name or None, JSON object, source pointer)."""
        def native(name, path, val, ptr): return ROOT+path, "foxglove."+name, val, ptr
        def custom(path,val,ptr): return ROOT+path,None,val,ptr
        if topic == "/r2b4/tick":
            yield from self.tick(expand_tick(row), log_ns, "", True)
        elif topic == "/r2b4/event":
            event = D(row.get("payload")); source=row.get("source_topic")
            # Runtime terminal events and other envelopes remain preserved.
            if not isinstance(source,str): source=str(row.get("event_type",row.get("schema","unclassified")))
            e = pairs_to_fields(event if event else row)
            yield custom("/events/"+topic_part(source),e,"/payload" if event else "")
            if source=="v3.navigation_decision":
                yield from self.tick(expand_tick(event),log_ns,"/payload",False)
            elif source=="v3.navigation_map":
                ns=event.get("measurement_monotonic_ns"); points=event.get("points_xy_m")
                if uint(ns) and frame(event)==BODY and isinstance(points,list) and all(isinstance(p,list) and len(p)==2 and all(finite(x) for x in p) for p in points):
                    yield native("PointCloud","/lidar/navigation_returns",pointcloud(ns,BODY,[(x,y,0.) for x,y in points]),"/payload/points_xy_m")
                else: self.warnings["navigation_map_missing_or_invalid_geometry"]+=1
            elif source=="v3.local_costmap":
                ns=event.get("geometry_captured_ns"); f=frame(event)
                if event.get("available") is True and uint(ns):
                    g=sparse_grid(ns,f,event.get("resolution_m"),event.get("occupied_cells"))
                    if g: yield native("Grid","/maps/l4_occupied",g,"/payload/occupied_cells")
                    else: self.warnings["local_costmap_geometry_unavailable"]+=1
                elif event.get("available") is False:
                    self.warnings["local_costmap_unavailable_record"]+=1
            elif source=="v3.nav2_observation":
                # Nav2 window coordinates are native ROS frame names, not guessed aliases.
                for name in ("global_costmap_window","local_costmap_window"):
                    val=D(event.get(name)); ns=val.get("measurement_monotonic_ns")
                    if val and uint(ns):
                        g=nav_grid(ns,val)
                        if g: yield native("Grid","/nav2/"+name,g,"/payload/"+name+"/cells")
                        else: self.warnings["nav2_grid_unavailable_or_unsupported"]+=1
                path=D(event.get("path")); ns=path.get("measurement_monotonic_ns"); points=path.get("points"); f=frame(path)
                if uint(ns) and f and isinstance(points,list) and all(isinstance(p,list) and len(p)==2 and all(finite(x) for x in p) for p in points):
                    yield native("PointCloud","/nav2/path_preview",pointcloud(ns,f,[(x,y,0.) for x,y in points]),"/payload/path/points")
            typ=row.get("event_type",event.get("event_type",source))
            if source not in {"v3.navigation_map","v3.local_costmap","v3.host_telemetry","v3.nav2_observation","v3.navigation_decision"}:
                level=4 if row.get("status",event.get("status")) in ("FAIL","FAULT","ERROR") else 2
                yield native("Log","/logs/events",dict(timestamp=stamp(log_ns),level=level,message=str(typ),name=str(source),file="",line=0),"")
                yield native("Event","/timeline/events",event_marker(log_ns,event_type=typ,source_topic=source,status=row.get("status",event.get("status"))),"")
            elif source=="v3.navigation_decision":
                yield native("Event","/timeline/navigation_decisions",event_marker(log_ns,event_type="navigation_decision",tick_id=event.get("tick_id"),changes=", ".join(str(x) for x in L(event.get("changes")))),"/payload")
        elif topic=="/r2b4/raw_lidar":
            ns=row.get("measurement_monotonic_ns"); points=row.get("points")
            if uint(ns) and row.get("point_encoding")=="ANGLE_DEG_DISTANCE_M_QUALITY" and isinstance(points,list):
                xyz=[]
                for p in points:
                    if not isinstance(p,list) or len(p)!=3 or not all(finite(x) for x in p):
                        raise ValueError("invalid raw LiDAR point")
                    a,d,q=p
                    # Native RPLIDAR angle is clockwise: +X forward, +Y left.
                    xyz.append((d*math.cos(math.radians(a)),-d*math.sin(math.radians(a)),0.,q))
                yield native("PointCloud","/lidar/raw",pointcloud(ns,LIDAR,xyz,"quality"),"/points")
                if self.offset is not None:
                    x,y=self.offset
                    yield native("FrameTransform","/tf/lidar",transform(ns,BODY,LIDAR,dict(x_m=x,y_m=y,yaw_rad=0.)),"/points")
                else: self.warnings["raw_lidar_extrinsics_not_recorded_or_ambiguous"]+=1
            else: self.warnings["raw_lidar_missing_or_unsupported_geometry"]+=1
        elif topic=="/r2b4/runtime":
            if self.footprint:
                length,width,cx=self.footprint
                if length>0 and width>0:
                    # Rectangle sampled at 2 cm, exactly recorded planar geometry; no invented height.
                    pts=[]
                    for i in range(101):
                        t=i/100
                        pts.extend([(cx-length/2+length*t,-width/2,0.),(cx-length/2+length*t,width/2,0.),(cx-length/2,-width/2+width*t,0.),(cx+length/2,-width/2+width*t,0.)])
                    yield native("PointCloud","/robot/footprint",pointcloud(log_ns,BODY,pts),"/configuration")
        # Checkpoint stays exact in original channel: not a synthetic state sample.

    def tick(self,row,log_ns,prefix,regular):
        def native(name,path,val,ptr): return ROOT+path,"foxglove."+name,val,prefix+ptr
        def custom(path,val,ptr): return ROOT+path,None,val,prefix+ptr
        tick=row.get("tick_id"); ns=row.get("monotonic_ns")
        if not uint(ns): ns=log_ns
        layers=D(D(row.get("expected")).get("layers"))
        branch="/layers/" if regular else "/decision_layers/"
        for name,val in layers.items():
            if isinstance(val,dict) and re.fullmatch(r"L(?:[0-9]|1[0-2])",name):
                yield custom(branch+name,{**val,"capture_tick_id":tick,"capture_monotonic_ns":ns},"/expected/layers/"+name)
        if not regular:
            # Keep separately the captured decision-time route preview when its frame is explicit.
            l6=D(layers.get("L6")); f=frame(D(l6.get("motion_validity"))); pts=l6.get("route_preview")
            if f and isinstance(pts,list) and all(isinstance(p,dict) and all(finite(p.get(k)) for k in ("x_m","y_m")) for p in pts):
                yield native("PointCloud","/planning/decision_route_preview",pointcloud(ns,f,[(p["x_m"],p["y_m"],0.) for p in pts]),"/expected/layers/L6/route_preview")
            return  # do not mix irregular decision events with sampled state/TF
        inputs=D(row.get("inputs")); raw=D(inputs.get("raw_devices"))
        parent="/inputs"
        if not raw:
            raw=D(D(row.get("edge_fault")).get("raw_devices")); parent="/edge_fault"
        for i,sample in enumerate(L(raw.get("samples"))):
            if not isinstance(sample,dict): continue
            name=topic_part(sample.get("kind","unknown"))+"/"+topic_part(sample.get("device_id","unknown"))
            yield custom("/sensors/"+name,sample,parent+f"/raw_devices/samples/{i}")
        for i,h in enumerate(L(raw.get("device_health"))):
            if isinstance(h,dict): yield custom("/health/"+topic_part(h.get("device_id","unknown")),h,parent+f"/raw_devices/device_health/{i}")
        l3=D(layers.get("L3")); l4=D(layers.get("L4")); l5=D(layers.get("L5")); l6=D(layers.get("L6")); l7=D(layers.get("L7")); l12=D(layers.get("L12"))
        local=D(l3.get("local_pose")); glob=D(l3.get("global_pose")); align=D(l3.get("map_to_odom"))
        for tag,p in (("local",local),("global",glob)):
            if is_pose(p) and frame(p):
                yield native("PoseInFrame","/pose/"+tag,dict(timestamp=stamp(ns),frame_id=frame(p),pose=pose(p["x_m"],p["y_m"],p["yaw_rad"])),"/expected/layers/L3/"+tag+"_pose")
        # Recorded transform, NOT truth. Keep pose-quality fields in L3. No
        # implicit global/local identity or fabricated transform on missing poses.
        if is_pose(local) and frame(local):
            q=D(l3.get("localization_quality"))
            if q.get("local_pose_continuous") is not True or q.get("pose_discontinuity") is True or q.get("local_translation") not in ("GOOD","DEGRADED") or q.get("heading") not in ("GOOD","DEGRADED"):
                self.warnings["local_pose_unqualified_or_discontinuous"]+=1
            yield native("FrameTransform","/tf/body",transform(ns,frame(local),BODY,local),"/expected/layers/L3/local_pose")
            if is_pose(align) and frame(align) and frame(align)!=frame(local):
                yield native("FrameTransform","/tf/map_to_odom",transform(ns,frame(align),frame(local),align),"/expected/layers/L3/map_to_odom")
        elif is_pose(glob) and frame(glob):
            self.warnings["global_pose_without_local_tf"]+=1
        # L4 full sensor-debug capture contains geometry directly; behavior capture does not.
        cm=D(l4.get("local_costmap"))
        if isinstance(cm.get("occupied_cells"),list):
            age=cm.get("freshness_ns")
            if uint(age) and age<=ns:
                g=sparse_grid(ns-age,frame(cm),cm.get("resolution_m"),cm["occupied_cells"])
                if g: yield native("Grid","/maps/l4_tick_occupied",g,"/expected/layers/L4/local_costmap/occupied_cells")
                else: self.warnings["l4_grid_unavailable_or_too_large"]+=1
        target=D(l5.get("target_pose")); target_frame=l5.get("target_frame_id")
        if isinstance(target_frame,str) and target_frame and all(finite(target.get(k)) for k in ("x_m","y_m")):
            yield native("Point3InFrame","/goals/mission",dict(timestamp=stamp(ns),frame_id=target_frame,point=v3(target["x_m"],target["y_m"])),"/expected/layers/L5/target_pose")
        plan_frame=frame(D(l6.get("motion_validity")))
        # Only attach geometry to explicitly recorded validity frame.
        if plan_frame:
            route=l6.get("route",l6.get("route_preview"))
            if isinstance(route,list) and all(isinstance(p,dict) and all(finite(p.get(k)) for k in ("x_m","y_m")) for p in route):
                yield native("PointCloud","/planning/route_waypoints",pointcloud(ns,plan_frame,[(p["x_m"],p["y_m"],0.) for p in route]),"/expected/layers/L6/"+("route" if "route" in l6 else "route_preview"))
            tr=D(l7.get("trajectory")); samples=tr.get("samples")
            if isinstance(samples,list) and all(is_pose(p) for p in samples):
                yield native("PosesInFrame","/planning/selected_trajectory",dict(timestamp=stamp(ns),frame_id=plan_frame,poses=[pose(p["x_m"],p["y_m"],p["yaw_rad"]) for p in samples]),"/expected/layers/L7/trajectory/samples")
        fault=D(row.get("expected")).get("fault_layer")
        sig=(l12.get("safety_decision"),l12.get("reason"),fault)
        if sig!=self.prev_safety and any(x is not None for x in sig):
            self.prev_safety=sig
            level=4 if fault or sig[0]=="FAULT" else 3 if sig[0] not in (None,"ALLOW") else 2
            yield native("Log","/logs/safety_transitions",dict(timestamp=stamp(ns),level=level,message=f"tick={tick}; safety={sig[0]}; reason={sig[1]}; fault_layer={fault}",name="R2B4/L12",file="",line=0),"/expected")
            yield native("Event","/timeline/safety_transitions",event_marker(ns,tick_id=tick,safety_decision=sig[0],reason=sig[1],fault_layer=fault),"/expected")


# Infer descriptive JSON schemas across all observed records, not the first row.
# Unsupported heterogeneous fields are omitted from autocomplete, never from bytes.
# A nullable type is supported by current Foxglove. Mixed scalar types are not
# arbitrarily coerced. Arrays are scanned with a bound; raw payload is unchanged.
CONFLICT = "!conflict"


def shape(value, depth=0, budget=None):
    if budget is None: budget=[MAX_SCHEMA_NODES]
    budget[0]-=1
    if budget[0]<0 or depth>24: return CONFLICT
    if value is None: return "null"
    if type(value) is bool: return "boolean"
    if type(value) in (int,float): return "number"  # stable numeric type for plot
    if isinstance(value,str): return "string"
    if isinstance(value,dict): return ("object",{k:shape(v,depth+1,budget) for k,v in value.items()})
    if isinstance(value,list):
        item=None
        # Large homogeneous arrays are common. If the bound is hit, avoid
        # advertising a potentially incorrect element type.
        if len(value)>MAX_SCHEMA_ARRAY: return ("array",CONFLICT)
        for v in value: item=merge(item,shape(v,depth+1,budget))
        return ("array",item)
    return CONFLICT


def merge(a,b):
    if a is None: return b
    if b is None: return a
    if a==CONFLICT or b==CONFLICT: return CONFLICT
    if a==b: return a
    if a=="null": return b if isinstance(b,tuple) and b[0]=="nullable" else ("nullable",b)
    if b=="null": return a if isinstance(a,tuple) and a[0]=="nullable" else ("nullable",a)
    if isinstance(a,tuple) and a[0]=="nullable":
        m=merge(a[1],b[1] if isinstance(b,tuple) and b[0]=="nullable" else b)
        return CONFLICT if m==CONFLICT else ("nullable",m)
    if isinstance(b,tuple) and b[0]=="nullable": return merge(b,a)
    if isinstance(a,tuple) and isinstance(b,tuple) and a[0]==b[0]:
        if a[0]=="array": return ("array",merge(a[1],b[1]))
        if a[0]=="object":
            out=dict(a[1])
            for k,v in b[1].items():
                if len(out)>=MAX_SCHEMA_NODES and k not in out: continue
                out[k]=merge(out.get(k),v)
            return ("object",out)
    return CONFLICT


def as_schema(s):
    if s is None or s in (CONFLICT,"null"): return None
    if isinstance(s,str): return {"type":s}
    kind,value=s
    if kind=="nullable":
        q=as_schema(value)
        if q is None: return None
        return {**q,"type":["null",q["type"]]}
    if kind=="array":
        q=as_schema(value)
        return {"type":"array","items":q} if q else None
    if kind=="object":
        props={}
        for k,v in value.items():
            q=as_schema(v)
            if q is not None: props[k]=q
        return {"type":"object","properties":props}
    return None


def schema_for(name,s):
    return {"title":name, **(as_schema(s) or {"type":"object","properties":{}})}


def digest_file(path):
    h=hashlib.sha256()
    with path.open("rb") as f:
        for block in iter(lambda:f.read(1024*1024),b""): h.update(block)
    return h.hexdigest()


def identity(path):
    s=path.stat(); return s.st_dev,s.st_ino,s.st_size,s.st_mtime_ns,s.st_ctime_ns


def payload_identity(topic, msg):
    # Length delimiters avoid ambiguous concatenation; exact times and data.
    t=topic.encode(); return struct.pack("<I",len(t))+t+struct.pack("<IQQQ",msg.sequence,msg.log_time,msg.publish_time,len(msg.data))+msg.data


def read_records(path):
    from mcap.stream_reader import StreamReader
    from mcap.records import Footer
    with path.open("rb") as f:
        if f.read(8)!=MAGIC: raise ValueError("not an MCAP file")
        f.seek(-8,os.SEEK_END)
        if f.read()!=MAGIC: raise ValueError("unfinished or damaged MCAP: missing final magic")
        f.seek(0)
        footer=False
        for record in StreamReader(f,validate_crcs=True).records:
            if isinstance(record,Footer): footer=True
            yield record
        if not footer: raise ValueError("MCAP footer missing")


def messages(path):
    from mcap.records import Channel, Message, Schema
    channels={}; schemas={}; ordinal=0
    for rec in read_records(path):
        if isinstance(rec,Channel): channels[rec.id]=rec
        elif isinstance(rec,Schema): schemas[rec.id]=rec
        elif isinstance(rec,Message):
            ordinal+=1
            channel=channels[rec.channel_id]
            yield ordinal,channel,schemas.get(channel.schema_id),rec


def inspect_source(path):
    from mcap.records import Header, Channel, Schema, Message, Metadata, Attachment
    channels={}; schemas={}; counts=Counter(); shapes={}; config={}; profile=None; start=None; end=None
    # Use one physical-order pass for exact source digest; don't rely on indexes.
    h=hashlib.sha256(); n=0
    for rec in read_records(path):
        if isinstance(rec,Header): profile=rec.profile
        elif isinstance(rec,Channel): channels[rec.id]=rec
        elif isinstance(rec,Schema): schemas[rec.id]=rec
        elif isinstance(rec,Message):
            c=channels[rec.channel_id]; n+=1; counts[c.topic]+=1
            if c.topic.startswith(ROOT+"/"): raise ValueError("input already contains converter namespace")
            h.update(payload_identity(c.topic,rec)); start=rec.log_time if start is None else min(start,rec.log_time); end=rec.log_time if end is None else max(end,rec.log_time)
            if c.message_encoding=="json":
                row=parse(rec.data)
                if c.topic=="/r2b4/runtime":
                    x=D(row.get("configuration"))
                    if config and config!=x: raise ValueError("multiple inconsistent runtime configurations")
                    config=x
                if c.schema_id==0: shapes[c.id]=merge(shapes.get(c.id),shape(row))
    if profile!="r2b4-v3": raise ValueError(f"unsupported input profile {profile!r}; expected r2b4-v3")
    if not n or not counts["/r2b4/runtime"]: raise ValueError("R2B4 runtime message missing")
    return dict(channels=channels,schemas=schemas,counts=counts,shapes=shapes,config=config,start=start,end=end,count=n,stream_hash=h.hexdigest())


def lineage(ordinal,c,msg,derived):
    return {"source_message_id":f"msg-{ordinal:012d}","source_ordinal":ordinal,"source_topic":c.topic,
            "source_channel_id":c.id,"source_sequence":msg.sequence,"source_log_time_ns":str(msg.log_time),
            "source_publish_time_ns":str(msg.publish_time),"source_payload_sha256":hashlib.sha256(msg.data).hexdigest(),
            "derived":[{"topic":p,"source_pointer":ptr} for p,_,_,ptr in derived]}


def custom_value(value,ordinal,ptr):
    # Explicit reference to the lineage topic; no original payload field is replaced.
    return {"source_ordinal":ordinal,"source_pointer":ptr,"value":value}


def convert(src,dst,force=False,compression="zstd"):
    from mcap.writer import Writer, CompressionType, IndexType
    from mcap.records import Channel, Schema, Message, Metadata, Attachment
    if src.is_symlink() or not src.is_file(): raise ValueError("source must be a regular non-symlink file")
    if src.resolve()==dst.resolve(): raise ValueError("input/output must differ")
    if dst.exists() and not force: raise FileExistsError(f"output already exists: {dst}")
    if dst.is_symlink(): raise ValueError("output symlink rejected")
    before=identity(src); source_hash=digest_file(src); info=inspect_source(src)
    # Discover custom schema fields over actual capture; only schemas/counters
    # retained between passes, never an entire recording's decoded payloads.
    projector=Projector(info["config"]); derived_shapes={}; native_topics={}; derived_counts=Counter()
    for ordinal,c,_,msg in messages(src):
        if c.message_encoding!="json": continue
        rows=list(projector.project(c.topic,parse(msg.data),msg.log_time))
        for p,n,val,ptr in rows:
            derived_counts[p]+=1
            if n:
                if p in native_topics and native_topics[p]!=n: raise ValueError("native topic schema changed")
                native_topics[p]=n
            else: derived_shapes[p]=merge(derived_shapes.get(p),shape(custom_value(val,ordinal,ptr)))
        if rows:
            p=ROOT+"/lineage"; derived_counts[p]+=1
            derived_shapes[p]=merge(derived_shapes.get(p),shape(lineage(ordinal,c,msg,rows)))
    warnings=dict(projector.warnings)
    if identity(src)!=before: raise ValueError("source changed during schema discovery")
    manifest={"converter_version":VERSION,"source_revision":SOURCE_REV,"source_file":src.name,"source_sha256":source_hash,
              "source_message_stream_sha256":info["stream_hash"],"source_message_count":info["count"],
              "source_topics":dict(info["counts"]),"derived_topics":dict(derived_counts),"warnings":warnings,
              "clock":"linux_monotonic_boot; original log/publish times unchanged; not UTC",
              "scope":"visualization and agent analysis only; original MCAP remains Replay/DIAG authority",
              "lineage":"Native channel sequence = 1-based original message ordinal; /foxglove/r2b4/lineage gives source topic, pointer, timestamps and hash.",
              "schema_note":"Inferred custom schemas describe compatible observed fields. Heterogeneous or oversized array fields may lack autocomplete; original message bytes are unchanged.",
              "geometry_note":"Estimated poses, observed geometry, sampled or truncated maps; not ground truth. Missing frame transforms/geometry are not synthesized. Transparent L4 cells are unknown. Foxglove can visually interpolate transforms across gaps; consult L3 quality/generation and do not infer continuous motion.",
              "lidar_offset_m":list(projector.offset) if projector.offset is not None else [],
              "footprint_length_width_center_x_m":list(projector.footprint) if projector.footprint is not None else []}
    dst.parent.mkdir(parents=True,exist_ok=True)
    fd,tmpname=tempfile.mkstemp(prefix="."+dst.name+".",suffix=".partial",dir=dst.parent); tmp=Path(tmpname)
    original_ids={}; new_ids={}; schema_ids={}; proj=Projector(info["config"])
    try:
        with os.fdopen(fd,"wb") as f:
            writer=Writer(f,chunk_size=1024*1024,compression=CompressionType.ZSTD if compression=="zstd" else CompressionType.NONE,
                          index_types=IndexType.ALL,enable_crcs=True,enable_data_crcs=True)
            writer.start(profile="",library="R2B4 Foxglove converter/"+VERSION)
            for c in info["channels"].values():
                sid=0
                if c.schema_id:
                    s=info["schemas"][c.schema_id]
                    if s.id not in schema_ids: schema_ids[s.id]=writer.register_schema(s.name,s.encoding,s.data)
                    sid=schema_ids[s.id]
                elif c.message_encoding=="json":
                    name="r2b4.original."+topic_part(c.topic)+"_"+str(c.id)
                    sid=writer.register_schema(name,"jsonschema",dump(schema_for(name,info["shapes"].get(c.id))))
                original_ids[c.id]=writer.register_channel(c.topic,c.message_encoding,sid,{**c.metadata,"r2b4_converter_role":"original_message","r2b4_source_channel_id":str(c.id)})
            for p,n in native_topics.items():
                if n not in schema_ids: schema_ids[n]=writer.register_schema(n,"jsonschema",dump(NATIVE[n]))
                new_ids[p]=writer.register_channel(p,"json",schema_ids[n],{"r2b4_converter_role":"derived_native","source_lineage_topic":ROOT+"/lineage"})
            for p,s in derived_shapes.items():
                name="r2b4.derived."+topic_part(p)
                sid=writer.register_schema(name,"jsonschema",dump(schema_for(name,s)))
                new_ids[p]=writer.register_channel(p,"json",sid,{"r2b4_converter_role":"derived_json","source_lineage_topic":ROOT+"/lineage"})
            mp=ROOT+"/manifest"; mn="r2b4.derived.Manifest"
            sid=writer.register_schema(mn,"jsonschema",dump(schema_for(mn,shape(manifest))))
            new_ids[mp]=writer.register_channel(mp,"json",sid,{"r2b4_converter_role":"manifest"})
            writer.add_metadata("r2b4.foxglove_conversion",{"source_sha256":source_hash,"source_file":src.name,"source_revision":SOURCE_REV,"converter_version":VERSION,"derived_only":"true","clock_epoch":"linux_monotonic_boot"})
            writer.add_message(new_ids[mp],info["start"],dump(manifest),info["start"],sequence=0)
            # Copy original metadata and attachments in source data-section order.
            channels={}; ordinal=0; observed=Counter()
            for rec in read_records(src):
                if isinstance(rec,Channel): channels[rec.id]=rec
                elif isinstance(rec,Metadata): writer.add_metadata(rec.name,rec.metadata)
                elif isinstance(rec,Attachment): writer.add_attachment(rec.create_time,rec.log_time,rec.name,rec.media_type,rec.data)
                elif isinstance(rec,Message):
                    ordinal+=1; c=channels[rec.channel_id]
                    writer.add_message(original_ids[c.id],rec.log_time,rec.data,rec.publish_time,sequence=rec.sequence)
                    if c.message_encoding!="json": continue
                    rows=list(proj.project(c.topic,parse(rec.data),rec.log_time))
                    for p,n,val,ptr in rows:
                        writer.add_message(new_ids[p],rec.log_time,dump(val if n else custom_value(val,ordinal,ptr)),rec.publish_time,sequence=ordinal)
                        observed[p]+=1
                    if rows:
                        p=ROOT+"/lineage"; writer.add_message(new_ids[p],rec.log_time,dump(lineage(ordinal,c,rec,rows)),rec.publish_time,sequence=ordinal); observed[p]+=1
            if observed!=derived_counts or ordinal!=info["count"] or dict(proj.warnings)!=warnings: raise ValueError("conversion passes disagree")
            writer.finish(); f.flush(); os.fsync(f.fileno())
        if identity(src)!=before or digest_file(src)!=source_hash or identity(src)!=before: raise ValueError("source changed during conversion")
        # Read output independently and prove original byte/time/sequence stream,
        # plus count every emitted topic. CRC check includes chunks/data section.
        h=hashlib.sha256(); actual=Counter(); originals=0
        for _,c,s,msg in messages(tmp):
            role=c.metadata.get("r2b4_converter_role")
            if role=="original_message": h.update(payload_identity(c.topic,msg)); originals+=1
            elif role in ("derived_native","derived_json","manifest"):
                actual[c.topic]+=1
                if not s or s.encoding!="jsonschema": raise ValueError("derived schema missing")
                parse(msg.data)
            else: raise ValueError("unexpected output channel role")
        expected=derived_counts.copy(); expected[mp]+=1
        if h.hexdigest()!=info["stream_hash"] or originals!=info["count"] or actual!=expected:
            raise ValueError("output verification failed: original message stream or derived topic count differs")
        if dst.exists() and not force: raise FileExistsError(dst)
        if dst.is_symlink(): raise ValueError("output symlink rejected")
        if force:
            os.replace(tmp,dst)
        else:
            # Atomic no-clobber publication in same filesystem.
            os.link(tmp,dst)
            tmp.unlink()
    except BaseException:
        tmp.unlink(missing_ok=True); raise
    return {"status":"PASS","output":str(dst),"output_size_bytes":dst.stat().st_size,"output_sha256":digest_file(dst),**manifest}


def self_test():
    """Synthetic production-shaped fixture; runs without a robot or repo."""
    from mcap.writer import Writer,CompressionType
    with tempfile.TemporaryDirectory() as td:
        src=Path(td)/"test.mcap"; dst=Path(td)/"foxglove_test.mcap"
        ns=10*NS
        with src.open("wb") as f:
            w=Writer(f,compression=CompressionType.NONE,enable_crcs=True,enable_data_crcs=True); w.start(profile="r2b4-v3")
            ids={t:w.register_channel(t,"json",0) for t in ("/r2b4/runtime","/r2b4/tick","/r2b4/raw_lidar","/r2b4/event","/r2b4/checkpoint")}
            runtime={"configuration":{"lidar_x_offset_m":.05,"lidar_y_offset_m":0.,"footprint_length_m":.4,"footprint_width_m":.3,"footprint_center_x_m":0.},"capture_id":"fixture"}
            def write(t,row,seq=0): w.add_message(ids[t],ns,dump(row),ns+1,sequence=seq)
            write("/r2b4/runtime",runtime)
            write("/r2b4/tick",{"tick_id":1,"monotonic_ns":ns,"inputs":{"raw_devices":{"samples":[{"device_id":"left","kind":"ENCODER","values":[{"$df":["v_mps",.15]}]}]}},"expected":{"fault_layer":None,"layers":{"L3":{"local_pose":{"frame_id":LOCAL,"x_m":.2,"y_m":.3,"yaw_rad":0.}},"L12":{"safety_decision":"ALLOW","reason":None}}}})
            write("/r2b4/raw_lidar",{"measurement_monotonic_ns":ns,"point_encoding":"ANGLE_DEG_DISTANCE_M_QUALITY","points":[[90,1.,10]]})
            write("/r2b4/event",{"source_topic":"v3.local_costmap","payload":{"available":True,"geometry_captured_ns":ns,"frame_id":LOCAL,"resolution_m":.1,"occupied_cells":[[0,0,1],[2,1,3]]}})
            write("/r2b4/checkpoint",{"state":{"example":1}})
            w.add_metadata("fixture",{"key":"value"}); w.finish()
        result=convert(src,dst,compression="none")
        assert result["source_message_count"]==5
        assert result["derived_topics"][ROOT+"/lidar/raw"]==1
        seen={c.topic:parse(m.data) for _,c,s,m in messages(dst) if c.topic.startswith(ROOT+"/")}
        x,y,z,q=struct.unpack("<ffff",base64.b64decode(seen[ROOT+"/lidar/raw"]["data"]))
        assert abs(x)<1e-6 and y==-1 and z==0 and q==10
        g=seen[ROOT+"/maps/l4_occupied"]; rgba=base64.b64decode(g["data"])
        assert g["column_count"]==3 and rgba[7]==0 and rgba[3]==255
        try: convert(src,dst,compression="none")
        except FileExistsError: pass
        else: raise AssertionError("overwriting not rejected")
        print(json.dumps({"status":"PASS","self_test":"synthetic fixture; exact source stream, schemas, lidar handedness, unknown grid cells, overwrite guard"}))


def projection_self_test():
    """Independent checks of transformations and schema inference (no MCAP I/O)."""
    ns=10*NS
    proj=Projector({"lidar_x_offset_m":.05,"lidar_y_offset_m":0.,"footprint_length_m":.4,"footprint_width_m":.3,"footprint_center_x_m":0.})
    raw={"measurement_monotonic_ns":ns,"point_encoding":"ANGLE_DEG_DISTANCE_M_QUALITY","points":[[90,1.,10]]}
    rows=list(proj.project("/r2b4/raw_lidar",raw,ns))
    x,y,z,q=struct.unpack("<ffff",base64.b64decode(rows[0][2]["data"]))
    assert abs(x)<1e-6 and y==-1 and z==0 and q==10
    assert rows[1][2]["translation"]["x"]==.05
    event={"source_topic":"v3.local_costmap","payload":{"available":True,"geometry_captured_ns":ns,"frame_id":LOCAL,"resolution_m":.1,"occupied_cells":[[0,0,1],[2,1,3]]}}
    rows+=list(proj.project("/r2b4/event",event,ns))
    g=rows[-1][2]; rgba=base64.b64decode(g["data"])
    assert g["column_count"]==3 and rgba[7]==0 and rgba[3]==255
    tick={"tick_id":1,"monotonic_ns":ns,"inputs":{"context":{"tick_id":1,"monotonic_ns":ns},"raw_devices":{"samples":[{"device_id":"left","kind":"ENCODER","values":[{"$df":["v_mps",.15]}]}]}},"expected":{"fault_layer":None,"layers":{"L3":{"local_pose":{"frame_id":LOCAL,"x_m":.2,"y_m":.3,"yaw_rad":0.}},"L12":{"safety_decision":"ALLOW","reason":None}}}}
    rows+=list(proj.project("/r2b4/tick",tick,ns))
    sensor=next(v for p,n,v,ptr in rows if p.endswith("/sensors/ENCODER/left"))
    assert sensor["values"]=={"v_mps":.15}
    assert as_schema(merge(merge(shape(None),shape(5)),shape(None)))=={"type":["null","number"]}
    assert as_schema(merge(shape([1,"s"]),shape([2,3]))) is None
    assert parse(dump(tick))==tick
    try: parse(b'{"a":1,"a":2}')
    except ValueError: pass
    else: raise AssertionError("duplicate key accepted")
    # Optional independent validator for native and inferred JSON schema objects.
    validation="not installed"
    try:
        import jsonschema
    except ImportError: pass
    else:
        for p,n,v,ptr in rows:
            schema=NATIVE[n] if n else schema_for(p,shape(v))
            jsonschema.Draft202012Validator.check_schema(schema)
            jsonschema.validate(v,schema)
        validation="PASS"
    print(json.dumps({"status":"PASS","projection_self_test":"LiDAR handedness/extrinsics, grid unknown cells, DataField, nullable schema, invalid JSON, native messages","jsonschema":validation}))


def main():
    p=argparse.ArgumentParser(description=__doc__,formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("input",nargs="?",type=Path,help="finalized original R2B4 MCAP")
    p.add_argument("-o","--output",type=Path,help="default: foxglove_<original filename>; runtime/captures inputs export to runtime/foxglove")
    p.add_argument("--force",action="store_true",help="replace existing derivative; never the input")
    p.add_argument("--compression",choices=("zstd","none"),default="zstd")
    p.add_argument("--self-test",action="store_true")
    p.add_argument("--projection-self-test",action="store_true",help="test data transforms without mcap dependency")
    args=p.parse_args()
    if args.projection_self_test:
        projection_self_test(); return 0
    try:
        import mcap  # noqa: F401
    except ImportError:
        p.exit(2,"Missing dependency: python3 -m pip install mcap==1.4.0\n")
    try:
        if args.self_test: self_test(); return 0
        if not args.input: p.error("input is required (or --self-test)")
        src=args.input.expanduser().absolute()
        if src.suffix.lower()!=".mcap": raise ValueError("input must end in .mcap")
        if src.name.startswith("foxglove_"): raise ValueError("use the original MCAP, not a prior derivative")
        # Do not let an exported derivative become the native R2B4 "latest" capture.
        default_dir=src.parent.parent/"foxglove" if src.parent.name=="captures" and src.parent.parent.name=="runtime" else src.parent
        dst=args.output.expanduser().absolute() if args.output else default_dir/("foxglove_"+src.name)
        if dst.parent.name=="captures" and dst.parent.parent.name=="runtime":
            raise ValueError("choose an output outside runtime/captures to protect native latest selection")
        if dst.suffix.lower()!=".mcap": raise ValueError("output must end in .mcap")
        print(json.dumps(convert(src,dst,args.force,args.compression),ensure_ascii=False,indent=2))
        return 0
    except Exception as e:
        print(json.dumps({"status":"ERROR","error":f"{type(e).__name__}: {e}"},ensure_ascii=False),file=sys.stderr)
        return 1


if __name__=="__main__": raise SystemExit(main())
