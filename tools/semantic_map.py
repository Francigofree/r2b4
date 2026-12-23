"""One-shot, passive JPG view of a verified native SLAM map and public knowledge.

No runtime/sensor startup, action, observation session or memory persistence.
The adjacent JSON preserves the source snapshots for offline reproduction.
"""
from __future__ import annotations

import argparse
import asyncio
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import sys
import textwrap
import time
import uuid

from tools.r2b4_terkep import atomic_json, finite, utc_human, world_to_pixel
from tools.slam_toolbox import read_map
from r2b4_orchestration.spatial_service import SpatialService
from r2b4_orchestration.world_model import (
    FreshnessPolicy, PublicWorldModel, WorldQuery, host_clock_epoch,
)

SCHEMA = "R2B4_SEMANTIC_MAP_EXPORT_V1"
FRAME = "R2B4_BOOT_ROBOT_MAP"
OLD_AFTER_NS = 60_000_000_000  # Display age, not a memory validity policy.
MAX_JSON_BYTES = 2 * 1024 * 1024


def read_json(path: Path) -> dict:
    with path.open("rb") as stream:
        data = stream.read(MAX_JSON_BYTES + 1)
    if len(data) > MAX_JSON_BYTES:
        raise ValueError(f"Túl nagy JSON-forrás: {path}")
    result = json.loads(data)
    if not isinstance(result, dict):
        raise ValueError(f"Nem objektum alakú JSON: {path}")
    return result


def identity(value: dict) -> tuple:
    return tuple(value.get(key) for key in ("map_id", "map_revision", "frame_id"))


def same_map(value: dict, native: dict) -> bool:
    return (all(isinstance(v, str) and v for v in identity(native))
            and identity(value) == identity(native))


def load_native(root: Path, selection: str | None = None) -> dict:
    """Use the native owner's integrity check; never assign identity to old maps."""
    selected = None
    if selection is None:
        selected = read_json(root / "runtime/slam_toolbox/active_map.json")
        selection = selected["name"]
    base = Path(selection).expanduser()
    if not base.is_absolute():
        base = root / "runtime/slam_toolbox/maps" / base
    if base.suffix in {".json", ".yaml", ".pgm"}:
        base = base.with_suffix("")
    base = base.resolve()
    meta = read_map(base)
    if selected and any(selected.get(k) != meta[k] for k in ("map_id", "map_revision")):
        raise ValueError("A kiválasztott térkép azonossága eltér a natív mentéstől")
    # The owning _write_map writes these simple scalar YAML fields.
    fields = dict(line.split(":", 1) for line in base.with_suffix(".yaml").read_text().splitlines()
                  if ":" in line and not line.lstrip().startswith("#"))
    origin = json.loads(fields["origin"])
    resolution = float(fields["resolution"])
    if (fields["image"].strip() != base.name + ".pgm" or fields["mode"].strip() != "trinary"
            or fields["negate"].strip() != "0" or not finite(resolution) or resolution <= 0
            or resolution != meta["resolution_m"] or not isinstance(origin, list)
            or len(origin) != 3 or not all(finite(v) for v in origin)):
        raise ValueError("Nem támogatott vagy hibás natív térképgeometria")
    from PIL import Image
    with Image.open(base.with_suffix(".pgm")) as image:
        if (image.mode != "L" or image.size != (meta["width"], meta["height"])
                or not 0 < image.width * image.height <= 4_000_000):
            raise ValueError("A natív PGM mérete/formátuma eltér a metaadattól")
    source_ns = meta["stamp_sec"] * 1_000_000_000 + meta["stamp_nanosec"]
    if type(source_ns) is not int or source_ns <= 0:
        raise ValueError("Hiányzó SLAM forrás-időbélyeg")
    return dict(meta, path=str(base), origin=origin, source_stamp_ns=source_ns)


def offline_sources(path: Path) -> dict:
    """Restore only the query models, in private RAM, without a robot runtime."""
    saved = read_json(path)
    world = PublicWorldModel(clock_epoch="offline-export:" + uuid.uuid4().hex,
        policies={k: FreshnessPolicy(**v) for k, v in saved.get("policies", {}).items()},
        **{k: saved[k] for k in ("max_facts", "history_capacity", "max_facts_bytes", "max_history_bytes")
           if k in saved})
    world.restore(saved)
    spatial = SpatialService(world)
    if "spatial" in saved:
        spatial.restore(saved["spatial"])
    return {"spatial": spatial.snapshot(),
            "world": world.query(WorldQuery(entity_id="robot", attribute="pose")).to_jsonable(),
            "source": str(path.resolve()), "source_kind": "SAVED_PUBLIC_WORLD",
            "clock_epoch": world.clock_epoch, "captured_monotonic_ns": time.monotonic_ns(),
            "captured_wall_ns": time.time_ns(), "navigation": None}


def context_identity(context: dict) -> tuple:
    persistent = context.get("persistent_map") or {}
    return (context.get("clock_epoch"), context.get("runtime_pid"),
            context.get("localization_generation"), persistent.get("map_id"),
            persistent.get("map_revision"), persistent.get("bridge_generation"))


def qualified_context(context: dict | None, native: dict, now: int, epoch: str) -> bool:
    if not isinstance(context, dict):
        return False
    persistent = context.get("persistent_map") or {}
    stamp, start = context.get("status_time_ns"), persistent.get("bridge_generation")
    return (context.get("clock_epoch") == epoch
            and type(stamp) is int and type(start) is int and 0 < start <= stamp <= now
            and now - stamp < 500_000_000
            and context.get("global_position_usable") is True
            and context.get("local_geometry_usable") is True
            and FRAME in context.get("frame_ids", [])
            and persistent.get("localized") is True and persistent.get("mode") == "localization"
            and same_map(dict(persistent, frame_id=FRAME), native))


def bind_navigation(raw: dict, before: dict, after: dict, native: dict, now: int, epoch: str) -> dict | None:
    """Bind only measurements made inside one verified immutable localization session.

    SLAM's bridge fixes map_id/revision at startup (read_map), and map selection
    cannot change while it runs. A Nav2 worker and path must start after that
    bridge; bracketing SpatialService contexts must attest the same session.
    Nav2's integer map_revision counts grid callbacks, NOT the native revision.
    """
    if (not qualified_context(before, native, now, epoch)
            or not qualified_context(after, native, now, epoch)
            or context_identity(before) != context_identity(after)):
        return None
    verified = raw.get("bridge_snapshot_status") or {}
    if not (raw.get("running") is True and verified.get("fresh") is True
            and verified.get("identity_verified") is True):
        return None
    bridge = raw.get("bridge") or {}
    row = bridge.get("nav2_observation") or {}
    observed, worker = row.get("measurement_monotonic_ns"), row.get("worker_generation")
    start = before["persistent_map"]["bridge_generation"]
    if (row.get("schema") != "R2B4_NAV2_OBSERVATION_V1"
            or type(observed) is not int or not 0 <= now - observed < 1_000_000_000
            or type(worker) is not int or not start <= worker <= observed
            or bridge.get("worker_generation") != worker or row.get("observation_scope") != "LIVE"):
        return None
    scope = {k: native[k] for k in ("map_id", "map_revision", "frame_id")}
    path = row.get("path")
    if isinstance(path, dict):
        stamp = path.get("measurement_monotonic_ns")
        if not (path.get("frame_id") == FRAME and type(stamp) is int and worker <= stamp <= observed):
            path = None
    goal = row.get("selected_goal")
    # Following targets are in local odometry; this exporter draws map goals only.
    if bridge.get("action_kind") in {"FOLLOW_PERSON", "FACE_PERSON"} or not row.get("active"):
        goal = None
    return {"scope": scope, "clock_epoch": epoch, "measurement_monotonic_ns": observed,
            "path": path, "goal": goal, "goal_time_basis": "Nav2 snapshot, not goal measurement",
            "binding": {"before": before, "after": after, "worker_generation": worker,
                        "producer_pid": bridge.get("pid"), "owner_check": verified,
                        "kind": "IMMUTABLE_SLAM_LOCALIZATION_SESSION"}}


async def live_sources(root: Path, native: dict) -> dict:
    from r2b4_orchestration.robot_sdk import AsyncRobotSDK
    # Connecting never starts a host, runtime, sensor, skill or observation session.
    sdk = AsyncRobotSDK(root=root, timeout_s=3.0)
    state = await sdk.read("robot.state")
    before = state["spatial"].get("active_context")
    try:
        from tools.nav2_planner import status
        raw = status(root)
    except (OSError, ValueError, RuntimeError):
        raw = {}
    after = await sdk.read("spatial.context")
    now, epoch = time.monotonic_ns(), host_clock_epoch()
    return {"spatial": state["spatial"], "world": state["world"],
            "source": str(sdk.socket_path), "source_kind": "LIVE_ROBOT_SDK",
            "clock_epoch": epoch, "captured_monotonic_ns": now, "captured_wall_ns": time.time_ns(),
            "navigation": bind_navigation(raw, before, after, native, now, epoch)}


def point(value: dict, *, orientation: bool = False) -> list | None:
    keys = ("x_m", "y_m", "yaw_rad") if orientation else ("x_m", "y_m")
    result = [value.get(k) for k in keys]
    return result if all(finite(v) for v in result) else None


def make_scene(sources: dict, native: dict, *, historical: bool) -> dict:
    """Select qualified evidence. No transformation, geometry inference or freshening."""
    spatial = sources["spatial"]
    scene = {"places": [], "objects": [], "robot": None, "path": None, "goal": None, "notes": [],
             "excluded": []}
    if spatial.get("truncated"):
        scene["notes"].append("A SpatialService válasza csonkolt (legfeljebb 64 entitás).")
    for entity in spatial.get("entities", []):
        for fact in entity.get("facts", []):
            domain, value = fact.get("domain"), fact.get("value")
            if not ((domain == "room_topology" and fact.get("source") == "place_teaching:HUMAN")
                    or (domain == "object_landmark" and fact.get("source") == "object_memory")):
                continue
            value = value if isinstance(value, dict) else {}
            scope = fact.get("validity_scope") or {}
            reason = None
            if not same_map(scope, native) or value.get("frame_id") != native["frame_id"]:
                reason = "map_id / map_revision / frame eltérés vagy hiány"
            elif any(k in value and value[k] != native[k] for k in ("map_id", "map_revision")):
                reason = "ellentmondó térképazonosság az értékben"
            elif point(value) is None:
                reason = "hiányzó vagy érvénytelen mért pozíció"
            if reason:
                scene["excluded"].append({"entity_id": entity["entity_id"], "reason": reason})
                continue
            measured = fact.get("measurement_time_ns")
            age = (sources["captured_monotonic_ns"] - measured
                   if fact.get("clock_epoch") == sources["clock_epoch"] and type(measured) is int else None)
            item = {"entity_id": entity["entity_id"], "name": value.get("name", value.get("label", entity["entity_id"])),
                    "position": point(value), "yaw_rad": value.get("yaw_rad"),
                    "confidence": fact["confidence"], "state": fact["state"], "freshness": fact["freshness"],
                    "object_state": value.get("state"), "measurement_time_ns": measured,
                    "observation_time_ns": fact.get("observation_time_ns"), "clock_epoch": fact.get("clock_epoch"),
                    "old": historical or age is None or age < 0 or age > OLD_AFTER_NS or fact["freshness"] != "FRESH",
                    "uncertain": fact["confidence"] < 0.8 or fact["state"] in {"LIKELY", "UNKNOWN", "CONFLICTING"},
                    "moving": value.get("state") == "MOVING"}
            scene["places" if domain == "room_topology" else "objects"].append(item)
    context = spatial.get("active_context")
    now, epoch = sources["captured_monotonic_ns"], sources["clock_epoch"]
    if qualified_context(context, native, now, epoch):
        pose = context.get("global_pose") or {}
        if pose.get("frame_id") == FRAME and point(pose, orientation=True):
            scene["robot"] = {"position": point(pose), "yaw_rad": pose["yaw_rad"],
                              "measurement_time_ns": context["status_time_ns"], "clock_epoch": epoch,
                              "historical": historical}
    if scene["robot"] is None:
        scene["notes"].append("Robotpóz: nincs igazolt térképkötésű lokalizáció.")
    nav = sources.get("navigation")
    if isinstance(nav, dict) and same_map(nav.get("scope") or {}, native):
        binding = nav.get("binding") or {}
        before, after = binding.get("before"), binding.get("after")
        # Recheck the original capture boundary when re-rendering a saved snapshot.
        if (qualified_context(before, native, now, epoch) and qualified_context(after, native, now, epoch)
                and context_identity(before) == context_identity(after) and nav.get("clock_epoch") == epoch):
            path = nav.get("path")
            if isinstance(path, dict) and path.get("frame_id") == FRAME:
                points, stamp = path.get("points"), path.get("measurement_monotonic_ns")
                worker = binding.get("worker_generation")
                if (isinstance(points, list) and 1 <= len(points) <= 32
                        and all(isinstance(p, list) and len(p) == 2 and all(finite(v) for v in p) for p in points)
                        and type(worker) is int and type(stamp) is int
                        and before["persistent_map"]["bridge_generation"] <= worker <= stamp <= now):
                    scene["path"] = dict(path, historical=historical or now - stamp > 1_000_000_000)
            goal = nav.get("goal")
            if (isinstance(goal, list) and 2 <= len(goal) <= 3 and all(finite(v) for v in goal[:2])):
                scene["goal"] = {"position": goal[:2], "measurement_time_ns": nav["measurement_monotonic_ns"],
                                 "historical": historical}
    if scene["path"] is None:
        scene["notes"].append("Útvonal: nincs igazolt térképkötésű Nav2-adat.")
    elif scene["path"].get("truncated"):
        scene["notes"].append("Útvonal: ritkított Nav2-minták; a pontok közti szakasz nem mért pálya.")
    if scene["goal"] is None:
        scene["notes"].append("Navigációs cél: nincs igazolt aktív térképi cél.")
    if scene["excluded"]:
        scene["notes"].append(f"Kihagyott szemantikus tények: {len(scene['excluded'])} (részletek: JSON).")
    return scene


def render(native: dict, sources: dict, scene: dict, output: Path, *, historical: bool) -> None:
    from PIL import Image, ImageDraw, ImageFont
    font = ImageFont.truetype("DejaVuSans.ttf", 16)
    small = ImageFont.truetype("DejaVuSans.ttf", 13)
    bold = ImageFont.truetype("DejaVuSans-Bold.ttf", 21)
    zoom = max(1, min(10, 1600 // native["width"], 1000 // native["height"]))
    width, height = native["width"] * zoom, native["height"] * zoom
    left, top, panel = 32, 132, 590
    records = [("H" + str(i+1), p) for i, p in enumerate(scene["places"])]
    records += [("T" + str(i+1), p) for i, p in enumerate(scene["objects"])]
    canvas = Image.new("RGB", (left * 2 + width + panel, max(top + height + 130, 900)), "#f4f6fa")
    draw = ImageDraw.Draw(canvas)
    with Image.open(Path(native["path"]).with_suffix(".pgm")) as pgm:
        # Exact native raster, nearest-neighbour scaling; never draw object extents.
        canvas.paste(pgm.convert("RGB").resize((width, height), Image.Resampling.NEAREST), (left, top))
    draw.text((left, 18), "R2B4 — szemantikus világtérkép", font=bold, fill="#182739")
    draw.text((left, 51), ("OFFLINE / korábbi ismeretek" if historical else "ÉLŐ lekérdezés / natív mentett SLAM-alaprajz"), font=font, fill="#34465c")
    draw.text((left, 78), f"SLAM mérés: {utc_human(native['source_stamp_ns'])}", font=small, fill="#34465c")
    draw.text((left, 100), f"Frame: {native['frame_id']} | cella: {native['resolution_m']:.3f} m", font=small, fill="#34465c")

    def pixel(p):
        x, y = world_to_pixel(p[:2], native, zoom)
        return left + x, top + y

    def inside(p):
        x, y = pixel(p)
        return left <= x < left + width and top <= y < top + height

    path = scene["path"]
    if path:
        coords = [pixel(p) for p in path["points"]]
        if not path.get("truncated"):
            for a, b in zip(coords, coords[1:]):
                # Draw on a map-sized overlay for proper clipping at all edges.
                overlay = Image.new("RGBA", (width, height))
                od = ImageDraw.Draw(overlay)
                od.line([(a[0]-left, a[1]-top), (b[0]-left, b[1]-top)], fill="#a263ca" if path["historical"] else "#237bc0", width=3)
                canvas.paste(overlay, (left, top), overlay)
        for p in path["points"]:
            if inside(p):
                x, y = pixel(p)
                draw.ellipse((x-2, y-2, x+2, y+2), fill="#237bc0")
    label_boxes = []
    for tag, item in records:
        if not inside(item["position"]):
            item["outside_map"] = True
            continue
        x, y = pixel(item["position"])
        color = "#127657" if tag.startswith("H") else "#d14e27" if item["moving"] else "#a56c0b" if item["uncertain"] else "#195caa"
        box = (x-7, y-7, x+7, y+7)
        if tag.startswith("H"):
            draw.rectangle(box, outline=color, fill="white", width=3)
        elif item["moving"]:
            draw.line((x-7, y-7, x+7, y+7), fill=color, width=3)
            draw.line((x-7, y+7, x+7, y-7), fill=color, width=3)
        else:
            draw.ellipse(box, outline=color, fill="white" if item["old"] else color, width=3)
        if item["uncertain"]:
            draw.text((x+7, y-23), "?", font=font, fill=color)
        if item["old"]:
            draw.arc((x-11, y-11, x+11, y+11), 0, 100, fill="#7b657c", width=2)
            draw.arc((x-11, y-11, x+11, y+11), 180, 280, fill="#7b657c", width=2)
        label = f"{tag} {item['name']}"
        tw = draw.textlength(label, font=small) + 10
        lx = min(max(left+2, x+14), max(left+2, left+width-tw-2))
        ly = max(top+2, min(y-8, top+height-21))
        for _ in range(20):
            rect = (lx, ly, lx+tw, ly+20)
            if not any(rect[0] < b[2] and rect[2] > b[0] and rect[1] < b[3] and rect[3] > b[1] for b in label_boxes):
                break
            ly = top+2 + ((ly-top+24) % max(1, height-22))
        label_boxes.append(rect)
        draw.line((x, y, lx, ly+10), fill=color, width=1)
        draw.rectangle(rect, fill="white")
        draw.text((lx+4, ly+1), label, font=small, fill=color)
    robot = scene["robot"]
    if robot and inside(robot["position"]):
        x, y = pixel(robot["position"])
        angle = robot["yaw_rad"] - native["origin"][2]
        end = (x+30*math.cos(angle), y-30*math.sin(angle))
        draw.ellipse((x-8, y-8, x+8, y+8), fill="#cb2862", outline="white", width=2)
        draw.line((x, y, *end), fill="#cb2862", width=4)
        for delta in (-.5, .5):
            draw.line((*end, end[0]-10*math.cos(angle+delta), end[1]+10*math.sin(angle+delta)), fill="#cb2862", width=3)
        draw.text((x+10, y+10), "R", font=font, fill="#cb2862")
    if scene["goal"] and inside(scene["goal"]["position"]):
        x, y = pixel(scene["goal"]["position"])
        draw.polygon([(x,y-12),(x+10,y),(x,y+12),(x-10,y)], outline="#b92c8a", width=3)
        draw.text((x+14,y), "Cél", font=small, fill="#b92c8a")
    scale_m = min((.1, .2, .5, 1, 2, 5), key=lambda m: abs(m/native["resolution_m"]*zoom-width*.2))
    scale_px = scale_m / native["resolution_m"] * zoom
    sy = top+height+28
    draw.line((left, sy, left+scale_px, sy), fill="#182739", width=4)
    for sx in (left, left+scale_px):
        draw.line((sx, sy-5, sx, sy+5), fill="#182739", width=2)
    draw.text((left, sy+10), f"{scale_m:g} m · metrikus méretarány", font=small, fill="#182739")
    draw.text((left, sy+36), "Jelölők és nyilak: képi szimbólumok, nem mért tárgy-/robotméretek.", font=small, fill="#34465c")

    # Build panel independently so every source record remains visible, including long names.
    lines = []
    def add(text="", color="#34465c"):
        lines.extend((s, color) for s in (textwrap.wrap(str(text), width=72) or [""]))
    add("FORRÁSOK ÉS JELMAGYARÁZAT", "#182739")
    add(f"Térkép: {Path(native['path']).name}")
    add(f"ID: {native['map_id']}")
    add(f"Revízió: {native['map_revision']}")
    add(f"Lekérdezés: {utc_human(sources['captured_wall_ns'])}")
    add(f"Forrás: {sources['source_kind']}; spatial rev={sources['spatial']['revision']}")
    add("Fehér: szabad; fekete: foglalt; szürke: ismeretlen SLAM-cella.")
    add("H□: tanított hely; T○: tárgypont; ×: mozgó; ?: bizonytalan (<80% vagy LIKELY/UNKNOWN/CONFLICTING).")
    add("Külső ívek: régi (>60 s), eltérő boot, stale vagy offline ismeret. A jelölések kombinálódnak.")
    add("R→: robot/irány; ◇: cél; kék: Nav2-útvonal; lila: korábbi útvonal. Csonkolt útvonal: csak mintapontok.")
    add("A koordináták a fenti frame-ben, méterben vannak. m/o = eredeti mérési/megfigyelési monotonic ns; e = boot/óraepoch.")
    for note in scene["notes"]:
        add(note, "#9b462d")
    epochs = {item["clock_epoch"] for _, item in records}
    if robot:
        epochs.add(robot["clock_epoch"])
    if sources.get("navigation"):
        epochs.add(sources["navigation"]["clock_epoch"])
    epoch_names = {epoch: f"e{i+1}" for i, epoch in enumerate(sorted(epochs))}
    for epoch, label in epoch_names.items():
        add(f"{label}: {epoch}")
    for tag, item in records:
        add()
        add(f"{tag} · {item['name']} · ({item['position'][0]:+.2f}, {item['position'][1]:+.2f}) m", "#182739")
        add(f"Bizonyosság {item['confidence']:.1%} | {item['object_state'] or 'HELY'} | {item['state']} / {item['freshness']}")
        flags = [label for key, label in (("old", "RÉGI"), ("uncertain", "BIZONYTALAN"), ("moving", "MOZGÓ"), ("outside_map", "KÉPHATÁRON KÍVÜL")) if item.get(key)]
        if flags:
            add(" · ".join(flags))
        add(f"m={item['measurement_time_ns']} o={item['observation_time_ns']} {epoch_names[item['clock_epoch']]}")
    if robot:
        add(f"Robot: ({robot['position'][0]:+.2f}, {robot['position'][1]:+.2f}) m; irány={math.degrees(robot['yaw_rad']):.1f}°")
        add(f"Póz referencia: m={robot['measurement_time_ns']} {epoch_names[robot['clock_epoch']]}" + (" · KORÁBBI" if historical else ""))
        if not inside(robot["position"]):
            add("Robot: a natív kép határán kívül.", "#9b462d")
    if path:
        add(f"Útvonal: m={path['measurement_monotonic_ns']}; {len(path['points'])} pont; {epoch_names[sources['navigation']['clock_epoch']]}")
    if scene["goal"]:
        add(f"Cél: {scene['goal']['position']}; Nav2 snapshot={scene['goal']['measurement_time_ns']} (nem új célmérés)")
        if not inside(scene["goal"]["position"]):
            add("Cél: a natív kép határán kívül.", "#9b462d")
    needed = 32 + len(lines)*20
    if needed > canvas.height:
        larger = Image.new("RGB", (canvas.width, needed), "#f4f6fa")
        larger.paste(canvas, (0,0))
        canvas, draw = larger, ImageDraw.Draw(larger)
    px = left + width + 28
    for i, (line, color) in enumerate(lines):
        draw.text((px, 22+i*20), line, font=small, fill=color)
    output.parent.mkdir(parents=True, exist_ok=True)
    canvas.save(output, "JPEG", quality=94, subsampling=0)


def parser() -> argparse.ArgumentParser:
    result = argparse.ArgumentParser(prog="r map", description=__doc__)
    sub = result.add_subparsers(dest="operation", required=True)
    export = sub.add_parser("export", help="Passzív szemantikus JPG-export; nincs robot-/szenzorindítás.")
    export.add_argument("--offline", action="store_true", help="Csak mentett PublicWorld/SpatialService-adatok.")
    export.add_argument("--map", dest="map_selection", help="Natív SLAM-mentés neve vagy fájlútja; alap: aktív térkép.")
    inputs = export.add_mutually_exclusive_group()
    inputs.add_argument("--world-state", type=Path, help="Mentett PublicWorld state.json (csak --offline).")
    inputs.add_argument("--snapshot", type=Path, help="Korábbi export JSON-ja (csak --offline).")
    export.add_argument("--output", type=Path, help="JPG célút; alap: runtime/terkep/semantic-<UTC>.jpg.")
    export.add_argument("--json", action="store_true", help="Gépi eredményösszegzés.")
    return result


def main(argv=None, *, project_root: Path | None = None) -> int:
    cli = parser()
    args = cli.parse_args(argv)
    if (args.world_state or args.snapshot) and not args.offline:
        cli.error("--world-state és --snapshot használatához --offline kell")
    root = Path(project_root or Path(__file__).resolve().parents[1]).resolve()
    try:
        snapshot = read_json(args.snapshot) if args.snapshot else None
        if snapshot and snapshot.get("schema") != SCHEMA:
            raise ValueError("Ismeretlen export-snapshot")
        native = load_native(root, args.map_selection or (snapshot["map"]["path"] if snapshot else None))
        if snapshot:
            if not same_map(snapshot["map"], native) or snapshot["map"]["assets"] != native["assets"]:
                raise ValueError("Az export-snapshot és a natív térkép eltér")
            sources = snapshot["sources"]
        elif args.offline:
            sources = offline_sources(args.world_state or root / "runtime/public_world/state.json")
        else:
            sources = asyncio.run(live_sources(root, native))
        scene = make_scene(sources, native, historical=args.offline)
        suffix = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S.%fZ")
        output = args.output or root / "runtime/terkep" / f"semantic-{suffix}.jpg"
        output = output.expanduser().resolve()
        if output.suffix.lower() not in {".jpg", ".jpeg"}:
            raise ValueError("A kimenet kiterjesztése .jpg vagy .jpeg legyen")
        if output.exists() or output.with_suffix(".json").exists():
            raise ValueError(f"A kimenet már létezik: {output}")
        render(native, sources, scene, output, historical=args.offline)
        atomic_json(output.with_suffix(".json"), {"schema": SCHEMA, "map": native, "sources": sources,
                    "scene": scene, "exported_wall_ns": time.time_ns(), "historical": args.offline})
        summary = {"jpg": str(output), "snapshot": str(output.with_suffix(".json")),
                   "places": len(scene["places"]), "objects": len(scene["objects"]),
                   "robot": scene["robot"] is not None, "path": scene["path"] is not None,
                   "goal": scene["goal"] is not None, "notes": scene["notes"]}
        print(json.dumps(summary, ensure_ascii=False, indent=2) if args.json else
              f"JPG: {output}\nSnapshot: {output.with_suffix('.json')}\n" + "\n".join(scene["notes"]))
        return 0
    except (OSError, ValueError, KeyError, TypeError, RuntimeError, asyncio.TimeoutError) as exc:
        print(f"Térképexport sikertelen: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
