"""LVL0 integration: cruise, learn, visit and name stationary objects."""
import asyncio
import math
import time


async def run(robot, duration_s=60, timeout_s=300, capture_mode="full",
              capture_hz=5, standoff_m=1.0, navigation_timeout_s=60):
    started = time.monotonic()
    deadline = started + timeout_s
    objects, visited, attempts, steps = {}, [], [], []
    status = "COMPLETED"

    def remaining():
        return deadline - time.monotonic()

    async def invoke(name, **params):
        t = time.monotonic()
        entry = {"skill": name, "parameters": params}
        steps.append(entry)
        try:
            result = await robot.skill.invoke(name, **params)
            # Keep large landmark payloads out of the 32 KiB worker result.
            entry["result"] = ({k: v for k, v in result.items() if k != "objects"}
                               if name == "remember_objects" else result)
            return result
        except BaseException as exc:
            entry["error"] = f"{type(exc).__name__}: {exc}"
            raise
        finally:
            entry["elapsed_s"] = round(time.monotonic() - t, 3)

    try:
        async with asyncio.timeout(timeout_s):
            # RC prepares the capture session. Wait for its actual execution
            # before starting the independent observation demand.
            async with asyncio.TaskGroup() as group:
                cruise = group.create_task(invoke("room_cruise", duration_s=duration_s,
                    capture_mode=capture_mode, capture_hz=capture_hz, capture=True))
                async def learn():
                    while not cruise.done():
                        session = await robot.skill.invoke("read_state", resource="motion.session")
                        if session.get("running") is True:
                            break
                        await asyncio.sleep(.2)
                    try:
                        return await invoke("remember_objects", duration_s=duration_s)
                    except RuntimeError as exc:
                        if str(exc) != "NO_STATIONARY_OBJECT_OBSERVED":
                            raise
                        return {"objects": []}
                learning = group.create_task(learn())
            for fact in learning.result().get("objects", []):
                value = fact["value"]
                key = value["landmark_id"]
                if key not in objects or fact["measurement_time_ns"] > objects[key]["measurement_time_ns"]:
                    objects[key] = {"entity_id": key, "label": value["label"],
                        "x_m": value["x_m"], "y_m": value["y_m"],
                        "measurement_time_ns": fact["measurement_time_ns"]}
            await invoke("speak", text=f"{len(objects)} különböző tárgyat találtam a szobában.",
                         timeout_s=min(30, remaining()))
            pending = set(objects)
            while pending:
                context = await robot.skill.invoke("read_state", resource="spatial.context")
                pose = context["global_pose"]
                key = min(pending, key=lambda k: (math.hypot(objects[k]["x_m"]-pose["x_m"],
                    objects[k]["y_m"]-pose["y_m"]), k))
                pending.remove(key)
                obj = objects[key]
                attempt = {"entity_id": key, "label": obj["label"], "robot_pose": pose,
                    "distance_m": math.hypot(obj["x_m"]-pose["x_m"], obj["y_m"]-pose["y_m"])}
                attempts.append(attempt)
                result = await invoke("approach_object", entity_id=key, standoff_m=standoff_m,
                                      timeout_s=min(navigation_timeout_s, remaining()))
                attempt["navigation_status"] = result.get("status")
                if result.get("status") != "COMPLETED":
                    status = "PARTIAL"
                    break
                visited.append(key)
                await invoke("speak", text=f"Ez itt: {obj['label']}.", timeout_s=min(30, remaining()))
    except TimeoutError:
        status = "TIMEOUT"
    except Exception as exc:
        status = "FAILED"
        steps.append({"error": f"{type(exc).__name__}: {exc}"})
    return {"status": status, "elapsed_s": round(time.monotonic()-started, 3),
            "capture_requested": {"mode": capture_mode, "hz": capture_hz},
            "object_count": len(objects), "objects": list(objects.values()),
            "visited_count": len(visited), "visited": visited,
            "unvisited": sorted(set(objects)-set(visited)), "attempts": attempts, "steps": steps}
