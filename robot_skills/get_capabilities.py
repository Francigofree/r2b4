"""Discover installed public operations, with their current owner readiness."""
import json


async def run(robot, search: str = "", kind: str | None = None,
              offset: int = 0, limit: int = 8) -> dict:
    if not isinstance(search, str) or len(search) > 512 or kind not in {None, "read", "action"}:
        raise ValueError("search must be bounded text; kind must be read, action or null")
    if type(offset) is not int or offset < 0 or type(limit) is not int or not 1 <= limit <= 32:
        raise ValueError("offset must be nonnegative and limit in 1..32")
    catalog = await robot.capabilities()
    matches = [(name, item) for name, item in sorted(catalog["capabilities"].items())
               if (kind is None or item.get("kind") == kind)
               and (not search or search.casefold() in str((name, item)).casefold())]
    page = {}
    for name, item in matches[offset:offset + limit]:
        compact = {key: item[key] for key in ("kind", "supported", "available", "ready", "reason",
                   "parameters", "level", "read_only", "requires_motion", "category") if key in item}
        compact["description"] = str(item.get("summary", item.get("description", "")))[:512]
        if len(json.dumps({**page, name: compact}).encode()) > 24_000:
            if not page:
                raise ValueError("capability descriptor too large; use read_state with a field selection")
            break
        page[name] = compact
    next_offset = offset + len(page)
    return {"capabilities": page, "total": len(matches),
            "next_offset": next_offset if next_offset < len(matches) else None}
