"""Independent Following Server lifecycle through the existing Nav2 supervisor."""
from functools import partial

from tools import nav2_planner

start = partial(nav2_planner.start, service="following")
stop = partial(nav2_planner.stop, service="following")
status = partial(nav2_planner.status, service="following")
acquire = partial(nav2_planner.acquire, service="following")
release = partial(nav2_planner.release, service="following")
release_consumer = partial(nav2_planner.release_consumer, service="following")
