"""Preparation has its own bounded RPC budget and preserves owner failures."""
import asyncio
import json

import pytest

from r2b4_orchestration.robot_protocol import SCHEMA
from r2b4_orchestration.robot_sdk import AsyncRobotSDK


@pytest.mark.parametrize("owner_error", [None, "Nav2 readiness timeout: lifecycle inactive"])
def test_cold_preparation_outlives_ordinary_rpc_but_returns_actual_owner_result(tmp_path, owner_error):
    async def scenario():
        requests = []
        tasks = set()
        async def handler(reader, writer):
            task = asyncio.current_task()
            tasks.add(task)
            try:
                request = json.loads(await reader.readline())
                requests.append(request)
                await asyncio.sleep(.2)
                response = {"schema": SCHEMA, **({"error": owner_error} if owner_error else
                    {"result": {"ready": True}})}
                writer.write(json.dumps(response).encode()+b"\n")
                await writer.drain()
            except (BrokenPipeError, ConnectionResetError):
                pass
            finally:
                writer.close()
                try:
                    await writer.wait_closed()
                except (BrokenPipeError, ConnectionResetError):
                    pass
                tasks.discard(task)
        path = tmp_path/"robot.sock"
        server = await asyncio.start_unix_server(handler, path=str(path))
        sdk = AsyncRobotSDK(path, timeout_s=.05, prepare_timeout_s=1.)
        async with server:
            if owner_error:
                with pytest.raises(RuntimeError, match="lifecycle inactive"):
                    await sdk.call("motion.prepare", following=True)
            else:
                assert await sdk.call("motion.prepare", following=True) == {"ready": True}
            # Preparation policy must not lengthen arbitrary reads or STOP.
            with pytest.raises(TimeoutError):
                await sdk.read("test.delayed_read")
            await asyncio.gather(*tuple(tasks))
        assert requests[0]["parameters"] == {"following": True}
        assert "timeout_s" not in requests[0]
    asyncio.run(scenario())


def test_preparation_budget_expiry_is_bounded_and_names_the_failed_operation(tmp_path):
    async def scenario():
        async def handler(reader, writer):
            await reader.readline()
            await reader.read()  # The expired client must close its socket.
            writer.close()
            await writer.wait_closed()
        path = tmp_path/"robot.sock"
        server = await asyncio.start_unix_server(handler, path=str(path))
        async with server:
            sdk = AsyncRobotSDK(path, prepare_timeout_s=.05)
            with pytest.raises(TimeoutError, match=r"motion.prepare.*preparation budget"):
                await sdk.call("motion.prepare", following=True)
    asyncio.run(scenario())
