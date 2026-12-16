"""SDK and a real isolated skill work without importing any V3 package."""
from pathlib import Path
import subprocess
import sys


def test_real_sdk_socket_and_worker_with_v3_imports_forbidden(tmp_path):
    script = r'''
import sys, importlib.abc
class NoV3(importlib.abc.MetaPathFinder):
    def find_spec(self, fullname, path=None, target=None):
        if fullname == 'v3' or fullname.startswith('v3.'):
            raise AssertionError('V3 imported by SDK: ' + fullname)
sys.meta_path.insert(0, NoV3())
import asyncio, json, time
from pathlib import Path
from r2b4_orchestration.robot_protocol import SCHEMA
from r2b4_orchestration.robot_sdk import AsyncRobotSDK
from r2b4_orchestration.skill_library import SkillLibrary
from r2b4_orchestration.skill_runtime import SkillRuntime
from r2b4_orchestration.skill_observation import SkillObservationAdapter
from r2b4_orchestration.vision_client import VisionClient
root = Path(sys.argv[1])
async def main():
    calls = []
    async def handle(reader, writer):
        request = json.loads(await reader.readline())
        calls.append(request)
        result = {'measurement_time_ns': 123, 'sequence': 7} if request['operation'] == 'read' else {'status': 'STOPPED' if request['operation'] == 'stop' else 'COMPLETED'}
        writer.write((json.dumps({'schema': SCHEMA, 'result': result}) + '\n').encode())
        await writer.drain()
        writer.close()
        await writer.wait_closed()
    socket = root / 'sdk.sock'
    server = await asyncio.start_unix_server(handle, str(socket))
    library = SkillLibrary(root / 'robot_skills')
    library.create('neutral', """import sys
async def run(robot):
    assert not any(name == 'v3' or name.startswith('v3.') for name in sys.modules)
    sample = await robot.read('test.sensor')
    result = await robot.call('motion.turn_by', angle_deg=5)
    await robot.stop()
    return {'sample': sample, 'status': result['status']}
""")
    runtime = SkillRuntime(library, socket)
    try:
        run = runtime.start('neutral')
        deadline = time.monotonic() + 5
        while runtime.active:
            assert time.monotonic() < deadline
            await asyncio.sleep(.01)
        terminal = runtime.status(run['run_id'])
        assert terminal['state'] == 'SUCCEEDED', terminal
        assert terminal['result'] == {'sample': {'measurement_time_ns': 123, 'sequence': 7}, 'status': 'COMPLETED'}
        assert [row['operation'] for row in calls] == ['read', 'call', 'stop']
        assert all(row['invocation_id'] == run['run_id'] for row in calls)
    finally:
        runtime.close()
        server.close()
        await server.wait_closed()
asyncio.run(main())
'''
    result = subprocess.run([sys.executable, "-c", script, str(tmp_path)],
                            cwd=Path(__file__).resolve().parents[3], capture_output=True, text=True, timeout=15)
    assert result.returncode == 0, result.stdout + result.stderr
