"""A new functional recipe needs source + catalog, never a controller branch."""
import asyncio
import json
from pathlib import Path
import time

from tests.packs.feature.test_robot_skill_sdk import robot_service, eventually
from tests.packs.feature.test_hyperactive_life import configure, poll
from tests.packs.feature.test_skill_audio import audio_stack
from r2b4_orchestration import skill_tasks

# Deliberately absent from every production controller and policy.
SOURCE = '''
async def run(robot, marker, timeout_s=3):
    return await robot.skill.task("mark_fixture", {"marker": marker}, timeout_s=timeout_s)

class Task:
    requires_motion = False
    observe_environment = False

    @staticmethod
    def request(parameters, context, now):
        return {"type": "fixture_mark", "skill": "mark_fixture", "task_skill": "mark_fixture",
            "target": parameters["marker"], "parameters": parameters, "wait_s": 0, "purpose": "Speak this exact marker."}

    @staticmethod
    def recipe(activity):
        from r2b4_orchestration.task_graph import TaskGraph, TaskNode, TaskNodeKind
        return TaskGraph((TaskNode("mark", TaskNodeKind.ACTION, action="skill.speak",
            parameters={"text": activity["target"], "timeout_s": 1}),), "mark",
            constraints=(("life_objective", activity),), method_id="skill.mark_fixture", method_version="1")

    @staticmethod
    def bind(original, node, state, context, now):
        return {**original, "skill": "speak", "parameters": dict(node.parameters)}, None

    @staticmethod
    async def execute_step(robot, activity, announce):
        return await robot.skill.invoke(activity["skill"], **activity["parameters"])

    @staticmethod
    def audio(state, activity, action, parameters, result, environment, now):
        if action == "hri.speak" and parameters.get("text") == activity["target"]:
            state["job_id"] = result.get("job_id")
        if result.get("job_id") and result["job_id"] == state.get("job_id"):
            state["receipt"] = dict(result)

    @staticmethod
    def observe(*args, **kwargs):
        pass

    @staticmethod
    def completion_input(ctx, activity):
        return {}

    @staticmethod
    def complete(ctx, state, activity, *, announce, inputs):
        if state.get("receipt", {}).get("status") != "PLAYED":
            raise RuntimeError("FIXTURE_DELIVERY_UNPROVEN")
        return {"marker": activity["target"], "delivery": state["receipt"]}, "COMPLETED", {}

    @staticmethod
    def persist_completion(ctx, activity):
        ctx.save()

    @staticmethod
    def perception_target(*args):
        return None

    @staticmethod
    def wait_for_context(*args):
        return False

    @staticmethod
    def interruption_message(*args):
        return None

    @staticmethod
    def abandon(*args, **kwargs):
        pass
'''


def fixture_catalog(tmp_path, monkeypatch):
    root = tmp_path / 'recipes'
    root.mkdir()
    (root / 'mark_fixture.py').write_text(SOURCE)
    (root / 'basic.json').write_text(json.dumps({'mark_fixture': {
        'level': 2, 'task_recipe': True, 'requires_motion': False, 'uses': []}}))
    monkeypatch.setattr(skill_tasks, 'RECIPE_ROOT', root)


def test_new_recipe_is_standalone_parameterized_and_uses_one_goal_cursor(tmp_path, monkeypatch):
    fixture_catalog(tmp_path, monkeypatch)
    spoken = []
    async def scenario():
        async with robot_service(tmp_path) as (owner, backend, sdk):
            await configure(owner)
            await sdk.skill.create('mark_fixture', SOURCE)
            await sdk.skill.create('speak', (Path(__file__).parents[3] / 'robot_skills/speak.py').read_text())
            done = asyncio.Event()
            polling = asyncio.create_task(poll(owner, done))
            try:
                for marker in ('first target', 'another target'):
                    run = await sdk.skill.run('mark_fixture', marker=marker)
                    await eventually(lambda: not owner.skills.active, timeout=6)
                    result = await sdk.skill.status(run['run_id'])
                    assert result['state'] == 'SUCCEEDED', result
                    assert result['result']['scope'] == 'SKILL_TASK'
                    assert result['result']['result']['marker'] == marker
                    events = [e for e in owner.brain.history() if e.state.skill_run_id == run['run_id']]
                    assert len({e.state.goal_id for e in events}) == 1
                    assert all(e.state.origin is None for e in events)
                    assert all(dict(e.state.life).get('program') == 'task' for e in events)
                    assert not any(e.kind in {'HOME_ORIGIN_CAPTURED', 'HOME_CLOSING_STARTED'} for e in events)
                    assert any(e.state.current_node_id == 'mark' for e in events)
                    audio_events = [e.to_jsonable() for e in events if e.kind == 'SKILL_TASK_AUDIO_OBSERVED']
                    receipts = [e['life']['skill_task']['state']['receipt'] for e in audio_events]
                    assert receipts[0]['status'] != 'PLAYED' and receipts[-1]['status'] == 'PLAYED'
                    # Completion and later callbacks cannot mutate an earlier receipt snapshot.
                    before = [e.to_jsonable() for e in events]
                    count = len(owner.brain.history())
                    owner.life.life_audio(run['run_id'], 'hri.job', {},
                        {'job_id': receipts[-1]['job_id'], 'status': 'FAILED'}, 'old-activity')
                    assert len(owner.brain.history()) == count
                    assert [e.to_jsonable() for e in events] == before
                    assert not any(call[0] in {'v3.command.explore', 'v3.command.navigate'} for call in backend.calls)
                assert 'first target' in spoken and 'another target' in spoken
            finally:
                done.set()
                await polling
    # The worker imports the installed package, not the host's monkeypatch. The
    # SDK only names the recipe; lookup/admission belongs exclusively to host.
    with audio_stack(tmp_path, play=lambda text, **kw: spoken.append(text) or 'test-player'):
        asyncio.run(scenario())


def test_stop_during_storage_cannot_advance_recipe_cursor(tmp_path, monkeypatch):
    import threading
    fixture_catalog(tmp_path, monkeypatch)
    entered, release = threading.Event(), threading.Event()
    async def scenario():
        async with robot_service(tmp_path) as (owner, backend, sdk):
            await configure(owner)
            await sdk.skill.create('mark_fixture', SOURCE)
            await sdk.skill.create('speak', (Path(__file__).parents[3] / 'robot_skills/speak.py').read_text())
            original = owner.life.persist
            def delayed_save(*, force=False):
                entered.set()
                if not release.wait(4):
                    raise RuntimeError('TEST_STORAGE_TIMEOUT')
                return original(force=force)
            owner.life.persist = delayed_save
            done = asyncio.Event()
            polling = asyncio.create_task(poll(owner, done))
            try:
                run = await sdk.skill.run('mark_fixture', marker='held result')
                await eventually(entered.is_set)
                goal = owner.brain.snapshot()['primary_goal']
                assert goal['life']['phase'] == 'COMPLETING' and goal['current_node_id'] == 'mark'
                # Fresh results still cannot select another node while commit is pending.
                try:
                    owner.life.next_life_activity(run['run_id'])
                except RuntimeError as error:
                    assert str(error) == 'LIFE_ACTIVITY_STILL_PENDING'
                else:
                    raise AssertionError('cursor escaped a pending commit')
                # Revoke while I/O is blocked. The existing STOP path must return.
                await asyncio.wait_for(asyncio.to_thread(owner.preempt, 'TEST_STOP_DURING_SAVE'), 1)
                release.set()
                await eventually(lambda: not owner.skills.active)
                events = [e for e in owner.brain.history() if e.state.skill_run_id == run['run_id']]
                assert not any(e.kind in {'LIFE_ACTIVITY_COMPLETED', 'LIFE_PLAN_ADVANCED', 'LIFE_PLAN_COMPLETED'}
                               and (dict(e.state.life).get('activity') or {}).get('target') == 'held result'
                               for e in events)
                assert (await sdk.skill.status(run['run_id']))['state'] != 'SUCCEEDED'
                assert not backend.active
            finally:
                release.set()
                done.set()
                await polling
    with audio_stack(tmp_path, play=lambda text, **kw: 'test-player'):
        asyncio.run(scenario())


def test_storage_failure_is_terminal_without_success_or_cursor_advance(tmp_path, monkeypatch):
    fixture_catalog(tmp_path, monkeypatch)
    async def scenario():
        async with robot_service(tmp_path) as (owner, backend, sdk):
            await configure(owner)
            await sdk.skill.create('mark_fixture', SOURCE)
            await sdk.skill.create('speak', (Path(__file__).parents[3] / 'robot_skills/speak.py').read_text())
            owner.life.persist = lambda *, force=False: False
            done = asyncio.Event()
            polling = asyncio.create_task(poll(owner, done))
            try:
                run = await sdk.skill.run('mark_fixture', marker='unsaved result')
                await eventually(lambda: not owner.skills.active)
                result = await sdk.skill.status(run['run_id'])
                assert result['state'] == 'FAILED' and 'SKILL_TASK_MEMORY_NOT_DURABLE' in result['error'], result
                events = [e.to_jsonable() for e in owner.brain.history() if e.state.skill_run_id == run['run_id']]
                failure = next(e for e in events if e['kind'] == 'LIFE_COMPLETION_FAILED')
                assert failure['life']['phase'] == 'ABORTED'
                assert failure['current_node_id'] is None and failure['task_graph'] is None
                assert not failure['life'].get('completion') and not failure['life'].get('skill_task')
                assert not any(e['kind'] in {'LIFE_ACTIVITY_COMPLETED', 'LIFE_PLAN_ADVANCED', 'LIFE_PLAN_COMPLETED'}
                    and (e['life'].get('activity') or {}).get('target') == 'unsaved result' for e in events)
                assert not backend.active
            finally:
                done.set()
                await polling
    with audio_stack(tmp_path, play=lambda text, **kw: 'test-player'):
        asyncio.run(scenario())


def test_normal_window_stops_then_drains_one_pending_commit_before_finishing(tmp_path, monkeypatch):
    import threading
    fixture_catalog(tmp_path, monkeypatch)
    entered, release = threading.Event(), threading.Event()
    async def scenario():
        async with robot_service(tmp_path) as (owner, backend, sdk):
            await configure(owner)
            await sdk.skill.create('mark_fixture', SOURCE)
            await sdk.skill.create('speak', (Path(__file__).parents[3] / 'robot_skills/speak.py').read_text())
            original = owner.life.persist
            def delayed_save(*, force=False):
                entered.set()
                if not release.wait(4):
                    raise RuntimeError('TEST_STORAGE_TIMEOUT')
                return original(force=force)
            owner.life.persist = delayed_save
            done = asyncio.Event()
            polling = asyncio.create_task(poll(owner, done))
            try:
                run = await sdk.skill.run('mark_fixture', marker='drained result', timeout_s=.3)
                await eventually(entered.is_set)
                await eventually(lambda: owner.brain.snapshot()['primary_goal']['life'].get('finish_requested'))
                goal = owner.brain.snapshot()['primary_goal']
                assert goal['life']['phase'] == 'COMPLETING' and goal['current_node_id'] == 'mark'
                assert not backend.active
                try:
                    owner.life.next_life_activity(run['run_id'])
                except RuntimeError as error:
                    assert str(error) == 'LIFE_ACTIVITY_STILL_PENDING'
                else:
                    raise AssertionError('window end admitted another activity')
                release.set()
                await eventually(lambda: not owner.skills.active)
                result = await sdk.skill.status(run['run_id'])
                assert result['state'] == 'SUCCEEDED', result
                assert result['result']['result']['marker'] == 'drained result'
                events = [e.to_jsonable() for e in owner.brain.history() if e.state.skill_run_id == run['run_id']]
                assert sum(e['kind'] == 'LIFE_PLAN_COMPLETED' for e in events) == 1
                pending = next(i for i,e in enumerate(events) if e['kind'] == 'LIFE_FINISH_REQUESTED')
                assert not any(e['kind'] == 'LIFE_ACTIVITY_SELECTED' for e in events[pending:])
                assert events[-1]['life']['phase'] == 'WINDOW_ENDED'
            finally:
                release.set()
                done.set()
                await polling
    with audio_stack(tmp_path, play=lambda text, **kw: 'test-player'):
        asyncio.run(scenario())
