"""HOME H2 on the production SDK/worker/Brain, with controlled person/audio owners."""
import asyncio
import json
import time
from types import SimpleNamespace

import pytest

from r2b4_orchestration.person_interaction import name_reply, view, reference
from r2b4_orchestration.person_identity import PersonIdentity
from r2b4_orchestration.world_model import PublicWorldModel, WorldQuery
from tests.packs.feature.test_home_life import HomeBackend, HomeScene, setup_home
from tests.packs.feature.test_hyperactive_life import ROOT, poll
from tests.packs.feature.test_robot_skill_sdk import robot_service, eventually
from tests.packs.feature.test_skill_audio import audio_stack


class PersonScene(HomeScene):
    def snapshot(self):
        state = super().snapshot()
        now = state['observed_monotonic_ns']
        state['robot_pose'] = dict(x_m=self.backend.x, y_m=self.backend.y, yaw_rad=self.backend.yaw, measurement_ns=now)
        state['processed_image']['person_count'] = 2
        state['tracks'] = [dict(track_id='person-'+str(i)+':tracker', x_m=x, y_m=y, confidence=.9,
            measurement_monotonic_ns=now-20_000_000, prediction_valid_until_ns=now+250_000_000,
            estimate_status='OBSERVED') for i,(x,y) in enumerate(((3.,0.),(0.,3.)))]
        state['objects'] += [dict(object_id=t['track_id'], label='person', confidence=.9,
            image_measurement_ns=t['measurement_monotonic_ns'], range_measurement_ns=t['measurement_monotonic_ns'],
            range_scan_ns=now-40_000_000, range_status='FRESH', range_valid_until_ns=now+250_000_000,
            position_odom_m=[t['x_m'],t['y_m']], clothing_color=color)
            for t,color in zip(state['tracks'],('blue','red'))]
        return state


def test_two_people_are_prioritized_named_once_and_saved_without_changing_object_return_path(tmp_path):
    spoken = []
    service = None
    def play(text, *, cancel_event):
        spoken.append(text)
        service._microphone.reads = 0
        return 'test-player'
    def transcribe(utterance):
        question = next(t for t in reversed(spoken) if 'Hogy hívnak' in t)
        return 'Anna vagyok, kék felsőben.' if 'kék' in question else 'Péter vagyok, piros felsőben.'

    async def scenario():
        async with robot_service(tmp_path, backend_factory=HomeBackend) as (owner, backend, sdk):
            await setup_home(owner, backend)
            for name in ('approach_person','ask_person_name','meet_person'):
                owner.skill_library.create(name,(ROOT/'robot_skills'/(name+'.py')).read_text())
            owner.object_observation.client_factory = lambda: PersonScene(backend)
            done = asyncio.Event()
            polling = asyncio.create_task(poll(owner,done))
            try:
                run = await sdk.skill.run('home_life', duration_s=8, activity_s=.15, announce=True, return_timeout_s=3)
                await eventually(lambda: not owner.skills.active, timeout=16)
                result = await sdk.skill.status(run['run_id'])
                assert result['state'] == 'SUCCEEDED', result
                encounters = owner.world.read('skill:run:'+run['run_id'],'encounters').value['attempts']
                assert {r.get('name') for r in encounters} == {'Anna','Péter'}, encounters
                assert len(encounters) == 2
                assert all(r['audio']['microphone_released'] and r['audio']['question_played'] for r in encounters)
                assert all(r['audio']['listening_started_ns'] >= r['audio']['question_finished_ns'] for r in encounters)
                events = [r['value'] for line in (tmp_path/'runtime/public_world/events.ndjson').read_text().splitlines()
                          if (r := json.loads(line)).get('kind') == 'brain' and r['value'].get('kind') == 'LIFE_ACTIVITY_SELECTED']
                kinds = [e['life']['activity']['type'] for e in events]
                assert kinds.index('home_person_encounter') < kinds.index('home_object_visit'), kinds
                assert result['result']['return']['result']['arrival_verified'] is True
                assert len([s for s in spoken if 'Hogy hívnak' in s]) == 2
                assert not backend.active and not owner.object_observation.active and owner._person_client is None
                restored = PublicWorldModel.from_state(json.loads((tmp_path/'runtime/public_world/state.json').read_text()),
                    clock_ns=time.monotonic_ns, clock_epoch='next-boot')
                identity = PersonIdentity(restored,clock_ns=time.monotonic_ns)
                assert identity.resolve('Anna') and identity.resolve('Péter')
                assert not identity.has_bindings
                assert len(restored.query(WorldQuery(attribute='encounter',domain='task_experience')).facts) == 2
            finally:
                done.set()
                await polling
    with audio_stack(tmp_path,play=play,transcribe=transcribe) as (audio,_,__):
        service = audio
        asyncio.run(scenario())


@pytest.mark.parametrize('reply,multiple,color,status,name',[
    ('Anna vagyok.',False,None,'NAMED','Anna'),
    ('A nevem Péter.',False,None,'NAMED','Péter'),
    ('Anna vagyok.',True,'blue','SPEAKER_UNCERTAIN',None),
    ('Anna vagyok, kék felsőben.',True,'blue','NAMED','Anna'),
    ('Anna vagyok, piros felsőben.',True,'blue','UNCLEAR',None),
    ('Nem szeretnék beszélgetni.',False,None,'DECLINED',None),
    ('Menj a konyhába.',False,None,'UNCLEAR',None),
])
def test_names_are_human_declarations_and_multiple_people_require_attribution(reply,multiple,color,status,name):
    result = name_reply(reply,multiple=multiple,clothing=color)
    assert result['status'] == status
    assert result.get('name') == name


def test_approach_never_retargets_or_enters_personal_space():
    from r2b4_orchestration.behavior_system import _PersonApproach, BehaviorLifecycle
    now = time.monotonic_ns()
    epoch = dict(bridge_generation=1,source_session_id=2,source_pid=1123,odom_generation=1)
    person = dict(schema='R2B4_PERSON_STATE_V1',running=True,error=None,observed_monotonic_ns=now,
        tracker_generation='tracker',vision_generation='camera',frame_id='R2B4_ODOM_LOCAL',odometry_epoch=epoch,
        robot_pose=dict(x_m=0.,y_m=0.,yaw_rad=0.,measurement_ns=now),
        tracks=[dict(track_id='person-0:tracker',x_m=3.,y_m=0.,confidence=.9,
            measurement_monotonic_ns=now,prediction_valid_until_ns=now+250_000_000,estimate_status='OBSERVED')])
    actions = []
    robot = SimpleNamespace(read=lambda name:person,execute=lambda action,**p:actions.append((action,p)) or {'command_id':'c'})
    approach = _PersonApproach(lambda:now)
    approach.start(robot,{'target_track_id':'person-0:tracker'})
    assert actions[0][0] == 'v3.command.navigate'
    assert 1.0 <= 3.-actions[0][1]['x_m'] <= 1.3
    state = SimpleNamespace(mission_id='mission-c',lifecycle=BehaviorLifecycle.ACTIVE)
    status = dict(monotonic_ns=now,estimate={'localization_quality':{'generation':1},
        'local_pose':{'frame_id':'R2B4_ODOM_LOCAL','x_m':2.1,'y_m':0.,'yaw_rad':0.}})
    assert approach.step(robot,state,status).reason == 'PERSON_PERSONAL_SPACE'
    status['estimate']['local_pose']['x_m']=0.
    person['tracks'][0]['x_m']=3.5
    assert approach.step(robot,state,status).reason == 'PERSON_TARGET_MOVED'
    person['tracker_generation']='replacement'
    assert approach.step(robot,state,status).reason == 'PERSON_TARGET_LOST'
    assert len(actions) == 1


def test_clothing_metadata_uses_existing_libcamera_channel_convention_and_rejects_mixed_crop():
    import numpy as np
    from r2b4_perception.clothing_color import clothing_color
    from r2b4_perception.object_detection import ImageBox
    pixels = np.zeros((100,100,3),dtype=np.uint8)
    pixels[:,:,0]=255  # RGB888 packed bytes are blue, green, red.
    frame=SimpleNamespace(pixel_format='RGB888',width=100,height=100,stride_bytes=300,image_bytes=pixels.tobytes())
    assert clothing_color(frame,ImageBox(0.,0.,1.,1.)) == 'blue'
    pixels[:,::2]=[0,0,255]
    frame.image_bytes=pixels.tobytes()
    assert clothing_color(frame,ImageBox(0.,0.,1.,1.)) is None


def test_existing_name_cannot_merge_different_people_and_unknown_encounters_survive_restart():
    from r2b4_orchestration.person_identity import PersonTeaching
    now=time.monotonic_ns()
    world=PublicWorldModel(clock_ns=lambda:now)
    identity=PersonIdentity(world,clock_ns=lambda:now)
    state=dict(schema='R2B4_PERSON_STATE_V1',running=True,error=None,observed_monotonic_ns=now,
        tracker_generation='tracker',vision_generation='camera',frame_id='R2B4_ODOM_LOCAL',
        odometry_epoch=dict(bridge_generation=1,source_session_id=2,source_pid=1123,odom_generation=1),
        tracks=[dict(track_id=f'person-{i}:tracker',x_m=3.,y_m=float(i),confidence=.9,
            measurement_monotonic_ns=now,prediction_valid_until_ns=now+250_000_000,estimate_status='OBSERVED') for i in range(2)])
    first=identity.teach(PersonTeaching('Anna','request1',target_track_id='person-0:tracker'),person_state=state)
    note=identity.remember_encounter(target=reference('person-1:tracker',state,now),person_state=state,run_id='run',outcome='ANSWERED',
        audio=dict(text='Anna vagyok, kék felsőben.',job_id='job',multiple_people=True,clothing='blue'))
    assert note['status'] == 'IDENTITY_UNCERTAIN' and note['name'] is None
    assert identity.resolve('Anna') == first['entity_id']
    assert len(world.query(WorldQuery(attribute='identity',domain='person_identity')).facts)==1
    saved=world.export_state()
    restored=PublicWorldModel.from_state(json.loads(json.dumps(saved)),clock_ns=lambda:now,clock_epoch='after-restart')
    assert restored.read(note['entity_id'],'encounter').observation is not None
    assert not PersonIdentity(restored,clock_ns=lambda:now).has_bindings


def test_atomic_name_turn_disables_mic_until_playback_and_releases_before_transcription():
    from r2b4_voice.skill_audio import SkillAudioRequests
    from r2b4_voice.voice_service import VoiceConversationService, VoiceServiceConfig
    from v3.adapters.microphone import MicrophoneState
    from tests.packs.feature.test_skill_audio import Microphone
    class Mic(Microphone):
        capturing = True
        def start(self):
            self.capturing = True
            return True
        def stop(self):
            self.capturing = False
        def health(self):
            return SimpleNamespace(state=MicrophoneState.CAPTURING if self.capturing else MicrophoneState.STOPPED,
                                   sequence=self.sequence)
    mic=Mic()
    requests=SkillAudioRequests()
    calls=[]
    def play(text,*,cancel_event):
        assert not mic.capturing
        calls.append('played')
        return 'test'
    def transcribe(utterance):
        assert not mic.capturing
        calls.append('transcribed')
        return 'Anna vagyok.'
    service=VoiceConversationService(mic,SimpleNamespace(transcribe=transcribe),
        SimpleNamespace(robot_running=lambda:False),SimpleNamespace(execute=lambda *a,**kw:None),None,
        SimpleNamespace(synthesize=lambda text:text,model='fake',voice='hu'),SimpleNamespace(play=play),
        audio_requests=requests,stop_recognizer=SimpleNamespace(),
        config=VoiceServiceConfig(llm_enabled=False,stop_interrupt_enabled=True,speaker_settle_s=.001))
    job=requests.request('hri.ask',{'text':'Hogy hívnak?','timeout_s':1})
    assert service._serve_skill_audio()
    receipt=requests.request('hri.job',{'job_id':job['job_id']})
    assert calls == ['played','transcribed']
    assert receipt['status']=='HEARD' and receipt['microphone_released'] is True
    assert receipt['question_finished_ns'] <= receipt['listening_started_ns'] <= receipt['listening_finished_ns']
    assert not mic.capturing


def test_brief_person_sighting_interrupts_cruise_but_never_admits_motion_from_old_interest(tmp_path):
    import threading
    class BlinkScene(PersonScene):
        visible=False
        def snapshot(self):
            state=super().snapshot()
            state['objects']=[o for o in state['objects'] if o['label']=='person'] if self.visible else []
            if not self.visible:
                state['tracks']=[]
                state['processed_image']['person_count']=0
            return state
    async def scenario():
        with audio_stack(tmp_path):
            async with robot_service(tmp_path,backend_factory=HomeBackend) as (owner,backend,sdk):
                await setup_home(owner,backend)
                backend.empty_scene=True
                scene=BlinkScene(backend)
                owner.object_observation.client_factory=lambda:scene
                review_entered=threading.Event(); release_review=threading.Event()
                dispatch=owner.dispatch
                def pause_review(request):
                    if request.get('action')=='brain.life.review' and not release_review.is_set():
                        review_entered.set()
                        assert release_review.wait(3)
                    return dispatch(request)
                owner.dispatch=pause_review
                done=asyncio.Event(); polling=asyncio.create_task(poll(owner,done))
                try:
                    run=await sdk.skill.run('home_life',duration_s=5,activity_s=60,return_to_start=False)
                    await eventually(review_entered.is_set)
                    scene.visible=True
                    await eventually(lambda: bool((owner.brain.snapshot()['primary_goal']['life'].get('environment') or {}).get('people')))
                    scene.visible=False
                    await asyncio.sleep(.45)
                    release_review.set()
                    await eventually(lambda:any(e.kind=='LIFE_ACTIVITY_INTERRUPTED' and e.to_jsonable()['reason']=='PERSON_PRIORITY' for e in owner.brain.history()))
                    await asyncio.sleep(.25)
                    assert not backend.active
                    assert not any(a=='v3.command.navigate' for a,_ in backend.calls)
                    life=owner.brain.snapshot()['primary_goal']['life']
                    assert life.get('suspended_plan') and life.get('awaiting_priority_context')
                    await sdk.stop()
                    await eventually(lambda:not owner.skills.active)
                    assert not backend.active and not owner.object_observation.active
                finally:
                    release_review.set();done.set();await polling
    asyncio.run(scenario())


def test_hri_uses_native_observed_age_without_extending_teaching_or_accepting_prediction():
    from r2b4_orchestration.person_identity import qualified_track_reference
    from r2b4_orchestration.person_interaction import HRI_OBSERVATION_MAX_AGE_NS
    now=time.monotonic_ns()
    state=dict(schema='R2B4_PERSON_STATE_V1',running=True,error=None,observed_monotonic_ns=now,
        tracker_generation='tracker',vision_generation='camera',frame_id='R2B4_ODOM_LOCAL',
        odometry_epoch=dict(bridge_generation=1,source_session_id=2,source_pid=1123,odom_generation=1),
        tracks=[dict(track_id='person-0:tracker',x_m=3.,y_m=0.,confidence=.7,
            measurement_monotonic_ns=now-400_000_000,prediction_valid_until_ns=now+1_500_000_000,estimate_status='OBSERVED')])
    target=reference('person-0:tracker',state,now)
    assert qualified_track_reference(target,state,now=now) is None  # The teaching contract stays stricter.
    state['tracks'][0]['estimate_status']='PREDICTED'
    with pytest.raises(ValueError): reference('person-0:tracker',state,now)
    state['tracks'][0]['estimate_status']='OBSERVED'
    state['tracks'][0]['measurement_monotonic_ns']=now-HRI_OBSERVATION_MAX_AGE_NS
    with pytest.raises(ValueError): reference('person-0:tracker',state,now)


def test_prediction_retains_only_an_existing_approach_and_never_proves_arrival():
    from r2b4_orchestration.behavior_system import _PersonApproach,BehaviorLifecycle
    now=time.monotonic_ns(); clock=[now];actions=[]
    person=dict(schema='R2B4_PERSON_STATE_V1',running=True,error=None,observed_monotonic_ns=now,
        tracker_generation='tracker',vision_generation='camera',frame_id='R2B4_ODOM_LOCAL',
        odometry_epoch=dict(bridge_generation=1,source_session_id=2,source_pid=1123,odom_generation=1),
        robot_pose=dict(x_m=0.,y_m=0.,yaw_rad=0.,measurement_ns=now),
        tracks=[dict(track_id='person-0:tracker',x_m=3.,y_m=0.,confidence=.9,
            measurement_monotonic_ns=now,prediction_valid_until_ns=now+2_000_000_000,estimate_status='OBSERVED')])
    robot=SimpleNamespace(read=lambda name:person,execute=lambda a,**p:actions.append((a,p)) or {'command_id':'c'})
    approach=_PersonApproach(lambda:clock[0]);approach.start(robot,{'target_track_id':'person-0:tracker'})
    state=SimpleNamespace(mission_id='mission-c',lifecycle=BehaviorLifecycle.ACTIVE)
    status=dict(monotonic_ns=now,estimate={'localization_quality':{'generation':1},
        'local_pose':{'frame_id':'R2B4_ODOM_LOCAL','x_m':1.85,'y_m':0.,'yaw_rad':0.}},
        mission={'mission_id':'mission-c','mode':'NAVIGATE','lifecycle':'ACTIVE'},
        navigation={'mission_id':'mission-c','status':'COMPLETE'},safety_decision='ALLOW')
    clock[0]=now+600_000_000;person['observed_monotonic_ns']=clock[0]
    person['tracks'][0]['estimate_status']='PREDICTED';status['monotonic_ns']=clock[0]
    assert approach.step(robot,state,status).lifecycle is BehaviorLifecycle.ACTIVE
    with pytest.raises(ValueError): reference('person-0:tracker',person,clock[0])
    clock[0]=now+1_000_000_000;person['observed_monotonic_ns']=clock[0];status['monotonic_ns']=clock[0]
    assert approach.step(robot,state,status).reason=='PERSON_TARGET_LOST'
    assert len(actions)==1


def test_home_interest_does_not_change_hyperactive_policy():
    from robot_skills.home_life import home_person_interest
    now=time.monotonic_ns()
    life={'announce':True,'environment':{'state':'OBSERVING','observed_monotonic_ns':now,
        'people':[{'track_id':'person-0:tracker','measurement_time_ns':now,'expires_ns':now+200_000_000}]}}
    assert home_person_interest(life,now) is None


def test_home_review_leaves_short_person_prediction_to_existing_approach_owner(tmp_path):
    class GapScene(PersonScene):
        last_tracks=None
        def snapshot(self):
            state=super().snapshot()
            for track in state['tracks']:
                track['prediction_valid_until_ns']=track['measurement_monotonic_ns']+2_000_000_000
            dt=time.monotonic()-self.backend.nav_started
            if self.backend.active and self.backend.calls[-1][0]=='v3.command.navigate' and .2<dt<.85 and self.last_tracks:
                state['tracks']=[{**t,'estimate_status':'PREDICTED'} for t in self.last_tracks]
            else:self.last_tracks=state['tracks']
            return state
    async def scenario():
        with audio_stack(tmp_path,transcribe=lambda u:'Nem szeretnék beszélgetni.') as (audio,_,__):
            async with robot_service(tmp_path,backend_factory=HomeBackend) as (owner,backend,sdk):
                await setup_home(owner,backend);backend.nav_duration=1.
                for name in ('approach_person','ask_person_name','meet_person'):
                    owner.skill_library.create(name,(ROOT/'robot_skills'/(name+'.py')).read_text())
                scene=GapScene(backend);owner.object_observation.client_factory=lambda:scene
                done=asyncio.Event();polling=asyncio.create_task(poll(owner,done))
                try:
                    run=await sdk.skill.run('home_life',duration_s=5,activity_s=.15,return_to_start=False)
                    await eventually(lambda:not owner.skills.active,timeout=10)
                    result=await sdk.skill.status(run['run_id'])
                    assert result['state']=='SUCCEEDED',result
                    attempts=owner.world.read('skill:run:'+run['run_id'],'encounters').value['attempts']
                    assert any(a.get('status')=='DECLINED' for a in attempts),attempts
                    assert not backend.active
                finally:done.set();await polling
    asyncio.run(scenario())
