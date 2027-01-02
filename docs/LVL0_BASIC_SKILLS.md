# Elemi és robotikai skillek — képességleltár

[SDK](ROBOT_SDK_AND_SKILLS.md) · [Skillkönyvtár](../robot_skills/README.md) ·
[Forráskatalógus](../robot_skills/basic.json)

A meglévő műveletek neve és implementációja megmaradt. A 2026-12-31-i
[HOME-hierarchia](HOME_KEPESSEGEK.md#lvl0lvl3-skillhierarchia-és-felelősségi-szerződés)
23 LVL0 műveletet, 16 LVL1 eljárást, a három LVL2 feladatot (`visit_object`, `patrol_greet`, `meet_person`) és a két
LVL3 életvezetési skillt publikálja. A `basic.json` a védett repository-katalógus
neve; nem jelenti azt, hogy minden bejegyzése LVL0. A táblázat a kapcsolódó
LVL0/LVL1 belépőket együtt mutatja; a pontos szintet és `uses` kapcsolatokat
az SDK `describe/list(level=...)` adja. A katalógus nem fizikai elfogadás.

## Képességleltár és production bekötés

| Aktív képesség | SDK-skill belépők | Forrás / működési és bizonyítási határ |
| --- | --- | --- |
| Állapot, readiness, diagnosztika | `get_capabilities`, `read_state`, `report`, `wait` | [RobotInterface composition](../v3/interface_adapters.py), [public host](../r2b4_orchestration/robot_runtime.py). A readiness az eredeti owneré; a katalógus `availability` mezője a skillforrás olvashatóságát jelzi. |
| Szenzor és odometria | `measure_sensors` | [MeasurementInterfaceAdapter](../r2b4_orchestration/measurements.py) → native peripheral producer; külön demand, eredeti idő/sequence/validity. Nem indít Motion Core-t. |
| Ember- és tárgyészlelés | `observe_person`, `observe_objects`, `validate_person_target`, `monitor_region` | [ObjectObservationAdapter](../r2b4_orchestration/object_observation.py), [SkillObservationAdapter](../r2b4_orchestration/skill_observation.py), [object localization](../r2b4_perception/object_localization.py). Közös kamera–LiDAR tracker és native odometria. Anonim track nem név szerinti felismerés; kép-regionhez `monitor_region` használható. |
| Fotó, videó, eseményklip | `take_photo`, `record_video`, `monitor_region` | [CameraInterfaceAdapter](../r2b4_perception/camera.py), [camera_media](../r2b4_perception/camera_media.py), [SDK](../r2b4_orchestration/robot_sdk.py). Kalibrált vision-owner; a képek/kódolás az SDK-fogyasztóban maradnak. A fájlmentés nem detektor-minőségi bizonyíték. |
| Beszéd, egy válasz, kérdés–válasz | `speak`, `listen`, `ask` | [HriAudioAdapter](../r2b4_orchestration/hri_audio.py) → közös voice service. Konfigurált TTS/lejátszó és Groq STT; `./r voice on` szükséges. A transzkript nem hajtódik végre; `PLAYED` lejátszási receipt. |
| Világmodell és tartós tudás | `query_world`, `query_spatial`, `observe_world`, `save_memory` | [PublicWorldModel](../r2b4_orchestration/world_model.py), [SpatialService](../r2b4_orchestration/spatial_service.py), public host tartós tárolója. Confidence, TTL, scope és truncation megmarad. A caller által közölt szemantikus tény nem friss szenzormérés. |
| Hely-, személy- és tárgymemória | `teach_place`, `teach_person`, `remember_objects` | Meglévő helytanítás, [PersonIdentity](../r2b4_orchestration/person_identity.py), [SemanticProjector](../r2b4_orchestration/semantic_projector.py). Hely/tárgy: lokalizált mentett gráf kell. Személytanítás explicit emberi név és friss track kötése, nem tartós biometrikus felismerés. |
| Geometriai térkép | `manage_map` | SDK `maps` → [SLAM Toolbox meglévő save/select/new/status](../tools/slam_toolbox.py). `save` mapping módban; `select`/`new` csak álló SLAM-ownernél, következő indulásra. A hint és a kiválasztás nem lokalizáció. |
| Véges elmozdulás és fordulás | `move_relative`, `turn_by`, `navigate_to` | [MotionInterfaceAdapter](../v3/adapters/motion_interface.py) → [FiniteNavigationExecutor](../v3/finite_navigation.py) → canonical CommandGateway. Befejezés és STOP megvárása; méter/radián, `turn_by` fokban, pozitív balra. Nincs közvetlen wheel/GPIO-skill. |
| Bejárás, követés, irányba állás, keresés | `room_cruise`, `follow_person`, `face_person`, `search_person`, `cancel_motion` | [BehaviorSystem](../r2b4_orchestration/behavior_system.py), [search programs](../r2b4_orchestration/search_person.py). Véges ownolt fázisok. A facing időablak nem szögtolerancia-igazolás; a név szerinti keresés explicit identity-evidence-et igényel. |
| Mentett cél / tárgy megközelítése | `go_to_place`, `approach_object` | [spatial_navigation](../r2b4_orchestration/spatial_navigation.py) → host `navigate_place`/`navigate_object` → Nav2. Friss lokalizáció, azonos map/runtime és egyértelmű álló cél szükséges; tartós emlék önmagában nem mozgásjog. |
| Tárgy bounded újrakeresése | LVL1 `inspect_object`; LVL2 `visit_object` | Megérkezés utáni friss megfigyelés, 3 s célfenntartás, legfeljebb két kis `turn_by` nézőpont, közös 30 s keretben. A Task csak ténylegesen befejezett fordulás utáni új kép/range és canonical landmark-társítás alapján fogad el sikert. Nem-találat: `UNCONFIRMED`; a fizikai működés még NOT PROVEN. |
| Emberi találkozás | LVL1 `approach_person`, `ask_person_name`; LVL2 `meet_person` | [HRI-protokoll](HRI_PROTOCOL.md): friss track, kb. 1 m, irány és igazolt STOP, szigorú fél-duplex, bizonytalan név külön eredmény, tartós PersonIdentity-esemény. Közös Brain TaskGraph, a HOME-ban személyelsőbbség. |
| Meglévő software- és service-funkciók | `call_service`, `read_state` | Publikált source/docs/config, MCAP/DIAG/replay/learning eszközök; mapping/navigation/following lifecycle, kézi kameraigény és capture. Az eredeti owner korlátai érvényesek; aktív ROS-fogyasztó igénye megmarad. A capture kézi session-beállítása közös, nem privát recorder. |

Az aktív [hardverkonfig](../conf/hardver.json) Picamera2/IMX708 kamerát,
LiteRT EfficientDet Lite1 detektort és Pico hajtást választ; a
[vezérlési konfig](../conf/vezerles.json) SLAM Toolbox globális backenddel,
Nav2/Followinggal és a meglévő RC/FP profillal működik. A basic réteg ezek
hangolását és biztonsági kapuit használja. Az operátori kézi wheel/teleop,
shutdown/panic és Brain plan-adopt továbbra is az eredeti vezérlési felület
felelőssége; az agent a megfelelő véges skillt választja.

Az RC/FP felhasználó által elfogadott alapállapot; az M1 `patrol_greet`, M2/M3
fizikai elfogadásának és részleges eseteinek határa a
[roadmapben](AGENTIKUS_KEPESSEGEK.md) található. Az új LVL0-belépők szoftveres
ellenőrzése nem új fizikai elfogadás vagy általános perception-pontossági mérés.

## Lekérdezés, hívás, másolás

```python
basics = await robot.skill.list(level=0)
motion = await robot.skill.list(category="motion", level=0)
descriptor = await robot.skill.describe("go_to_place")
source = await robot.skill.source("go_to_place")
await robot.skill.copy("go_to_place", "my_navigation")
```

A descriptor AST-ből adja a `run` paramétereit, típusait, kötelezőségét,
szöveges `default` és JSON-ként értelmezhető `default_value` alapértékeit.
`level=0..3`, `origin="basic"` (LVL0) vagy `"repository"`, `read_only=true`,
`uses`, `category`, `requires_motion`,
`capabilities` és `result_description` segíti a választást. A `requires_motion`
hatásleírás, nem engedély. A részletes értelmezés a source/docstringben van.

A repositoryban karbantartott `robot_skills/basic.json` jelöli ki a védett
neveket. Runtime `skill.create`, `skill.update` és a copy célpontja sem írhatja
felül ezeket, hiányzó source esetén sem. Nincs runtime törlő API.
Olvasás és másolás szabad; a másolat `origin="user"`, szerkeszthető, és nem
örökli a védett státuszt. Fejlesztői repository-módosítás továbbra is lehetséges;
ez a trusted Python-rendszer nem filesystem security sandbox. A katalógus
fejlesztői módosítását új host/library példány tölti be.

```bash
./r execute skill.describe --parameters '{"name":"turn_by"}' --json
./r execute skill.copy --parameters '{"name":"speak","new_name":"my_speech"}' --json
./r skill query_spatial --parameters '{"kind":"entities"}' --json
```

`robot.skill.run(name, **parameters)` önálló felügyelt workert indít, `run_id`-t
ad; `result/status` segítségével várható meg. Részskillhez `invoke` kell, amely
az eredeti SDK-t és invokációt örökli. `sequence` 1–64 lépést futtat sorban;
kivétel, cancel, illetve `FAILED`/`CANCELLED`/`TIMEOUT` eredmény után nem indul
a következő. `PARTIAL`/hiányos észlelés értelmezése a hívó feladata.

```python
async def run(robot, destination, home, text="Szia!"):
    await robot.skill.invoke("go_to_place", entity_id=destination)
    people = await robot.skill.invoke("observe_person")
    if people.get("tracks"):
        await robot.skill.invoke("speak", text=text)
    return await robot.skill.invoke("go_to_place", entity_id=home)

# Független paramétereknél egyszerű sorozat is elég:
# await robot.skill.sequence([
#     {"name": "speak", "parameters": {"text": "Figyelek."}},
#     {"name": "listen", "parameters": {"timeout_s": 5}}])
```

Ez mozgásos minta, nem automatikusan végrehajtandó parancs. A feladat szerinti
kifejezett fizikai mozgásengedély és a meglévő canonical safety út szükséges.
Egy host-behavior fázis megszakításához `cancel_motion` használható; globális STOP az
egész invokációt revokálja. A blokkoló véges primitív task-cancelje vagy
transzportvesztése teljes invokációs STOP-ot kér: a várakozó socket lezárása
önmagában nem törölne már befogadott mozgást. A megfigyelő skillek saját demandet engednek el.

A worker eredménykorlátja 32 KiB. `get_capabilities` lapozható (`offset`,
`limit`, `next_offset`), rövidített leírásokkal. Nagy állapotból `read_state`
`path=["kulcs", 0, "mező"]` paraméterével részlet választható; memóriánál
szűrt query, médiánál fájl/asset hivatkozás használható. Raw frame, teljes
MCAP-dump és nagy képpayload nem skill-eredmény.
