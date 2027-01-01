# Publikus robotrendszer, LCE és agent

[Dokumentációs térkép](README.md) · [SDK és skillek](ROBOT_SDK_AND_SKILLS.md) ·
[Perception/voice](PERCEPTION_AND_VOICE.md)

Az [egyetlen következő roadmap a HOME / `home_life`](HOME_KEPESSEGEK.md).
A [GOLDEN robotélet funkcionálisan elfogadott alap](AGENTIKUS_KEPESSEGEK.md),
M1–M3 eredményeivel és saját mérési korlátaival; a teljes korábbi K-verdict
NOT PROVEN marad. A meglévő LCE/Brain, taskgráf, lifecycle és memória ownereit
kell fejleszteni a konkrét otthoni feladatokhoz, párhuzamos executive vagy
planner nélkül. Az egy behavior/worker önmagában nem általános párhuzamos skill-gráf.
Az agent feladatot/skillt javasol,
a világmodell megfigyelést és tudást ad, a robotikai végrehajtás önálló marad.
A geometriai térképet továbbra is a SLAM Toolbox birtokolja.

## Összeállítás és végrehajtás

A [RobotInterface](../v3/robot_interface.py) a közös külső facade. A
[statikus adapter-composition](../v3/interface_adapters.py) V3 control, operator,
kamera és system adaptert kapcsol hozzá. A hostoldali
[PublicRobotRuntime](../r2b4_orchestration/robot_runtime.py) egészíti ki world,
spatial, behavior, Brain, skill, observer/media és software képességekkel.
Ez host-szolgáltatás, nem új V3 réteg.

```text
CLI / voice text → ConversationService → helyi task planner vagy AgentCore
                                    → javasolt action/plan/skill
                                    → BrainCore → BehaviorSystem / SkillRuntime
SDK / publikus execute ──────────────┘            → RobotInterface
                                                  → canonical V3 ingress
completed robotállapot → SemanticProjector → Public World / Spatial / outcome
```

A [BrainCore](../r2b4_orchestration/brain_core.py) a szemantikus célt,
feladatlépéseket/gráfot, végrehajtási bindingot és lifecycle-t tartja.
A [LifePolicy](../r2b4_orchestration/life_policy.py) ugyanennek a goalnak a
LIFE/HOME-szabályait alkalmazza: önellenőrzés, lehetőségek, tervrevízió,
owner-outcome és a munkaablak lezárása. Saját goal registryje vagy cursora nincs.
A Brain szűk `policy_transaction/policy_goal/begin_policy_goal/update_policy_goal`
API-ja a még aktuális goalon enged átmenetet; terminális állapotból nem éleszt futást.
A Public Host az invokáció admissionjét, lineage-ét, revokációját és saját
igényeinek cleanupját kezeli. Nem épít HOME-memóriát és nem olvas Brain-privát állapotot.
A konkrét lépést továbbra is az SDK-worker hívja a skillhierarchiában.
A helyi beszámoló a [report_home_run](../robot_skills/report_home_run.py) eljárás;
a relokalizációt a meglévő [localization recovery owner](../r2b4_orchestration/localization_recovery.py)
kezeli a host szándékvisszavonási határán, régi feladat újraindítása nélkül.
A [BehaviorSystem](../r2b4_orchestration/behavior_system.py) a tartós behavior
állapotát és megszakítását kezeli. A [TaskGraph](../r2b4_orchestration/task_graph.py)
action, world_wait, branch és report node-okat, explicit bounded retryt ír le;
nem második navigation state machine.

A véges behavior végrehajtási határidejét az indításhoz adott admission/watchdog
keret nem hosszabbíthatja meg. A kért idő végén canonical STOP következik;
ha a friss végállapot HOLD miatt nem igazol végrehajtást, az eredmény
`REQUESTED_EXECUTION_UNPROVEN`, nem újabb mozgásengedélyre várás.

A [LocalTaskPlanner](../r2b4_orchestration/local_task_planner.py) és a
[ConversationService](../r2b4_voice/conversation_service.py) helyben kezelhető
kéréseket és szükség szerinti specialistát használ. Az LLM nincs a 50 Hz-es
tickben, és futó behavior/skill nem igényel folyamatos modellhívást.
A [run_agent_prompt](../r2b4_orchestration/agent_runner.py) szöveges belépés a
conversation eredményét a [Brain HRI](../r2b4_orchestration/brain_hri.py) útján
adoptálja; a véges actiontervek lezárását megvárhatja. A hosszú feladat
elfogadása és fizikai befejezése eltérő eredmény.

Forrásváltozáskor a `serve` életciklusa automatikusan cseréli az inaktív hostot.
A [LoadedSources](../r2b4_orchestration/host_lifecycle.py) a betöltött baseline-t őrzi;
a fájlolvasás külön megfigyelőn vagy normál kérési sloton fut, nem a socket
fogadó szálán vagy a prioritásos STOP útján. Sűrű állapotolvasás sem éhezteti ki
a cserét: az admission lezárása után drain és új inaktivitás-ellenőrzés következik.
aktív/pending goal, worker/finalizing, behavior, recovery, publikus demand vagy
nem igazoltan leállt natív kimenet mellett a csere vár. A normál admission
befagyasztása után újra ellenőriz, tartós World/Brain/Spatial checkpointot készít,
majd a közös operator-tranzakcióban még egyszer ellenőrzi az inaktivitást és lezár.
A checkpoint alatt a prioritásos STOP továbbra is kérhető. Sikertelen mentésnél
nincs interpretercsere. Az új owner külön processzazonosságot kap: a régi PID/starttime megszűnése
az aszinkron demand-release meglévő ownerhalál-fallbackját is érvényesíti.
A friss interpreter a tartós tudást visszatölti, régi feladatot vagy motorjogot
nem folytat. A `LIFE_OWNER_SOURCE_CHANGED` védelem él,
az aktív, módosult ownert nem lehet vele új munkára használni.
A `host.state` instance-idt, PID-et, indulási időt, restartállapotot és okot ad.
A szinkron kliens és SDK csak a dispatch **előtti** `PUBLIC_HOST_RESTARTING`
receiptet ismétli; elveszett választ és alkalmazáshibát nem játszik újra.

## Állapot és képességfelfedezés

```bash
./r commands --json
./r caps --json
./r skill
./r help read
./r help execute
```

A `commands` source-katalógus; a `caps` az adott host által publikált
supported/available/ready állapot. A paraméterek és resource-nevek innen,
illetve az owning adapterből olvasandók. A fő műveletek
`RobotInterface.capabilities/read/execute/query/spatial_query/stop`;
a publikus host socket-protokollját a
[robot_runtime](../r2b4_orchestration/robot_runtime.py) definiálja.
A [SDK](ROBOT_SDK_AND_SKILLS.md) ezt használja aszinkron kliensként.

Kézi parancs és új feladat preemptálhatja a korábbi szándékot. STOP a Brain,
behavior és skill visszavonását, valamint a canonical fizikai STOP-ot kezeli.
A worker megszüntetése és a motor megállítása külön teendő;
az előbbi nem helyettesíti az utóbbit.

## World, spatial és személyek

| Komponens | Mit tart / mitől lesz aktuális? | Source |
| --- | --- | --- |
| PublicWorldModel | Bounded szemantikus fact és epizód; confidence, measurement time, clock epoch, freshness és validity scope | [world_model](../r2b4_orchestration/world_model.py) |
| SemanticProjector | Completed robot/world/interface evidence szemantikus projekciója | [semantic_projector](../r2b4_orchestration/semantic_projector.py) |
| SpatialService | Helyek, entitások, explicit kapcsolatok és bejárási memória; tartós SLAM map-id és friss lokalizáció ellenőrzése | [spatial_service](../r2b4_orchestration/spatial_service.py) |
| PersonIdentity | Ember által tanított tartós név és külön lejáró aktuális track-binding | [person_identity](../r2b4_orchestration/person_identity.py) |
| OutcomeLearner | Forráshoz kötött feladat-/navigation-outcome tapasztalat | [outcome_learning](../r2b4_orchestration/outcome_learning.py) |
| Személy-/stratégiai behaviorök | Qualified cél, keresés/follow/megközelítés és bounded feladatlépések | [person_skills](../r2b4_orchestration/person_skills.py), [search_person](../r2b4_orchestration/search_person.py), [strategic_explore](../r2b4_orchestration/strategic_explore.py) |

A tartós állapot a `runtime/public_world/state.json` fájlba kerül. A World
[szemantikus eseményarchívuma](../r2b4_orchestration/world_memory.py) ugyanitt
`memory.sqlite3`: indexelt, dátumozott, többnapos megfigyelés/találkozás/eredmény,
nyers szenzoradat nélkül. A `world.save` mindkét tároló írását igazolja;
háttérírási hiányt a `memory_status` jelez. `world.query(kind="memories")`
lapozható, történeti nézetet ad, UTC-dátumszűréssel; a régi, dátum nélküli
evidence nem kap utólag kitalált időpontot. Restore nem
változtat történeti koordinátát aktuális céllá; aktív Brain visszaállításakor a
runtime STOP-ot kér. A `require_current` query és scope-ellenőrzés különbözteti
meg a jelenlegi tényt a stale/conflicting/unknown tudástól. A tartós név nem
arcfelismerés; a beszélő nem rendelhető automatikusan egy detekcióhoz.
A `spatial.teach_place(entity_id, name, request_id)` a robot aktuális helyét nevezi
el teljes `x/y/yaw` pózzal egy visszatöltött, lokalizált SLAM-térképen. Nem kér ATLAS-viewpointot vagy
kézzel megadott koordinátát. A hely `map_id` és a mentett posegraph `map_revision`
scope-ot kap. Restore után csak azonos verziójú térkép friss lokalizációja mellett
lesz aktuális a SpatialService-ben; a forrás ideje és clock epochja megmarad.
A Brain/strategic_explore és a [go_to_place](../robot_skills/go_to_place.md)
`navigate_place` behaviore innen oldja fel a célhelyet, majd canonical NAVIGATE-ot kér.
A behavior az aktuális runtime-hoz kötött lokalizációt használja, és a helyadat
érvénytelenné válásakor leáll. `spatial.context` a lezárt kontextus eredeti
státuszidejét és runtime-/map-azonosságát adja. Teljes Nav2 mellett az L3-becslés
és a SLAM-owner elég ehhez; Python L4-geometria nem szükséges.
A megváltozott gráfhoz a hely új tanítása szükséges. A személy-/objektumpozíciók
`ValidityScope.map_id`-vel kapcsolhatók ugyanahhoz a térképhez, de megtartják
mérési élettartamukat; a személyazonosság és az utolsó pozíció külön tudás.
Az L4 lokális operational world és ez a hostoldali tudásmodell más szerepet tölt be.

Az `ObjectMemory` a meglévő all-class kamera–LiDAR tracker ismételt, stabil
megfigyeléseiből `object_landmark` utolsó ismert helyet képez ugyanebben a tárolóban.
Az élő `object_position` eredeti mérési TTL-je megmarad. A landmark map-idhoz és
gráfverzióhoz kötött tudás, friss lokalizációval újra használható. Észlelt mozgás
`MOVING` állapotra vált; új stabil pozíció ismételt mérésből keletkezik. Közeli,
azonos osztályú trackek társítása kétértelműség esetén jelölt-ID-s
`AMBIGUOUS`/`UNRESOLVED` megfigyelés marad. A tartós ID és a látogatási
megjegyzés trackváltáson és rebooton át megmarad; új képi forrás csak új
stabilitási bizonyítékkal társítható. A HOME/LVL2 látogatás érvényes mentett
landmarkot friss detekció nélkül is kereshet, de a sikerhez új, ugyanahhoz az
ID-hoz társított megfigyelés kell. Globális fizikai
újraazonosítást nem állít. A `navigate_object` a `navigate_place` közös mission-
lifecycle-ját használja. A tárgy előtti célt a meglévő Nav2 tervezi és igazolja;
közben érkező mozgás-észlelés érvényteleníti a kiválasztott landmarkot.

A térbeli kontextus a L3 által már elfogadott SLAM/odometria-epochot kapcsolja a
felügyelt térképhez. Az odometria producer PID-je és a Motion Core PID-je külön
owner: ezeket nem hasonlítja össze. A státuszidő, map-id, gráfverzió és ténylegesen
elfogadott fix feltételei megmaradnak.

Automatikus betöltéskor véges natív AMCL-keresés csak kezdőhintet ad; a SLAM
friss utómérései engedik újraminősíteni a tartós memóriát. `localization.state`
a keresés és a kézi áthelyezés utáni recovery állapotát adja. Geometriai
inkonzisztenciánál a host visszavonja a feladatot és STOP után új sessionben keres;
régi mozgást nem folytat. A lokálisan követhető áthelyezéshez nincs szükség új
sessionre. Lásd a [SLAM-adatutat](SLAM_TOOLBOX_INTEGRACIO.md).

## Agent és fejlesztői toolok

A [build_default_agent_tools](../r2b4_orchestration/agent_tools.py) állítja össze
az AgentCore felületét. A `robot.call` fizikai actiont, `skill.run`-t és mentett
skill capabilityt Brain-javaslattá alakít; a software-képességeket a meglévő
ownernek delegálja. Ez különbözik az SDK általános `call` metódusától.

| Toolcsalád | Owning source / szerep |
| --- | --- |
| robot.capabilities, robot.read, robot.call, world.query, vision.observe | [agent_tools](../r2b4_orchestration/agent_tools.py): felfedezés, bounded állapot, javaslat és friss kép |
| source.*, docs.*, config.read | [agent_source_tools](../r2b4_orchestration/agent_source_tools.py): korlátozott keresés/olvasás; titkos és runtime fájlok kizárása |
| config.policy, config.patch | [agent_config_tools](../r2b4_orchestration/agent_config_tools.py): kijelölt meglévő paraméterek, validált patch és revision |
| mcap.*, diag.*, replay.run, evidence.feedback | [agent_evidence_tools](../r2b4_orchestration/agent_evidence_tools.py): meglévő offline tulajdonosok és boundolt feedback |
| skill.create/update/test | [skill_library](../r2b4_orchestration/skill_library.py), [software_interface](../r2b4_orchestration/software_interface.py) |
| learning.* | [learning_tools](../r2b4_orchestration/learning_tools.py): mért motormentes próba/összevetés és külön live terv/feedback |
| er2.delegate | Explicit ER2-kéréshez kötött reasoning specialista, fizikai toolok nélkül; [ER2](ER2_NAVIGATION.md) |

A [SoftwareInterfaceAdapter](../r2b4_orchestration/software_interface.py) ugyanazokat
a source/evidence/config/learning ownereket publikálja. A teljes argumentumsémát
nem másoljuk második kézi listába. Prompt-összeállítás:
[prompting](../r2b4_voice/prompting.py), [runtime system prompt](../conf/r2b4_agent_system.md).
Utóbbi viselkedési input; nem általános dokumentációs oldal.

A source-felület Python/shell mellett C/C++/header, ROS YAML/XML és CMake forrást
is olvas. A `source.search` / `docs.search` opcionális `path` argumentuma
repón belüli fájlra vagy könyvtárra szűkít. Kizárt/rejtett/ideiglenes és symlink
könyvtárakat nem jár be; a `.github` workflow-k szűk kivételként olvashatók.
A `docs.search` történeti elemzést csak `include_history=true` mellett keres;
az explicit történeti `docs.read` továbbra is elérhető, `HISTORICAL` jelöléssel.
A sorolvasás legfeljebb 240 sor / 16 000 karakter. A `next_line/next_column`
folytatás `start_line/start_column` argumentummal kérhető; az oszlop 1-től indul.
Ez az onboard agent felülete; a fejlesztő shell-hozzáférése külön eszköz.

## Bizonyítási határ

A kérés, javaslat, admission, Python-return, szoftveres completion és független
fizikai célfeltétel külön tény. Egy world-fact vagy múltbeli siker nem új
motor-authority. Tesztbelépők: [Brain](../tests/packs/feature/test_brain_core.py),
[task graph](../tests/packs/feature/test_brain_task_graph.py),
[public runtime](../tests/packs/feature/test_public_robot_runtime.py),
[world retention](../tests/packs/feature/test_public_world_retention.py).
Tanulási próbák és korábbi eredmények: [skillfejlesztés](SKILL_DEVELOPMENT.md),
[történeti mutató](history/README.md).
