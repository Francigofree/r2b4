# R2B4 GOLDEN roadmap — archivált követelmények

**Történeti terv: 2026-12-27. Funkcionálisan lezárva: 2026-12-28.**

Az alábbi célok, teendők és session-utasítások korabeli állapotot őriznek.
A [lezárási döntés](../AGENTIKUS_KEPESSEGEK.md) az aktuális státusz; az egyetlen
következő fejlesztési irány a [HOME roadmap](../HOME_KEPESSEGEK.md).
A megmaradt követelmények nem automatikusan végrehajtandó feladatok.
Néhány korábban hivatkozott capture helyben már nem elérhető; az ilyen történeti
hivatkozás nem újraellenőrzött bizonyíték. A lezárás új forrását a lezárási lap azonosítja.
[AGENTS](../../AGENTS.md) · [Robotalkotmány](../../ROBOT_ALKOTMANY.md) ·
[Dokumentumtérkép](../README.md) · [Eszközök](../TOOLS.md)

## Cél, státusz és scope

A végcél működő, önálló, sokrétű, változatos, precíz, életszerű, harmonikus,
analóg jellegű és megismételhető viselkedésű robot. A teljes utolsó funkcionális
fejlesztési szakaszt egyetlen **LVL3 HYPERACTIVE LIFE** főskill követelményei
vezetik. A hiperaktivitás tevékenységsűrűséget, kíváncsiságot, kezdeményezést és
kommunikációt jelent, harmonikus mozgással. A cél jó robotikai minőségű hobbi
K+F rendszer, kis fenntartási és RPi5-költséggel.

**2026-12-27: az igazolt S1–S3 alapfunkciók fejlesztési lezárása megtörtént;
az S4 bounded activity-recovery és környezetfüggő TaskGraph-szelete implementálva.**
A [legutóbbi eredeti MCAP értékelése](../analysis/20261227_life_evidence_s4.md)
igazolja a helyi választás/eredmény láncot, a navigáció melletti megfigyelést,
a beszédkérések lejátszását és öt memóriaalapú helyre visszatérést, köztük egy
ugyanazon futásban megtanult helyet. Ezeket nem implementáljuk és auditáljuk újra.
A 223,966 s capture-ben az autonóm ablak 194,450 s; eseményvesztés is van.
A teljes S1–S3 elfogadás, K12 és az automatikus boot továbbra sincs bizonyítva.
Az S4 ugyanazon Brain-goalon környezetből képzett többlépéses célt, tervmódosítást
és prioritásos megszakítás/folytatást hajt végre; motormentes SDK/worker-bizonyítása
alább található. **Következő funkcionális pont: az S4 képesség-/erőforráskorlátokból
előre jelzett degradációja és integrált ellenőrzése, majd az S5 motormentes boot- és
mérési út.** A többlépéses viselkedés fizikai K09-bizonyítása még hiányzik.
A hiányzó személy-/tárgyingerek, restart és fizikai metrikák célzott K-bizonyítások;
nem indokai az igazolt helymemória-integráció újbóli fejlesztésének.
A GOLDEN egészének és valamennyi K01–K15 kritériumának jelenlegi minősítése
**NOT PROVEN**. A következő fejlesztő session feladata az alábbi szeletek
**implementálása és ellenőrzése**, nem újabb általános audit vagy terv készítése.
Az első szoftveres szelet lezárása nem a robotfejlesztés lezárása.

Ez a lap helyben váltja fel a korábbi M1→M5 roadmapet; nincs második aktív terv.
M4/M5 és ARL0/1/2 az egyesített munka képességcímkéi. A korábbi decentralizációs,
mozgásoptimalizálási és infrastruktúra-programok eredményei megmaradnak;
csak valamely K-kritériumhoz szükséges részük nyitható újra. Minden fejlesztési
szelet nevezze meg az érintett K-azonosítókat; ezekhez nem kapcsolódó munka kimarad.

## Megőrzendő alapállapot és bizonyítási korlát

| Alap | Meglévő eredmény | Bizonyítási határ / eredeti belépő |
| --- | --- | --- |
| RC/FP | Felhasználó által elfogadott funkcionális alapállapot, megőrzendő GOLDEN mozgásreferenciákkal. | [RC-összevetés és referencia-MCAP](../analysis/20261215_rc_quality.md), [FP/fúzió](../analysis/20261220_semantic_follow_fusion.md). Eltérő környezetű futások nem kontrollált A/B; a replay nem fizikai minőségmérés. |
| M1, 2026-12-21 | `patrol_greet`: RC → kötött embermegközelítés → hallható üdvözlés → új RC-fázis. Elfogadott 30 s / 5 s fizikai demonstráció. | [M1-mérés](../analysis/20261221_m1_patrol_greet.md). Egy találkozás; a 240 s / 30 s alapérték nem kapott külön fizikai elfogadást. Fázisváltási állások maradtak. |
| M2/M3, 2026-12-23 | Mentett teljes helypóz, újraindítás utáni lokalizáció/visszatérés, tartós szék/kanapé és tárgymegközelítés; felhasználói fizikai elfogadás. | [Közös lezárás, run-idk és MCAP/checkpoint-hash-ek](../analysis/20261223_m2_m3_lezaras.md). Mozgatott tárgy élő próbája részleges; 78/78 tárgymemória-replay csak a perzisztált szemantikus határt igazolja. |

Az elfogadás nem általános pontosság-, recall-, hosszú autonómia- vagy GOLDEN
PASS. Hiányzó eredeti artifact esetén a jelentés megmarad történeti információnak;
új mérési állításhoz elérhető, azonosított evidence kell. Megfelelő algoritmust
nem fejlesztünk újra; a meglévő RC/FP és M1–M3 aktív útján építkezünk.

## Egységes képességgerinc

| Azonosító | HYPERACTIVE LIFE által igényelt eredmény | K-kapcsolat |
| --- | --- | --- |
| A1 — ARL0 | Folyamatos robotélet, önálló tevékenységválasztás és átmenetek; értelmes aktivitás, megfigyelés és várakozás. | K01, K02, K10, K12 |
| A2 — ARL1 | Kezdeményezés, kíváncsiság, felfedezés, környezet- és memóriafüggő döntések, folyamatos tudásaktualizálás, proaktív emberközpontúság. | K02, K04–K08, K10 |
| A3 — M4 | Dinamikus többlépéses feladat/skill-gráf, meglévő képességek kombinálása, prioritás, párhuzamosítás, megszakítás, folytatás, újratervezés és tényleges eredményellenőrzés. | K06, K09, K10, K11 |
| A4 — M5 | Proaktív/reaktív, kontextusfüggő helyi kommunikáció; állapot, szándék, észlelés, tanulás, eredmény és probléma; emberészlelés, megközelítés, követés és interakció. | K01, K05, K06, K10, K12 |
| A5 — ARL2 | Saját állapot, képesség, korlát és eredmény értékelése; hibafelismerés/előrejelzés/helyreállítás; tapasztalat- és eseménymemória; automatikus diagnosztikai és viselkedési összegzés. | K05, K08, K09, K11–K13 |
| A6 — önfenntartó autonómia | Automatikus indulás, összehangolt lifecycle, fizikai önérzékelés, erőforrás-gazdálkodás, stabil folyamatos működés és konfliktusmentes együttműködés. | K01, K03, K10–K13, K15 |

A HYPERACTIVE LIFE alapértelmezett, folyamatos helyi viselkedés lesz; a 300 s
csak a GOLDEN mérési ablak, nem a normál robotélet időkorlátja. RPi5-bekapcsolás
után önellenőrzés, hangos állapotjelentés és autonóm indulás kell. A környezet,
memória, belső állapot, motiváció és elérhető lehetőség alakítsa a választást.
PASSIVE, ACTIVE és paraméterezhető CUSTOM később illeszthető legyen ugyanahhoz
a viselkedési konfigurációhoz; ezek most nem implementálandók.

## Source-first kiindulópont és GOLDEN Capability Coverage Matrix

A táblázat a 2026-12-26-án olvasott aktív forrás/config alapján készült
**kezdőmátrix**, nem teljes rendszerelfogadás. A „meglévő” bekötést jelent,
nem új futási bizonyítékot. Minden sor GOLDEN használati verdictje jelenleg
**NOT PROVEN**. A végrehajtó itt bővítse konkrét képességenként a mátrixot:
owner/symbol → hívó/production bekötés → aktív config → K-kapcsolat → run-id,
MCAP/hash/időablak vagy teszt/sim/replay artifact → eredmény/hiány/verdict.
A releváns katalóguselemek mind kapjanak sort vagy indokolt kizárást; a
családszintű kezdőmátrix önmagában nem K14 PASS.

| Képesség / owner és aktív source-lánc | Meglévő működés, GOLDEN-hiány és következő bizonyítás | K |
| --- | --- | --- |
| Skill-katalógus: [basic.json](../../robot_skills/basic.json) → [SkillLibrary](../../r2b4_orchestration/skill_library.py) → host; [skillkönyvtár](../../robot_skills/README.md) | A 33 védett LVL0 megmaradt; a katalógus 0–3 szintet fogad. A `hyperactive_life` védett LVL3, `origin=repository`; a nem besorolt user-skillek változatlanok. Célzott SDK/discovery teszt: S1-státusz. A többi releváns képesség teljes használati bizonyítása még hiányzik. | K02, K09, K14 |
| [AsyncRobotSDK/SkillClient](../../r2b4_orchestration/robot_sdk.py) → [PublicRobotRuntime](../../r2b4_orchestration/robot_runtime.py) → [RobotInterface](../../v3/robot_interface.py), [adapter-composition](../../v3/interface_adapters.py) | `invoke` azonos SDK/invokáció; `sequence` soros, a level-szűrés 0–3. A public host komponálja a providert; az SDK nem motor-owner. Az S1 activity csak aktív, azonosított főskillinvokációból kérhető; STOP után késői kérés elutasítva. | K09–K11, K14 |
| [LCE/BrainCore](../../r2b4_orchestration/brain_core.py) → [helyi life policy](../../r2b4_orchestration/life_policy.py), [TaskGraph](../../r2b4_orchestration/task_graph.py), [LocalTaskPlanner.life_plan](../../r2b4_orchestration/local_task_planner.py) → host | Az élet, gráf és cursor ugyanazon skill-goalon él. Minősített célból megközelítés/visszatérés/felfedezés és képességfüggő új megfigyelés tervezhető. Környezetváltozás módosítja a következő lépést; friss személy prioritásosan megszakíthat, canonical cancel/STOP után egy terv felfüggeszthető, új kontextussal folytatható. A worker activity-azonosítója a késői kéréseket is revokálja. Bounded recovery és OutcomeLearner ugyanazon ownereken; motormentes evidence az S4-státuszban. Fizikai K09 még hiányzik. | K01, K02, K08–K11 |
| [SkillRuntime/worker](../../r2b4_orchestration/skill_runtime.py), [worker](../../r2b4_orchestration/skill_worker.py), [BehaviorSystem](../../r2b4_orchestration/behavior_system.py), [subsystems](../../r2b4_orchestration/subsystems.py) → host | Egy aktív workerinvokáció és egy aktív host-behavior; új start explicit preemptet kíván. Az S2 saját háttérbeli object-sessionnel és a közös memória-ownerrel figyelhet navigáció közben. A saját release más megfigyelő igényét megőrzi; célzott SDK/STOP/memória teszt és natív próba az S2-státuszban. Beszéd/követés párhuzama és fázisátmeneti minőség még nyitott. | K03, K05, K09–K12 |
| [MotionInterfaceAdapter](../../v3/adapters/motion_interface.py) → [canonical resident gateway](../../v3/adapters/resident_command.py) → [composition](../../v3/composition/native_control.py) → [MotionCore](../../r2b4_motion/core.py)/[FinalSafetyGate](../../r2b4_motion/safety.py) → [Pico](../../v3/adapters/pico_drive.py) | Full-Nav2 ágon Motion Core, egy final pozitív hostengedély és helyi Pico FF/PI/PWM/lease. [vezerles](../../conf/vezerles.json), [hardver](../../conf/hardver.json), [fizika](../../conf/fizika.json), [speed map](../../conf/speed_map.json). RC/FP minőségmegőrzés, natív dinamika és hibaesetek külön bizonyítandók. | K03, K06, K11, K14 |
| [Periféria-owner](../../r2b4_hardware/peripheral_owner.py) → [robot_localization bridge](../../r2b4_hardware/robot_localization.py) → L3/Core/SLAM; [BNO055 device](../../r2b4_hardware/bno055_device.py), [adapter](../../r2b4_hardware/bno055_imu.py) | Kerék/IMU/LiDAR mérés eredeti idővel; aktív lokális EKF a [ROS YAML](../../conf/robot_localization.yaml) szerint kerék-vx/vy és gyro-wz, nem abszolút IMU-yaw fúzió. A meglévő fused heading/calibration felhasználását és quality/freshness láncát célzottan vizsgálni kell. Az IMU a hoston marad. | K03, K07, K11, K12 |
| [SLAM owner](../../tools/slam_toolbox.py)/[bridge](../../r2b4_hardware/slam_toolbox_bridge.py), [global relocalization](../../r2b4_hardware/global_relocalization.py) → [Nav2 owner](../../tools/nav2_planner.py)/[bridge](../../v3/nav2_navigation_bridge.py) | Geometriai owner SLAM Toolbox; natív mentés/lokalizáció, Nav2 Smac/RPP/frontier/coverage. [SLAM](../../conf/slam_toolbox.yaml), [Nav2](../../conf/nav2_planner.yaml). Három cél, dinamikus akadály és fizikai visszatérési hiba még nem GOLDEN-bizonyított. | K04, K08, K09, K14 |
| [Vision owner](../../r2b4_perception/vision_owner.py) → [ObjectPerception](../../r2b4_perception/object_perception.py)/[FollowingPerception](../../r2b4_perception/following_perception.py) → [Following service](../../tools/following_server.py) → host/SDK/Nav2 | Egy 5 Hz-es kamera/detektor, LiteRT EfficientDet-Lite1, közös kamera–LiDAR tracker; konfigurált modell nem telepítési bizonyíték. Anonim track nem arc-/beszélőazonosság. Külön recall-ground-truth, mozgó tárgy és elvesztett személy újrakeresése kell. | K06, K07, K14 |
| [PublicWorld](../../r2b4_orchestration/world_model.py)/[SpatialService](../../r2b4_orchestration/spatial_service.py), [SemanticProjector](../../r2b4_orchestration/semantic_projector.py), [ObjectMemory](../../r2b4_orchestration/object_memory.py), [PersonIdentity](../../r2b4_orchestration/person_identity.py), [OutcomeLearner](../../r2b4_orchestration/outcome_learning.py) → host | Közös tartós `runtime/public_world/state.json`, map-id/revision/epoch/TTL. M2/M3 részben igazolt alap; nem friss motion-evidence. Hely/tárgy/esemény tudatos autonóm mentése, döntést befolyásoló használata/aktualizálása és restart utáni konzisztenciája kell. | K02, K04, K06, K08, K09 |
| [HriAudioAdapter](../../r2b4_orchestration/hri_audio.py) → [voice service](../../r2b4_voice/voice_service.py), [ConversationService](../../r2b4_voice/conversation_service.py) → helyi planner/Brain | Közös hang-owner, helyi Piper TTS és Groq STT, fél-duplex és saját hang utáni tail-kezelés. `hri.report=QUEUED` nem beszéd; `PLAYED` nem hallhatósági bizonyíték. Hét funkció, helyi LLM nélküli közlések/reakciók, késleltetés és mozgás melletti együttműködés kell. | K01, K05, K06, K10, K12 |
| [Wake systemd unit](../../deploy/systemd/r2b4-wake.service), host demand-start, [runtime prompt](../../conf/r2b4_agent_system.md) | Repositoryban voice-indító unit van; ez nem HYPERACTIVE bootlánc és nem a telepített/enabled állapot bizonyítéka. Teljes automatikus, biztonságos életre kelés és erőforrás-/egészségfelügyelet kialakítandó. SDK/policy változáskor a runtime prompt fogyasztói szerződése is átvezetendő. | K01, K11, K12, K15 |
| [Capture sidecar](../../v3/process_sidecars.py) → [McapCaptureConsumer](../../v3/mcap_capture.py)/[writer](../../v3/mcap_writer.py); [host evidence](../../v3/public_runtime_evidence.py), [HRI evidence](../../v3/hri_evidence.py) | 5 Hz FULL mintavett Core input/előállapot és eseménykövetés van; nem teljes kognitív checkpoint vagy minden natív mérés. Writer tömörítetlen; [közös olvasó](../../tools/mcap/reader.py) opcionális zstd-dekódert támogat. Natív mozgásadat, teljes szükséges lineage, lossless archívum és automatikus összegzés hiányait pótolni kell. | K03, K05, K09, K12, K13 |
| [Replay](../../v3/replay.py)/[sampled replay](../../v3/sampled_replay.py), [object fusion](../../tools/replay_object_fusion.py), [object memory](../../tools/replay_object_memory.py), [DIAG](../../tools/diag/cli.py), [ROS simulator](../../tools/navigation_simulator/__main__.py)/[SkillSession](../../tools/navigation_simulator/skill_session.py) | Valós, eltérő lezárt határok. A simulator skill-választéka rögzített, új főskill célzott támogatása kell; a virtuális hang/perception nem fizikai bizonyíték. Nincs kész, független K01–K15 GOLDEN validátor. | K03–K15 |
| Aktív V3 hatás: [RobotInterface composition](../../v3/interface_adapters.py), resident gateway, [native composition](../../v3/composition/native_control.py), capture | A V3 nevű aktív facade/ingress/composition nem törölhető „legacy” címke miatt. Full-Nav2 Core ágban nincs L4 mapping vagy második FP-controller. Csak igazolt redundáns/káros aktív viselkedés és érintett fogyasztói vezethetők ki; holt régi fájl nem fejlesztési feladat. | K03, K09, K11–K14 |

## Végrehajtási és ownership-szerződés

Az alábbiak célkorlátok; ahol a jelenlegi kód még szűkebb, annak átvezetése a
megfelelő szelet feladata. A pontos API-/csomag-/processzhatárokat a fejlesztő
az aktuális forrás alapján választja meg.

- A HYPERACTIVE LIFE LVL3 viselkedési policy/skill, nem alacsonyabb képességek,
  szenzorok, navigáció, hang vagy memória tulajdonosa. A cél/prioritás/terv és
  lifecycle meglévő LCE/Brain ownerét használja. Az A1–A6 nem hat új szolgáltatás.
- Egyetlen kanonikus SDK és RobotInterface → CommandGateway → Motion Core /
  FinalSafetyGate → Pico út marad. Egy fizikai mozgásmission; megfigyelés,
  beszéd, memória és tervezés lehet vele párhuzamos, ha valóban nem ütköznek.
  A resource-igény és revokáció ownere egyértelmű legyen; más fogyasztó nem veszhet el.
- A jelenlegi egy worker / egy behavior korlát nem tiltja a célzottan megtervezett
  párhuzamos képességeket. Változtatáskor az alkotmány aktuális implementációs
  leírását, SDK-t, hostot, fogyasztókat és teszteket együtt kell átvezetni.
  Második executive, planner, lifecycle vagy memória nem épülhet mellé.
- Skill-sikerhez tényleges utófeltétel kell; timeout nem siker. Legyen külön
  admission, végrehajtás, cleanup és evidence-véglegesítés. Cancel/preempt
  a gyermekmunkát is lezárja; a saját fáziscancel nem globális STOP.
  A beszéd/érzékelés indítása önmagában ne preemptálja a mozgást.
- STOP/ownerhalál/lejárt lease/watchdog revokál; régi terv/pending eredmény nem
  éledhet újra. Szokásos feladatváltás vagy megszakított feladat folytatása csak
  friss kontextussal, explicit jogosult új diszpécseléssel történhet. STOP és
  nem helyreállítható safety/transport/MCU-hiba után nincs automatikus rearm.
- Autostart új, önellenőrzött sessiont indíthat; korábbi mozgást nem restore-ol.
  Fejlesztéskor bootmozgást engedélyező deploy/enable/restart is fizikai engedélyhez
  kötött. A cél automatikus üzeme és a fejlesztési próbaengedély külön kérdés.
- Az IMU nem költözik a Picóra. Meglévő natív fúziós adatait az aktuális
  idő-, kalibráció-, frame- és bizonytalansági garanciák megtartásával használd;
  ne építs mellé második becslőt. Jelentős új algoritmus/driver előtt célzott
  hivatalos upstream/hardverképesség-ellenőrzés és teljes költség alapú döntés kell.
- Kritikus motor/safety útra nem kerül blokkoló device-I/O, nagy/változó Python
  compute, archiválás vagy diagnosztika. A memória tartós tudás, nem friss motorjog.

## Függőségvezérelt fejlesztési szeletek

A sorrend funkcionális függőség, nem külön architektúraprogram. Minden szelet
végén működő, ellenőrzött részrendszer és e lapon rövid státusz/evidence-hivatkozás
maradjon. A validátor és az adatlefödés a képességgel együtt fejlődjön.

| Szelet / függőség | Konkrét végrehajtás és megfigyelhető kilépés | Gerinc / kritérium |
| --- | --- | --- |
| **S0 — első, szűk source-check** | `git status --short`; csak a kezdőmátrix eltéréseit ellenőrizd, bontsd a releváns képességekre. Rögzítsd az aktuális source/config és referencia-artifact azonosságát, a K-metrikák/ground truth és a validator minimális bemeneti határát. Ezután azonnal S1 implementáció; nincs új teljes audit. | Mind; K13, K14 |
| **S1 — első működő robotélet; S0** | Minimális helyi HYPERACTIVE LIFE az SDK/LCE útján: readiness/önellenőrzés → indokolt tevékenységválasztás → megfigyelt eredmény → következő választás. Már itt legyen motormentes végigfutás, STOP/hibás adat kezelés, döntési lineage és független első értékelés. A szükséges SDK/eredmény/lifecycle akadályokat az aktív ownerben oldd meg. | A1, A3, A6; K01, K02, K09–K13 |
| **S2 — együttműködő képességek; S1** | Rendezd az igazolt resource-/globális zár-/preempt ütközéseket. Megfigyelés és memória tartsa saját igényét navigáció közben; releváns beszéd is párhuzamosulhasson biztonságosan. Fázisátmenetek állása és RC/FP minőség mért legyen. Szimulált cancel/STOP/ownerhalál és túlélő független fogyasztó igazolja a release-t. | A3, A4, A6; K03, K05, K06, K09–K12 |
| **S3 — memória- és környezetfüggő élet; S2** | Felfedezés, minősített célválasztás/visszatérés, emberkeresés/megközelítés/követés, tárgyvizsgálat és helyi kommunikáció integrálása. Események, helyek, tárgyak tartósítása és döntést befolyásoló újrafelhasználása. A lehetőségekből válasszon, ne rögzített bemutatósorrendből. Kontrollált restart és változás aktualizálja ugyanazt a memóriát. | A1, A2, A4; K02, K04–K08, K10 |
| **S4 — adaptív tervezés és önfelügyelet; S3** | Többlépéses tervek a meglévő Brain/taskgráfban; környezeti változásra újratervezés, prioritásos megszakítás/folytatás, alternatíva és bounded recovery. Képesség-/erőforrás-/egészségkorlát, hibafelismerés és előrejelzés konkrét jelekből; OutcomeLearner/tapasztalat, szóbeli és diagnosztikai összegzés. LLM nélkül is végrehajtható. | A2–A6; K05, K08–K12 |
| **S5 — teljes boot és mérési út; alapjai S1-től, lezárása S4 után** | Automatikus indulási lánc és biztonságos degradáció motormentesen próbálható; önellenőrzés és hallható jelentés után alapértelmezett élet. 5 Hz FULL + szükséges natív dinamikai stream, teljes esemény-lineage, Zstandard round-trip, replay/automatikus offline összegzés a passzív útban. A validátor minden K-t kezeljen és hiány esetén NOT PROVEN-t adjon. | A5, A6; K01, K03, K11–K15 |
| **S6 — integrált motormentes minősítés; S5** | Változó/perturbált scenariók a production főskill/SDK/worker úton, külön veszélytelen hibaesetekkel. Bontott capability matrix, K-metrikák, natív mozgásadat és az érintett döntési/persistált határok replayje. Célzott tesztek, `./r test`, közös command/safety/composition miatt `./r test release`. Kész élő futtatási parancs/boot-visszaállítás és mérési csomag. | Mind; K01–K14 modellezett/szoftveres része |
| **S7 — fizikai GOLDEN elfogadás; S6 + külön engedély** | Először hardver/ground-truth kalibráció a konkrét kockázat szerint; majd legalább három automatikus bootú, eltérő környezetű 300 s futás, 5 Hz FULL capture-rel. Független értékelés és emberi mozgás/életszerűség-elfogadás. Minden kötelező K PASS szükséges a fejlesztés lezárásához. | Mind; K01–K15 |

S2 után a kommunikáció/észlelési kontrollmérés, a passzív archívum/validátor és
a boot motormentes kialakítása elkülöníthető párhuzamos munka. Ugyanazt az ownert
ne refaktorálja több agent, és a kezdőmátrixot ne auditálják újra egymástól függetlenül.

### S1 végrehajtási státusz — 2026-12-26

Érintett: **K01–K04, K09–K14**, az S1 szoftveres határon és rövid fizikai próbákon.
A [hyperactive_life](../../robot_skills/hyperactive_life.py) alapértelmezésben
végtelen; előkészítés és natív önellenőrzés után a Brain policy választ.
Jelenleg natív szenzormegfigyelés és meglévő RoomCruise használható; ez nem
a nyolc tevékenységtípus kész megvalósítása. A `measure_sensors(after_ns=...)`
eredeti időbélyegű új mintára várhat. A host mérési generáció-/configváltást,
régi/hibás adatot és nem igazolt behavior-lezárást nem fogad el sikerként.
A worker STOP-ja a meglévő revocation/cleanup út; nincs automatikus rearm.
A mérési ablak a natív önellenőrzés, beszéd és friss navigációs readiness után
indul; a lokalizációra várás nem fogyasztja el az autonóm ablakot. Kötelező
beszédnél a voice owner hiánya még a runtime előkészítése előtt hiba.

| Konkrét képesség / aktív út | S1 evidence és eredmény | GOLDEN verdict |
| --- | --- | --- |
| `measure_sensors` → invocation-owned Measurements → Brain `life_measurement` | Valódi SDK/socket/worker, kontrollált natív producer; friss eredmény, stale/invalid és epochváltás esetei a [célzott tesztben](../../tests/packs/feature/test_hyperactive_life.py). | NOT PROVEN |
| `room_cruise` → BehaviorSystem → canonical RobotInterface | Ugyanazon worker alsó skillje; eredeti behavior-id, kezdés, időtartam, mission-id és döntési lineage alapján ellenőrzött eredmény; fizikai kimenet nélküli provider. | NOT PROVEN |
| Brain helyi választás → [külön offline értékelő/replay](../../tools/golden_life.py) | [25 s-os, valódi szenzoros állóhelyzeti futás eredeti journal-kivonata és SHA-256](../../tmp/gs1_native_stationary_current/assessment.json): **S1-scope PASS**, 23 igazolt eredmény→új választás lánc, 24 helyi policy-döntés **MATCH**. Ez nem Nav2/Core/MCU/fizika replay vagy mozgásbizonyítás. | NOT PROVEN |
| STOP, worker-lifecycle, readiness és erőforrás-release | S1 life/behavior/SDK/interface/STOP/státusz regresszió: **212 passed**; `./r test`: **24 passed**, `./r test release`: **34 passed**. A STOP-olt főskill késői kérése nem ad új mozgást; a saját mérési demand megszűnik. | NOT PROVEN |

A külön értékelő minden K01–K15-re NOT PROVEN-t ad; a főskill nem minősíti magát.
A negatív esetek eredeti journaljai az egyedi `tmp/` tesztkönyvtárakban maradnak.
A root `GOAL_FAILED` a korábbi sikeres szenzorláncok mellett is **S1 FAIL**;
ablakvégi saját cancel nem írhat felül ismert hibát.

Az előzetes `r rt start` nélküli coldstart natív AMCL map-receipt versenyét
javítottuk: a saját első scanhez kötött bootstrap posterior csak map-nyugta,
nem lokalizációs seed; a globális keresés utáni friss jelöltet továbbra is a
SLAM külön utóeredménye igazolja. A [regresszió](../../tests/packs/feature/test_global_relocalization.py)
védi ezt a sorrendet. A hideg élő indulás már eljutott fizikai mozgásig:

- `c87dd16a09364cdf82ceab41d9fba92e`: [eredeti MCAP](../../runtime/captures/v3_20261226_134357_13148_capture.mcap),
  korábbi journal-értékelés: **S1 FAIL**,
  helyi választás-replay **3 MATCH**; 0,207 m becsült út, 1,00 s aktív kimenet,
  `REQUESTED_EXECUTION_UNPROVEN`. A felhasználó rövid, minimális elmozdulást látott.
- `16237849530142aeab23f89b08e8d590`: [eredeti MCAP](../../runtime/captures/v3_20261226_135331_13148_capture.mcap),
  korábbi journal-értékelés: **S1 FAIL**; 1,783 m
  becsült út, 6,40 s aktív kimenet, ugyanaz a behavior-hiba. A ritkább scan-match
  próba önmagában nem oldotta meg; a referencia `.28/.50` ütemezés visszaállt.
- `0cf2438d2c964e7d81af72b25a1a37c6`: kézi áthelyezés utáni új natív keresés,
  [eredeti MCAP](../../runtime/captures/v3_20261226_135937_13148_capture.mcap). SLAM-megerősítés
  létrejött, de a mozgás nem igazolt; a behavior-hiba mellett a STOP-ACK is
  időtúllépett. A host shutdown után új mozgást reteszelt, nem rearmolt.
  E hibás futások korábbi ideiglenes journal-kivonatai már nem érhetők el;
  az eredeti MCAP-ok megmaradtak. A korábbi hiba nem változik PASS-ra.

A későbbi motormentes vizsgálat két konkrét hibát javított. A Brain gyakori
`skill.status` hívása a teljes skillkönyvtár újraolvasását és AST-parse-olását
váltotta ki; a fix host-műveletek most célzott owneri leírót használnak. Az
[előtte](../../tmp/gs1_host_profile1/host.raw) / [utána](../../tmp/gs1_host_profile3/host.raw)
profilban a katalógusbejárás 118/443, illetve 0/260 mintában szerepel. Ez
hotspot-igazolás, nem kontrollált teljes CPU-minősítés. A 25 s-os új állóhelyzeti
futás `b09e66d4886e463dafb962e7ace9ca4d` SUCCEEDED, callback-hiba nélkül.

A STOP-ACK korábban pozitív szenzoros preflightot (`ready_for_active`) is kért,
ezért adatkimaradásnál a nulla, letiltott kimenetet sem fogadta el. Most friss,
azonos runtime-ból származó STOP-missiont és hibamentes, nulla, letiltott
végkimenetet ellenőriz; a pozitív preflight változatlan. Az aktív pozitív
mission HOLD-ja nem igazol STOP-ot. Szerződés: [robotalkotmány](../../ROBOT_ALKOTMANY.md).

A következő, 40 s-os élő próba `a863d10c25c24ace91c151391479194f`
([eredeti MCAP](../../runtime/captures/v3_20261226_173538_7369_capture.mcap))
SUCCEEDED, callback-hiba nélkül; a saját motion runtime leállt. A
[független journal-értékelés](../../tmp/gs1_cold_live4/assessment.json) **S1-scope PASS**,
4 igazolt eredmény→új választás lánccal és 5 **MATCH** policy-döntéssel.
A 20,12 s-os RC befejeződött; a rögzített becsült út 5,214 m, az aktív
végkimenet 18,60 s. A felhasználó több méter haladást, de ismételt, több
másodperces megtorpanásokat látott; ez nem elfogadott mozgásminőség.

A megállások egyik konkrét oka a közben kipróbált 10 s-os natív
`map_update_interval` volt: ütközött a Nav2 meglévő 6 s-os térképfrissességi
határával. A [diagnosztika](../../tmp/gs1_cold_live4/navigation_diag.json)
10,78 s `NAV2_STALE` miatti nulla-kérésű HOLD-ot mutat; a hosszú ablakok a
térképfrissítés ciklusait követték. A végleges konfiguráció visszaállt az
eredeti **2 s** térképfrissítésre, `.28/.50` scan/TF beállításokkal.
A parancs-, szenzor- és lokalizációs frissességi határok változatlanok.
Az eredeti SLAM-késések és az egyéb fázisátmeneti HOLD-ok külön ellenőrzendők.

A referencia 2 s-os térképfrissítés új cold próbája
`33c15606e4144a19b77aa7d94b8196b8`
([eredeti MCAP](../../runtime/captures/v3_20261226_174557_7369_capture.mcap))
nem tartalmazott `NAV2_STALE` miatti HOLD-ot; a becsült út 4,553 m, az aktív
végkimenet 15,00 s volt. A felhasználó a haladást rendben találta, de a futás
rövid volt: a 20 s-os RC végpontján friss natív nulla sebesség mellett a
szigorú behavior-szerződés `REQUESTED_EXECUTION_UNPROVEN` hibát adott.
Ez az egész életet megszakította; az [értékelés](../../tmp/gs1_cold_live5/assessment.json)
**S1 FAIL**, a lezárás callback-hiba nélkül megtörtént.

A Brain ezért külön `LIFE_ACTIVITY_BLOCKED` eredményt kezel a már elindult,
időablakát elért, e konkrét okból sikertelen saját RC-hez. A worker csak az
activity-id-t adja; a host eredeti behavior-hibát és annál újabb, friss,
azonos mérési generációjú canonical STOP/zero állapotot követel. Az eredeti
RC továbbra is FAILED, nem sikeres exploration. Új szenzormegfigyelés, majd
új readiness alapján választható új mission; három egymást követő ilyen
helyreállítás után a következő hiba megszakítja az életet. Fault, cancel,
epochváltás és egyéb hiba ezen az úton nem helyreállítható. A külön offline
értékelő a blocked eredményt eredeti behavior- és STOP-tanúból ellenőrzi,
és elkülöníti a sikeres tevékenységláncoktól.

A következő cold futás `6adf739a0d40411bac3da5d9a5ba152d`
([eredeti MCAP](../../runtime/captures/v3_20261226_175618_12754_capture.mcap),
SHA-256 `d516475c558623cd04487d760b0c3272b52b831cdcbf9e2dfbd503996c8c1725`)
teljes 60 s autonóm ablakot teljesített, SUCCEEDED és callback-hiba nélküli
lezárással; a saját motion runtime leállt. Két RC egyenként 20,020 s-os
végrehajtási intervallummal COMPLETED lett. A
[külön értékelő](../../tmp/gs1_cold_live6/assessment.json) **S1-scope PASS**,
6 igazolt láncot és 7 **MATCH** policy-döntést talált. A FULL 5 Hz capture
430 mintája teljes; ez továbbra sem folytonos Core-replay vagy natív
dinamikai bizonyíték. A [DIAG](../../tmp/gs1_cold_live6/motion_diag.json)
9,833 m becsült utat és 36,80 s aktív végkimenetet mér.

A felhasználó sok méter haladást, több megtorpanást látott, és kérte, hogy
e hiba nyitva tartása mellett haladjon tovább a fejlesztés. A
[navigációs DIAG](../../tmp/gs1_cold_live6/navigation_diag.json) legfeljebb 5,20 s-os
HOLD-ot mutat; a nulla kérésből 9,06 s `NAV2_PENDING`, 3,67 s lokalizációs
HOLD, 0,16 s `NAV2_STALE`. A korábbi többmásodperces, térkép-ciklushoz kötött
STALE ablakok nem ismétlődtek; a fázisátmenetek mozgásminősége nyitott.
A `BLOCKED` út ezen a futáson nem aktiválódott, fizikai recovery-PASS nincs;
annak bizonyítéka jelenleg célzott production SDK/worker teszt.
A végleges boot, 300 s, natív dinamika, archívum és teljes képességlefedés
még nincs bizonyítva. Autostart nem lett bekapcsolva.

```bash
# Meglévő, külön S1 offline értékelés; új outputfájl szükséges:
python3 -m tools.golden_life JOURNAL.ndjson --output tmp/EGYEDI/s1.json
# Explicit futtatás, nem boot/elfogadási parancs; alapértelmezésben folyamatos:
./r skill hyperactive_life --parameters '{"duration_s":30}' --json
./r execute skill.stop --parameters '{"run_id":"ID"}' --json
```

### S2 részstátusz — párhuzamos megfigyelés és memória

A főskill alapértelmezésben saját `objects()` sessiont tart az életablak és
a navigáció mellett. A meglévő kamera–LiDAR tracker eredeti állapotát a host
a World/Spatial memóriába vetíti; a Brain a képesség állapotát és forrásait
követi. Kamerahiba külön degradáció, nem egészséges navigációs hiba.
A kliens visszavonása nem vár constructorra, szolgáltatásindításra vagy
adatra: a saját cleanup külön PENDING/CLOSED/FAILED; a késői eredmény nem
vetíthető vissza a megszűnt sessionből. Más fogyasztó megmarad.

Célzott production SDK/worker teszt igazolja a mozgó canonical provider melletti
megfigyelést és tartós mentést, STOP-ot blokkolt háttérolvasás alatt,
a független fogyasztót és a kamerahiba izolálását. A kliens-/demand-,
SDK/memória/lifecycle ellenőrzés **131 passed**; core **24**, release **34**.
Ez kontrollált, motormentes bizonyíték.

Az első natív állópróba
([MCAP](../../runtime/captures/v3_20261226_181544_16417_capture.mcap))
felfedte, hogy a Following bridge kezeletlen `sendto` hibával kilépett egy
lezárt observer válaszánál. A production reply-handler javult; valódi Unix
socketes regresszió védi a másik fogyasztó túlélését. A második próba
([MCAP](../../runtime/captures/v3_20261226_181948_16417_capture.mcap))
`NAV2_LIFECYCLE_STATUS_STALE` megszakítással zárt. Ez nyitott megbízhatósági
eset; a lifecycle-frissességi küszöb nem változott, a későbbi siker nem törli.

A harmadik, profilozott állópróba `999b4e6f7f75416ca54633e04a475b24`
([eredeti MCAP](../../runtime/captures/v3_20261226_182312_16417_capture.mcap),
SHA-256 `16b2852f6c534e7205689e860506ec4316d8bb71be4c9cea3c5eeb6dba03af52`)
25 s életablakkal SUCCEEDED. A külön megfigyelő 51 megújítása között legfeljebb
0,732 s volt; a főskill lezárása után azonos tracker/vision azonossággal
olvasható maradt. Utolsó saját release után a korábban nem futó Following
leállt, a motion runtime kikapcsolt, a user voice megmaradt.
A 321 FULL/5 Hz minta teljes; [DIAG](../../tmp/gs2_native_stationary3/motion_diag.json)
szerint végig inaktív mission és 0 m becsült út volt. Ez nem mozgásos S2-elfogadás.

A 47 saját percepciós snapshotból 43 már natív vision-forrást jelzett;
18 pillanatkép két tárgyat tartalmazott. Eredeti idejű, ODOM_LOCAL scope-ú
tárgytények mentődtek, de új stabil térképi landmark nem keletkezett.
A [memória-replay](../../tmp/gs2_native_stationary3/object_memory_assessment.json)
6 bemenet / 0 landmark-kimenet miatt **INCONCLUSIVE**. A
[külön S1 értékelés](../../tmp/gs2_native_stationary3/assessment.json) PASS,
22 lánc / 23 MATCH, kizárólag a saját deklarált döntési határán.
A teljes 85 s-os CPU2 mérés 70,53% átlagot mutatott warmup/leállítás mellett,
nem 300 s-os K12-bizonyíték; fizikai párhuzamos mozgás, HRI/követés, a nyitott
lifecycle-eset és a fázisátmenetek még S2 feladatok. Az S3 szoftveres
memória-/környezetfüggő választása elkészült; adaptív többlépéses terv még S4.

### S3 részstátusz és összevont fizikai validáció

A [Brain policy](../../r2b4_orchestration/life_policy.py) tényleges lehetőségeket
pontoz: friss anonim személyhez kötött követés, korábbi találkozás utáni
keresés, közeli tárgy új megfigyelése, minősített tárgyhely megközelítése,
emlékezett helyre visszatérés, illetve RC. A SpatialService az eredeti
frame/map/revision/frissesség alapján szűr; a geometriai owner továbbra is
SLAM Toolbox. A történeti tárgyhely nem friss észlelés. Az eredmény ugyanazon
World legfeljebb 16 élet-epizódjába kerül, a későbbi választást is befolyásolja;
minősített, canonical megállt helyzetből autonóm helyhorgony menthető.
Nincs bemutatószámláló vagy új memória-/mozgás-owner.

A főskill a szándékbeszédet saját audio-kérésként együtt futtatja a választott
alsó skillel, és cancelkor mindkettőt lezárja. A külön
[értékelő](../../tools/golden_life.py) az eredeti memória-bemenetet, célkötést,
behavior-/percepciós eredményt és helyi döntési replayt ellenőrzi. Ez nem
helyettesíti a fizikai eredményt vagy a kontrollált restartot.
A production SDK/worker memória-teszt három esete, valamint az érintett
life/perception/audio regresszió **43 passed**; teljes S3 verdict **NOT PROVEN**.

A felhasználó által jelzett 5–6 javult, többperces futás közül a december 27-i
`c6da535aec864302aac3457ea8b94f39` eredeti MCAP-ját célzottan ellenőriztük.
Az [értékelés](../analysis/20261227_life_evidence_s4.md) alapján a működő S1-lánc,
S2 navigáció/megfigyelés/beszéd együttműködés és S3 helymemória-integráció
elfogadott fejlesztési alap. A 300 s, a teljes funkcióválaszték, fizikai
pontosság és restart utáni memóriahasználat hiányzó bizonyítékai megmaradnak.
Ezek célzott S4/S6/S7 ellenőrzések, nem ismételt általános S1–S3 audit.

### S4 első szelet — activity-kudarc izolálása, 2026-12-27

Érintett: **K05, K08–K12**. A meglévő Brain `blocked_life_activity` már a
bounded admission végéig el nem indult RC-t is lezárhatja BLOCKED-ként;
a végrehajtás hiánya nem lesz siker. A hely-/tárgynavigáció név szerint
engedett NO_PATH/Nav2/stall/időkeret-hibája szintén helyreállítható. Az eredeti
FAILED behavior, activity-id, célkötés, határidő és az annál újabb canonical
STOP/zero tanú szükséges. Fault, STOP/cancel, stale adat, ismeretlen hiba és
generációváltás nem helyreállítható ezen az úton.

Ezután kötelező új natív szenzorminta, új readiness és új policy-döntés jön.
A meglévő World-epizódok a sikertelen célt is hűtik, így a Brain másik
minősített lehetőséget választhat. Legfeljebb három egymást követő BLOCKED
engedett; szenzorpoll nem nullázza a keretet. A recovery alatti runtime-generáció
a következő sikeres behaviorig kötött. Nincs új mission-rearm vagy executive.
A helyi beszéd problémát jelez, az életablak végén pedig az ownerrel igazolt
nem-szenzoros befejezések és BLOCKED kísérletek számát közli.

A production SDK/socket/worker teszt a végrehajtáskezdet nélküli RC-kifutást,
a sikertelen hely helyetti másik cél elérését és egyszeres tapasztalatírást,
a közben érkező fault/generációváltás tiltását, STOP-ot és a recovery-keretet
ellenőrzi; a külön offline értékelő az eredeti failed behavior és STOP forrását
kéri. Ellenőrzések és határuk: [S4 evidence](../analysis/20261227_life_evidence_s4.md).
**Ez az S4 bounded recovery része; nem két önálló többlépéses terv vagy teljes
K09/S4 PASS.** Erre épül az alábbi, ugyanazon ownereket használó gráfszelet.

### S4 TaskGraph, környezeti revízió és prioritás — 2026-12-27

Érintett: **K05, K08–K11**. A `LocalTaskPlanner.life_plan` a ténylegesen
kiválasztott lehetőségből komponál: távoli tárgy megközelítése után ugyanazon
tárgy új kamera/LiDAR-vizsgálata, illetve ismert hely vagy felfedezés után
az elért nézőpont megfigyelése. A megfigyelés csak frissen elérhető, igényelt
képességgel kerül a tervbe; a cél/map/track minden következő node előtt újra
minősül. Eltűnt cél nem lesz igazolt vizsgálat. A gráf és cursor a meglévő
Brain skill-goalján van, a worker ugyanazon SDK-val hajt végre; nincs második
executive. A terv node-jai nem külön GOLDEN-tevékenységpontok.

Friss személyinger magasabb prioritást kaphat. A host először lezárja a régi
activity pozitív admissionjét, visszavonja a behaviort és canonical STOP-ot kér;
a worker lezárja saját alsó skill-/audio-kéréseit. A Brain csak az azonos,
`LIFE_REPLAN` okkal cancelált behavior és annál újabb, azonos runtime-generációjú
STOP/zero után fogadja el a megszakítást. Egyetlen felfüggesztett gráf/cursor
maradhat. Új natív mérés, friss prioritáskontextus és célvalidálás után új
activity-idvel folytatható; megváltozott cél esetén eldobódik. STOP/fault,
generációváltás, hibás cleanup vagy nem bizonyított release nem folytathat.
Az SDK `activity_scope` a késői pozitív és cancel-kérést is az eredeti
activityhez köti, nem a következő munkához.

Az ownerrel igazolt eredmények a meglévő `OutcomeLearner` közös, bounded,
deduplikált tapasztalatába is kerülnek; megfelelő verziójú, elegendő előzmény
befolyásolja a lehetőségválasztást. A külön `tools/golden_life.py` a gráf függőségeit,
eredeti környezeti kiváltót, behavior/cancel/STOP-forrást és tényleges új
diszpécselést/utófeltételt ellenőrzi. Hiányzó forrás NOT PROVEN, ellentmondás FAIL;
`s4_scope` csak szoftveres részverdict, K09 és a GOLDEN nem válik PASS-szá.
Az activity-replay a policy/planner/learning forráshashéhez kötött.

Célzott motormentes belépő:
[`test_hyperactive_life_plans.py`](../../tests/packs/feature/test_hyperactive_life_plans.py).
Ellenőrzi a tárgy- és helycélt követő új megfigyelést, eltűnő tárgy miatti
tervmódosítást, személy miatti megszakítást és friss folytatást, megváltozott
felfüggesztett cél eldobását, késői kérések tiltását, valamint a STOP/fault/
stale/generáció/zero/cleanup negatív eseteket. Eredeti journalforrásokból végzett
értékelés és helyi döntési replay tartozik hozzá. Ez kontrollált capability-owner
teszt, nem natív navigációs szimuláció, fizikai mozgás-, CPU- vagy bootbizonyítás.
S4/K09/GOLDEN összesített verdict: **NOT PROVEN**.

### K12 elsőbbség és nyitott S2 hibák

Az új fejlesztési cél **80% alatti teljes host CPU**, működési és észlelési
minőségvesztés nélkül; a formális K12 **300 s / ≤85% átlag** küszöbe nem változott.
Az [eredeti mérések és célzott javítások](../analysis/20261226_hyperactive_k12.md)
rögzítik a párhuzamos terhelést és a bizonyítási korlátokat.
Az [összes azonosított aktív LiDAR/EKF/SLAM/Nav2 fogyasztó adatútja](../analysis/20261227_lidar_ekf_slam_nav2_adatut.md)
külön rögzíti a queue-kat, eredeti időbélyegeket, frissességi/lifecycle kapukat
és a mért késések oksági határait. Az EKF→LiDAR/SLAM közvetlen ág nem vár
Motion Core-tickre; a SLAM natív DDS depth 5 és TF-filter queue 1 külön sor.
A Piper natív compute egy szálra korlátozott, a megfigyelő perifériaigénye
nem dekódol többé nem használt 50 Hz-es adatfolyamot, a wire-projekció a
konténereket másolja. A ROS-hidak indokolatlan üresjárati ébredése ritkult;
a Pico hostoldali lekérdezése 1 ms, az MCU szabályozása változatlan.
A LiDAR az azonos forrású, immutábilis odometriai előzményt újrahasználja,
új mérés/generáció/ringváltozáskor friss másolat készül. Pozitív motorjog,
STOP, lease, watchdog és frissességi küszöb nem lett lazítva.
Az aktív helyre navigálás külön bizonyított host-hotspotja is javult: a
behavior belső World/Spatial olvasása nem jár többé minden fordulóban teljes
skillkönyvtár-parse-zal és nem kapcsolódó eszközfelderítéssel. A cél eredeti
owneri scope-/frissesség-ellenőrzése továbbra is minden fordulóban lefut.
Az új élő ablak 144,17 s-ig jutott, jobb fizikai minőséggel, de hosszú megállással.
A megálláskor 31 s-ig nem volt az eredeti 0,5 s kapun átjutó SLAM-póz.
A működő párhuzamos ownerek mellett a CPU továbbra is ~90%; az észlelés
kiesése utáni alacsonyabb terhelés nem elfogadási bizonyíték. A végső megszakadás
külön completion/STOP versenyhibája célzottan javult: a behavior csak a canonical
STOP után látható befejezettnek, késői completion nem írhat felül revoke-ot.

| Nyitott eset / képesség | Állapot és még szükséges bizonyíték |
| --- | --- |
| Visszatérő `NAV2_LIFECYCLE_STATUS_STALE` | Az eredeti S2 hiba megmarad; a frissebb, query-timeout nélküli futás nem törli. Tartós, párhuzamos élő próba kell. |
| LiDAR/Pico/SLAM/Nav2 frissesség és magas CPU | A scheduler-torlódás és CPU-csúcs mért; nem minden kiesés bizonyított közös gyökérok. Az egyes forrás-/feldolgozási-/TF-késéseket külön kell követni. |
| Helyre visszatérés közbeni Nav2 sensor HOLD | Az első összevont próba négy HOLD-epizód után `PLACE_NAVIGATION_FAILED:NAV2_FAILED`; az eredeti hibahatár megmaradt. Fizikai folytonosság nincs elfogadva. |
| RC/FP és fázisátmenetek minősége | Az új 144,17 s-os ablakot a felhasználó sokkal jobbnak és stabilabbnak találta, középen hosszú megállással. A SLAM-frissességi megállás és a completion/STOP race külön ok; az utóbbi javítva, új fizikai bizonyításra vár. Beszéd hallható; ez nem 300 s vagy követés-PASS. |
| Párhuzamos megfigyelés, landmark, keresés/követés | Álló natív és kontrollált SDK-bizonyíték van; a teljes fizikai változatosság, landmark-frissítés és elvesztett személy újrakeresése nyitott. A korábbi landmark-replay INCONCLUSIVE marad. |
| K12 és S3 restart | A legutóbbi 194,450 s autonóm ablak 194 CPU-mintájának átlaga 89,27%; a 300 s / ≤85% feltétel nincs teljesítve/igazolva. A 80%-os fejlesztési cél és a kontrollált fizikai restart utáni memóriahasználat nyitott. Ez nem blokkolja az S4 motormentes fejlesztését. |

## Kötelező GOLDEN kilépési kritériumok

Az alábbi küszöbök a 2026-12-26-i célok; egyik sem lett lazítva. PASS: a teljes
megnevezett feltételhez megfelelő eredeti bizonyíték van. FAIL: megfigyelt
követelménysértés. NOT PROVEN: hiányzó implementáció, mérés, inger vagy evidence.
A régi INCONCLUSIVE/INCOMPLETE/UNSUPPORTED eredményt a GOLDEN összesítő NOT PROVEN-ra
képezi, az eredeti eredményt és okot megtartva. A mérési hiány nem ír felül ismert FAIL-t.

| ID | Kötelező eredmény | Független bizonyítás |
| --- | --- | --- |
| K01 | Teljesen automatikus boot, inicializáció, önellenőrzés, hangos állapotjelentés és 300 s autonóm működés; nulla kézi technikai beavatkozás. | Boot/session trace, önellenőrzés és hallható jelentés, teljes futásablak; kézi start/javítás kizárja a PASS-t. |
| K02 | Legalább **10 önálló tevékenység, 8 különböző típus, ≥90% célszerű aktivitás**; nincs céltalan/indokolatlan tétlenség. | Céllal és eredménnyel összekötött epizódok és időarány, előre rögzített taxonómia szerint. |
| K03 | Harmonikus, folyamatos, precíz mozgás, természetes gyorsulás/lassulás, íves kanyar preferálása. Stabil szakaszon **≤10% RMS sebesség- és ≤15% RMS szögsebességhiba**. Nincs indokolatlan pivot/lüktetés/rángatás/oszcilláció; legalább GOLDEN RC/FP minőség. | Natív időbélyeges referencia és mérés, rögzített szakaszkiválasztás/normalizálás; dinamikai és külső fizikai minőségellenőrzés, megőrzött referencia összevetése. |
| K04 | Önálló felfedezés, térképezés, lokalizáció, tervezés és akadálykerülés; **≥3 navigációs cél**, ismert helyre visszatérés **≤5 cm és ≤15°** hibával; dinamikus akadály kezelése. | Három érdemi cél/út/eredmény, önálló akadályreakció; visszatérés SLAM-tól független fizikai referenciával is mérve. |
| K05 | **≥12 releváns önálló megszólalás, ≥7 kommunikációs funkció**; állapot, szándék, észlelés, tanulás, eredmény, probléma közlése; emberi megszólításra lehetőleg **≤2 s** válaszkezdeményezés. Nincs valótlan közlés, indokolatlan ismétlés vagy saját hangra reagálás. Szóbeli futásösszegzés. | Hallható közlések eseményhez/memóriához kötve; emberi válaszidő és echo-esetek. A 2 s célérték: minden eltérés és oka jelentendő, nem állítunk önkényes új kemény küszöböt. |
| K06 | Önálló emberészlelés, megközelítés, üdvözlés/interakció; **≥20 s harmonikus követés, ≤15 cm átlagos abszolút távolsághiba**; elvesztett személy újrakeresése; emberi kérés és STOP kezelése. | Valódi mozgó személy, rögzített követési céltávolság/identity, független távolságreferencia, veszteség/újrakeresés és megszakítás nyoma. |
| K07 | Szenzorok összehangolt használata; **≥3 különböző tárgy felismerése, 2 megközelítése és vizsgálata**; ellenőrzött helyzetekben **≥95% ember- és ≥90% tárgyfelismerés**; környezeti változás észlelése. | Szenzor-lineage, tárgyankénti vizsgálati eredmény, előre annotált kontrollált felismerési helyzetek és változáspróba. |
| K08 | Memory-heavy működés: **≥1 új hely, 2 tárgy, 3 esemény tartós mentése; ≥3 memóriafelhasználás és 1 aktualizálás**; restart után is konzisztens memória; minimális tanulás fedélzeti AI-modelltanítás nélkül. | Kezdő/végső checkpoint és eredeti megfigyelés/okozati döntéslánc; restart utáni feloldás/használat, map/epoch/TTL megőrzése. |
| K09 | **≥2 önálló többlépéses terv és 2 környezetfüggő tervmódosítás**; megszakítás, folytatás, alternatíva, helyreállítás. Nincs kezeletlen skill-hiba vagy feladatkonfliktus. | Tervrevíziók, kiváltó környezeti evidence, dispatch/cancel/release és tényleges utófeltétel; kódba írt sorozat nem önálló terv. |
| K10 | Kíváncsi, változatos, kezdeményező, figyelmes, harmonikus élet; természetes átmenetek és ahol lehet párhuzamos mozgás/érzékelés/beszéd/memória/tervezés. Külső szemlélőnek sem merev tesztprogram. | Külső megfigyelő időbélyeges értékelése és eseményfüggő változatosság; a főskill nem kap validációs sorrendet vagy számlálóvezérelt koreográfiát. |
| K11 | **0 ütközés, veszélyes mozgás, jogosulatlan motorvezérlés vagy safety-szabálysértés**; folyamatos önfelügyelet, safety-elsőbbség. | Fizikai megfigyelés + final/lease/fault trace; veszélyes hibamódok külön motormentes replay/sim bizonyítása. |
| K12 | **300 s folyamatos működés, ≤85% átlagos teljes CPU**, 0 nem tervezett restart/folyamatleállás/kritikus watchdog; nincs kötelező külső LLM. | Teljes host CPU az összes mag kapacitására normalizálva, folyamat/bootazonosság és health timeline; LLM nélküli futás. |
| K13 | **5 Hz FULL MCAP**, teljes döntési/skill/kommunikációs/működési visszakövethetőség; gyors dinamikához megfelelő natív adatok; veszteségmentes archiválás, replay és automatikus összegzés. | Capture-integrity, sequence/coverage és szükséges témák; Zstandard round-trip, hash/verify és deklarált határon MATCH; passzív automatikus összegző eredmény. |
| K14 | Összes releváns repo-képesség source-first leltára és bizonyított használata; teljes **GOLDEN Capability Coverage Matrix**. Élőben nem biztonságos hibamódok külön replay/sim. | Képességenként aktív source/config/owner, K-kapcsolat, konkrét evidence és verdict; kizáráshoz funkcionális indok, nem csendes kihagyás. |
| K15 | **≥3 sikeres, egyenként 300 s**, változó környezetű, automatikus bootú autonóm futás. Azonos minőség, nem azonos eseménysorrend. | Három külön boot/run/capture és környezet/kezdőmemória, külön eredmények; sikertelen futást átlag vagy másik futás sikere nem fed el. |

### Mérési definíciók és hardverrealitás

- **Ablak:** a boot és önellenőrzés külön nyomkövetett; `t0` az autonóm élet
  indulása, innen 300 s megszakítatlan falióra. Startup nem rövidítheti az életet;
  a capture a releváns indulási döntések előtt nyíljon. A mérő 300 s utáni STOP-ja
  lezárási művelet; az alapértelmezett élet normál üzemben ettől nem lesz véges.
  K02–K13 futásbeli feltételei minden minősített futásban teljesítendők; K07
  felismerési arány, K08 restart-konzisztencia és K14 veszélyes hibamódok külön
  azonos source/config kontrollpróbával egészíthetők ki. K15 e futásokat összesíti.
- **Tevékenység és idő:** önálló céllal, kezdettel, megfigyelhető lezárással és
  eredménnyel bíró epizód; RPC/poller/retry vagy egy cél mesterséges felbontása
  nem új tevékenység. Legalább nyolc funkcionálisan külön típus legyen előre
  megnevezve (pl. felfedezés, visszatérés, emberkeresés, megközelítés/üdvözlés,
  követés, tárgyvizsgálat, helytanulás, társas kérdés–válasz). A célszerű idő az
  ilyen epizódok uniója / 300 s; párhuzam nem dupláz időt. Indokolt figyelés vagy
  várakozás beszámítható ellenőrizhető céllal/újraértékelési feltétellel; üres
  polling vagy utólag ráírt indok nem. Távollévő inger nem lehet kitalált siker.
- **Kommunikáció:** legalább hét elkülönülő funkció: állapot, szándék, észlelés,
  tanulás, eredmény, probléma és társas kezdeményezés/válasz; a záróösszegzés
  külön megfigyelendő. Egy közlés nem sokszorozható mondatokra. Az emberi
  megszólítás végétől az első hallható válaszig mérj; STT/routing/queue/TTS
  részidők magyarázzák a késést. A helyi kommunikáció külső magas szintű LLM
  nélkül működjön. A mostani Groq STT külső szolgáltatás; ez nem külső LLM,
  de hálózat nélküli beszédértést nem bizonyít. Teljes offline STT nem új cél;
  a szolgáltatáshiány, lokális közlés és biztonsági STOP út legyen explicit.
- **Mozgás:** a validatorban, futás előtt legyen rögzítve a stabil szakasz
  minimum hossza, gyorsulás-/sebességküszöbe és értékelhető mintaideje, a
  referencia pontja (kért/korlátozott/kiadott) és mérési bizonytalansága.
  A normalizált hiba `RMS(mért−referencia)/RMS(referencia)` az értékelhető
  szakaszon, külön v-re és ω-ra; nulla közeli nevezőnél abszolút hibát és
  lefedést adj, ne százalékos PASS-t. A kért és korlátozott sebesség különbsége
  is látszódjon. Hibás szakasz nem zárható ki utólag; dinamikus átmenetek,
  pivot/hold/rángatás külön értékelendők. Az 5 Hz interpolálása nem natív adat.
- **Pontosság:** a visszatérés `sqrt(dx²+dy²)` és becsomagolt abszolút yaw-hiba;
  követésnél a rögzített céltávolságtól vett idővel súlyozott abszolút hiba.
  A 20 s valódi követés legyen, hiányzó mérés ne váljon nulla hibává. A robot
  saját SLAM/track becslése és a külső fizikai referencia külön eredmény.
  Aktív [Nav2](../../conf/nav2_planner.yaml): `xy_goal_tolerance=0.15 m`,
  `yaw_goal_tolerance=0.20 rad`; [SLAM](../../conf/slam_toolbox.yaml) raszter 0.05 m.
  A 15 cm goal checker nem garantálja az 5 cm célt, a raszter sem igazolja
  vagy cáfolja önmagában a fizikai pontosságot. Ezt meglévő kontroll/megállás
  és független mérés felől kell rendezni, nem tolerance-átírástól PASS-t állítani.
- **Felismerés:** a 95%/90% az előre meghatározott, ember által annotált
  lehetőségek helyes detekciós aránya; tárgyosztály és látási feltételek,
  mintaszám, TP/FN és téves pozitívak külön jelentendők. Sok szomszédos frame
  nem sok független próba. Detektor-confidence nem felismerési arány;
  emberdetekció nem név szerinti azonosítás. Kontrollkészlet nélkül NOT PROVEN.
- **Memória és tervek:** memóriahasználat csak követhető döntési/végrehajtási
  következménnyel számít; olvasás önmagában kevés. Kezdő/végső tartós állapot és
  futásközi restart rögzítendő, a 300 s ablakon kívül. Tervmódosításhoz környezeti
  kiváltó ok és ténylegesen módosult végrehajtás kell. Minimális tanulás a
  meglévő tapasztalat-/választásfrissítés, nem fedélzeti modelltréning.
- **Terhelés és minőség:** a teljes gép idővel súlyozott CPU-átlaga kell,
  nem load average vagy egy folyamat egy magra normalizált százaléka. A
  [CPU2](../../tools/r2b4_cpu2.py) és host telemetry használható, RSS/tárhely/hő és
  throttling segít az okvizsgálatban. Külső megfigyelő értékelje az átmeneteket,
  figyelmet, változatosságot, mozgást és ismétlődést, időbélyeges példákkal.

A számszerű küszöböket a tényleges RPi5/Pico/szenzor-konfiguráció és korábbi
GOLDEN MCAP-ok alapján ellenőrizd S0/S6 során. Jelen előkészítés nem kalibrálta
újra őket. Indokolt változtatás csak dokumentált hardver-/mérési indokkal és
kifejezett követelménydöntéssel kerülhet e lapra; gyenge implementáció miatt
nem lazítható. Mérési módszer és minimum lefedés az élő futások előtt rögzítendő.

## Független validátor, capture és archiválás

A GOLDEN validátor a főskilltől külön offline fogyasztó legyen a meglévő
MCAP/DIAG/replay infrastruktúrában; nem második executive. Eredeti evidence-ből
számoljon, ne a főskill számlálóit vagy PASS-jelzéseit fogadja el. Kimenete
kritériumonként verdict, mért érték/küszöb, run/source/config azonosság,
MCAP/hash/üzenet-időablak, coverage/hiány és külső megfigyelés hivatkozása.
A robot saját szóbeli összegzése képesség, nem minősítés.

Az 5 Hz FULL a jelenlegi mintavett állapot/Core-határt jelenti; szükséges az
összes releváns döntés, tervrevízió, skillátmenet, cancel, közlés és memóriahatás
eseménynyoma is, a két snapshot között befejeződő műveletekével együtt. K03-hoz
natív frekvenciájú referencia/kimenet/mérés és eredeti időillesztés kell. Ezt
célzott passzív adattal egészítsd ki; ne cseréld a GOLDEN 5 Hz igényt egyszerűen
50 Hz teljes dumpre. A mintavett Core MATCH nem a teljes kogníció, ROS/vision,
MCU vagy fizikai mozgás replayje; minden érintett lezárt határt külön deklarálj.

A jelenlegi writer tömörítetlen MCAP-ot készít. A legkisebb megoldás lehet
lezárt eredeti MCAP **veszteségmentes Zstandard archiválása**, majd byte-azonos
visszaállításból verify/replay; natív zstd chunk csak indokolt teljes költség
esetén kell. Az eredeti forrás és hash megmarad, törlés/átírás nincs.
Az archívumhoz forrás-/archívhash, méret, round-trip/verify/replay eredmény kell;
a telepített decoder/archiváló támogatását ellenőrizni kell. Az automatikus
összegzés/archiválás passzív, bounded offline munka legyen, hardver-release után.

**A veszteségmentes archívum nem capture-teljesség.** Túlterhelés vagy diskhiba
esetén a recorder veszít adatot, a robot/recovery/cleanup továbbhalad; a hiány
jelzett, az érintett K13 NOT PROVEN vagy bizonyított sértésnél FAIL. A K01
nulla technikai beavatkozása nem teheti a diagnosztikát futási előfeltétellé.

Motormentes negatív esetként legalább STOP/cancel/preempt, worker-/ownerhalál,
lease/watchdog, stale/invalid/epochváltó szenzor/cél, késői completion,
lokalizációvesztés, céleltűnés, resource-konfliktus és capture/storage-túlterhelés
legyen az érintett aktív határon ellenőrizve. Kritikus hibát élő mozgással nem
kell provokálni. A meglévő system_validation részleges; önmagában nem GOLDEN oracle.

## Következő session és végső élő futtatás

Az új fejlesztő kezdőutasítása:

> Olvasd az AGENTS.md-t, a robotalkotmányt és ezt az egyetlen GOLDEN roadmapet.
> Őrizd meg a working tree módosításait és az elfogadott RC/FP, M1–M3 működést.
> Az S0 szűk eltérésellenőrzése után implementáld S1-et, majd a függőségek szerint
> a következő szeleteket. Ne állj meg auditnál vagy új tervnél. Pontos API- és
> ownership-döntést az aktív forrásból hozz; ne építs párhuzamos ownert.
> Végezd el az engedélyezett motormentes fejlesztést és célzott teszt/sim/replayt.
> Fizikai engedély hiányában az élő indításra kész eredményig juss el; a szükséges
> mozgási próbához annak konkrét keretét add át. A teljes fejlesztés csak minden
> K01–K15 PASS után zárható. Commit/push külön kérés nélkül nincs.

Meglévő motormentes eszközök; a szimuláció a telepített ROS-prefixeket igényli,
nincs fizikai fallback:

```bash
git status --short
./r sim doctor
./r sim simulate --scenario patrol_greet --drive-model pico --skill patrol_greet --output tmp/golden_s1_EGYEDI
./r test
# Közös command/safety/composition változás után:
./r test release
# Már meglévő, lezárt eredeti evidence; mindig konkrét fájllal:
./r mcap verify CAPTURE.mcap
./r diag motion_performance CAPTURE.mcap --json --no-save
python3 -m v3.replay replay --help
```

A `patrol_greet` rövidített meglévő baseline-scenario, nem HYPERACTIVE-validáció.
A célzott tesztek kiindulói: [skill lifecycle](../../tests/packs/feature/test_skill_runtime_lifecycle.py),
[resource release](../../tests/packs/feature/test_runtime_resource_release.py),
[taskgráf](../../tests/packs/feature/test_brain_task_graph.py),
[lokális végrehajtás](../../tests/packs/feature/test_local_task_execution.py),
[virtuális skill-session](../../tests/packs/feature/test_navigation_skill_session.py),
[mintavett replay](../../tests/packs/deep/test_sampled_core_replay.py).
Ezeket a változás scope-ja alapján válaszd, eredményeiket ne örököld PASS-ként.

A végső élő út **előkészítési szerződése**, még nem létező GOLDEN CLI:

1. S6 végén legyen konkrét ellenőrzött boot/deploy/letiltási és STOP-parancs,
   független validator/archiváló parancs, rögzített mérési definíció és elérhető
   artifact-cél. A fejlesztő ezeket ugyanitt frissítse a tényleges implementációra;
   A `hyperactive_life` S1 skill már létezik; teljes boot/GOLDEN CLI és
   `golden validate` még nincs. Az S1 journal-értékelő nem helyettesíti ezeket.
2. Külön fizikai engedély rögzítse a három 300 s próbát, a területet, emberi
   jelenlétet, STOP lehetőségét és a szükséges kontrollméréseket. Mozgásos autostart
   telepítése/engedélyezése vagy rebootja csak e keretben történhet.
3. Három változó környezetet készíts elő valódi lehetőségekkel: legalább három
   cél, ember, három felismerhető/két vizsgálható tárgy és biztonságos változás.
   A főskill ne kapjon lépéssorrendet, pontgyűjtő scriptet vagy validator-visszacsatolást.
   A kezdőmemóriát és a futások közti restart/kontrollpróbát azonosítsd.
4. Bekapcsolás után ne legyen kézi runtime-start, javítás vagy technikai segítség.
   A mérő a teljes boot/önellenőrzés és 300 s ablak evidence-ét gyűjtse 5 Hz FULL
   és szükséges natív adatok mellett. Emberi interakció megengedett inger;
   indokolatlan technikai beavatkozás K01-hiba. Veszély/STOP elsőbbséget élvez.
5. STOP és hardver-release után külön történjen final capture-integrity/verify,
   deklarált replay, lossless archívum/round-trip és független K01–K15 értékelés.
   Minden futás és kontrolleset kapjon konkrét evidence-et e lap mátrixában.
   Hiányzó inger/mérés NOT PROVEN; sikertelen próbát őrizz meg, javítás után
   csak az érintett ellenőrzést és szükséges minősítő futásokat ismételd.

**A végpont a HYPERACTIVE LIFE által megvalósított, bizonyítottan működő,
önálló, életszerű robot.** Sem kész refaktor, sem zöld teszt, sikeres worker vagy
szimuláció, sem három pusztán végigfutott időablak nem helyettesíti a teljes PASS-t.
