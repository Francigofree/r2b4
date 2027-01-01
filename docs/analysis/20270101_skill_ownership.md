# HOME — funkcionális skill-ownership

2027-01-01. [Aktív roadmap](../HOME_KEPESSEGEK.md) ·
[SDK](../ROBOT_SDK_AND_SKILLS.md).

## Source-first megállapítás és átvezetés

A production út: `robot_skills/*.run` → SDK/socket →
`RobotRuntime._life_action` → közös `LifeExecution` → Brain goal-API.
A Brain `GoalSnapshot.task_graph/current_node_id` marad az egyetlen terv/cursor;
a SkillRuntime egy workerinvokációja és a BehaviorSystem meglévő cleanupja marad.
A kiinduló `visit_object`/`meet_person` csak `run_life(home=True, ...)` wrapper
volt. A planner írta a receptet, a LifePolicy kezelte annak részállapotát,
nyers adatminősítését és szemantikus eredményét. A LifeExecutionbe egyszerűen
áthelyezett teljes policy ezért még nem teljesítette az ownership-célt.

| Felelősség | Aktív gazda |
| --- | --- |
| Tárgylátogatás receptje, lépésparaméterei, approach/inspection/audio összerendelése, látogatási eredmény és önálló futásának passzív fotóigénye | `robot_skills.visit_object` |
| Személytalálkozás receptje, hangforduló állapota és job-kötése, visszakérdezést végző LVL1 hívása, lezáró szöveg | `robot_skills.meet_person.Task` |
| HOME prioritás, rövid emberi figyelem, tárgykeresés, opcionális közlés, fotók, futásriport és visszatérés | `robot_skills.home_life.Program` |
| LIFE lehetőségválasztás, viewpoint-recept, beszéd és autonóm helymegjegyzési döntés | `robot_skills.hyperactive_life.Program` |
| Policy-felügyelet, készültség és folytatás kiválasztása, programdelegáció | `LifePolicy` |
| Invokáció-/activity-fence, dispatch, kétfázisú cancel/STOP/yield, completion commit | `LifeExecution` |
| Goal, változatlan egyetlen TaskGraph cursor, preempt/generáció | Brain |
| Receptkérés a deklarált ownertől, nyelvi szándék és paraméterek feloldása | Planner |
| Natív mérés frissessége/provenance | `measurements` |
| Kép-/range-minősítés, új inspection-evidence | `object_observation` |
| Stabilitás, landmark-asszociáció, scope/helyváltozás és inspection-hely | ObjectMemory / SpatialService |
| Személyforrás, friss vagy megtartott track, beszélgetési nézőpont, tartós identitás | `person_interaction` / PersonIdentity |
| Behavior-eredmény, elfogadható akadályozottság és canonical STOP bizonyítéka | BehaviorSystem / resident status |

A korábbi nyelvi search→follow→return és house-search gráfépítés a meglévő
`person_skills` képességmodulhoz, a navigációs recovery-recept a meglévő
`spatial_navigation` ownerhez került. A Planner a nyelvi feltételt/slotokat
oldja fel. A Brain személyreferencia-minősítését a PersonIdentity modul
végzi; a Brain a hibát a saját generikus goal-életciklusán alkalmazza.
Az alacsony szintű kanonikus műveletek admission-/constraint-ellenőrzése
továbbra is szükséges, nem funkcionális feladatrecept.

## Bővítési szerződés

**Új funkcionális skillhez nem kerülhet skillnév-, node-név- vagy feladatfázis
szerinti ág a LifeExecution, LifePolicy, Brain, Planner vagy RobotRuntime kódjába.**
Az új repository skill a saját forrását és a katalógusbeli deklarációját adja.
Autonóm kiválasztásának/prioritásának megadása az érintett LVL3 feladata.

Az önálló LVL2 belépő `await robot.skill.task(name, parameters, timeout_s=...)`.
Ez ugyanazt a repository-receptet használja, mint a HOME-ba ágyazott futás;
nem indít HOME-riportot, kezdőpóz-felvételt vagy hazatérést. A `Task` saját
`request/recipe/bind/execute_step/complete` szerződéssel rendelkezik. A hookok
nem kapnak Brain-, policy- vagy executive-példányt: csak a meglévő capability
ownereket, a saját állapotukat és a kötött eredményt. A `request/recipe/bind`
deklaratív, eszközhatást nem indít.

A `basic.json` `task_recipe` / `autonomy_program` mezője deklarálja a hoston
használható repository-ownert. A user skill felfedezése továbbra is AST-only;
tetszőleges user source nem importálódik a hostba. A katalógus és a betöltött
ownerek eredeti source-hashe mozgás-előkészítés előtt ellenőrzött. A worker
csak az activityhez rögzített source-hashű recipe-t használhatja.

Az LVL2 JSON-részállapot a meglévő goal `life.skill_task` mezőjében él,
`owner + plan_id` kötésben. Nincs saját cursor vagy feladatfázis-regiszter.
Az előzmény-snapshotok másolással változatlanok maradnak. Suspend ugyanazt az
állapotot archiválja; visszaállításkor friss célminősítés kell, régi motorjog
és pending audio nem állítható vissza. A futásnapló általános `skill:run:*`
World-entitás; a HOME-riport a régi `home:run:*` archívumot is olvassa.

A completion sorrendje: owner-receipt minősítése → `COMPLETING` ugyanazon
életciklusban → tartós I/O Brain-/action-lock nélkül → eredeti invokáció és
completion ismételt ellenőrzése → cursor/summary commit. Mentési hiba vagy
közbeni STOP nem léptethet cursort. A STOP/cancel és a motorengedélyezés
kanonikus útja megmarad.
Mentési kivételnél az eredeti pending completion `ABORTED` lesz; a korábbi
STOP-ot késői hiba sem írhatja felül. Normál ablakvég előbb tiltja az új
dispatch-et és STOP-ot kér. A már elfogadott commitra legfeljebb 5 s-ig vár,
csak utána készít riportot; időtúllépés hibával, további munka nélkül zár.
Az abort és a STOP nem vár erre a tárolásra. A HOME visszatérési szakaszát
kizárólag a saját, külön bounded lezárási receptje nyithatja meg.

## Ellenőrzési határ

A `test_skill_task_ownership.py` harmadik, csak fixture-ben létező skillt ad
hozzá forrással és katalógussal; két eltérő paraméterrel, production
SDK/socket/worker útvonalon futtatja, egy goal/cursor mellett, HOME-műveletek
nélkül. Ez a bővítési próba a kötelező release-szcenáriók része.
A további regressziók a változatlan korábbi audio-snapshotot, a késői eredmény
elutasítását, a blokkolt mentés közbeni STOP-ot, a mentési hiba terminális
eredményét és az ablakvég alatti egyszeri completion-commitot ellenőrzik.
A HOME/LIFE regressziók a meglévő feladatokat és lezárt döntési input replayt
védik.

| Ellenőrzés | Eredmény | Forrás |
| --- | --- | --- |
| Új skill, completion/STOP/mentési hiba, HYPERACTIVE gráf és döntési replay | 20 PASS | [recipe_final.log](../../tmp/h2_lvl2_ownership/recipe_final.log) |
| HOME, fél-duplex két ember, név/esemény tartóssága, tárgy, riport, memória | 69 PASS | [home_final2.log](../../tmp/h2_lvl2_ownership/home_final2.log) |
| Aktív PersonIdentity executive, hang, SDK, Brain, Planner és alapskillek | 154 PASS | [central_verified.log](../../tmp/h2_lvl2_ownership/central_verified.log) |
| Kötelező edit gate | 24 PASS | [gate_final.log](../../tmp/h2_lvl2_ownership/gate_final.log) |
| Kötelező release, bővíthetőségi szcenárióval | 35 PASS | [release_final2.log](../../tmp/h2_lvl2_ownership/release_final2.log) |

Az ellenőrzés célzott regresszió, nem teljes `tests/packs` futás.

Ez motormentes architekturális bizonyíték. A 13:59-es humán GOLDEN alap
elfogadása megmarad; az új H2 fizikai találkozás nem válik ettől PASS-szá.
