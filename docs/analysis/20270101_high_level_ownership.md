# Magas szintű ownership és HOME — 2027-01-01

[HOME roadmap](../HOME_KEPESSEGEK.md) · [Publikus rendszer](../PUBLIC_ROBOT_SYSTEM.md) ·
[SDK](../ROBOT_SDK_AND_SKILLS.md)

## Forrásalapú megállapítás és változás

Az induló implementációban a feladatspecifikus beszivárgás **igazolt** volt.
A production út: `RobotInterface(upper_runtime=True)` → `PublicRobotClient` →
`robot_runtime.serve/dispatch` → aktív invokáció. A host saját backendje
`upper_runtime=False`; a program-port a meglévő `PublicRobotStateAdapter`-t
injektálja. A `robot_skills/basic.json` védett katalógusa és a skillforrások
határozzák meg a LVL0–LVL3 kínálatot, a HOME alapablaka továbbra is 300 s.
Nem pusztán a fájlméretből vagy régi dokumentumból következett a probléma.

| Érintett működés | Korábbi felelősségi probléma | Aktív megoldás |
| --- | --- | --- |
| Host `_life_action` | HOME-ágak, kezdőpóz-felvétel, kétszer összeállított spatial/World-kontextus, tervválasztás és eredményértelmezés a dispatcherben. | A host ellenőrzi az invokációt és továbbít a [LifePolicy.request](../../r2b4_orchestration/life_policy.py) felé; kizárólag lineage-et köt és saját mozgási igényt enged el. |
| Host `_home_memory` | A host ismerte a HOME ledgerének sémáját és a tárgystabilitás szakmai feltételét. | Megszűnt. A policy egyetlen `memory_context` útja a World/Spatial/ObjectMemory meglévő nézeteiből épít döntési inputot; nem tart második tárgylistát. |
| Host `_skill_action` | Általános worker-dispatch közé keveredett a HOME-fázis, activity-id, lezárási határidő és visszatérési origin szabálya. | A `LifePolicy.bind_skill_action` alkalmazza a feladatkeretet és a goal saját originjét; a host kezeli a revokálható invokációt, runtime-tulajdont és a meglévő BehaviorSystem/RobotInterface hívását. Ez nem motorengedély. |
| Brain LIFE/HOME-metódusok | A célregiszter és általános gráf-végrehajtó közé kerültek tárgy-, hang-, önellenőrzési és háztartási policy-szabályok. | A meglévő `life_policy.py` tartalmazza a szakmai döntést és az eredeti owner-outcome minősítését. A Brain szűk `policy_transaction/policy_goal/begin_policy_goal/update_policy_goal` API-ja őrzi az egyetlen goalt és cursort. A policy nem írhat terminális lifecycle-t vagy command-identitást. |
| Brain-privát állapot | A host több helyen közvetlenül hívta a `_life_goal`-t és bontotta ki annak belső LIFE-állapotát. | A production hostban nincs `brain._…` hozzáférés; a futás-/activity-szabály a policy nyilvános belépésén marad. |
| Host `_recover_relocation` | A hostban élt a lokalizációvesztés állapota és runtime-újraindítási folyamata is. | A meglévő [localization_recovery](../../r2b4_orchestration/localization_recovery.py) owner birtokolja a triggert és recoveryt. A host generációhoz kötött szándékvisszavonását és a közös operator-tranzakciót használja; régi munkát nem folytat. |
| HOME-riport | A Brain/goal a World ledgerét másolta és magyar szöveget gyártott; a worker külön kezelte a megszólaltatást. | A motormentes LVL1 [report_home_run](../../robot_skills/report_home_run.py) a meglévő `query_world` és opcionális `speak` skillt használja. A policy csak a lezárt munkafázis szemantikus summaryját írja a Worldba. |

A teljes `TaskGraph`, `BehaviorSystem` vagy `SkillRuntime` kiszervezésének
szükségessége **nem igazolódott**. A TaskGraph deklaratív terv; a régi lineáris
bemenet normalizálása és a számított `steps` nézet nem második végrehajtó.
A BehaviorSystem saját robotikai identityt, STOP-ot és utófeltételt ad, a
SkillRuntime a külön interpretert felügyeli. A [life_execution](../../r2b4_orchestration/life_execution.py)
worker ugyanazon SDK/invokációban hajtja végre a kijelölt alsó skillt.
Ezeket a canonical utakat a refaktor megőrizte. Új workflow-nyelv, párhuzamos
executive, tracker, memória, navigációs algoritmus vagy motorauthority nem készült.

## Inaktív forráscsere

A [LoadedSources](../../r2b4_orchestration/host_lifecycle.py) megtartja a betöltött
baseline-t; az eredeti `require_current_sources` nem címkézi át a régi modult.
A `serve` figyeli a ténylegesen betöltött projektsource-okat és a katalógust.
A fájlolvasás nem a fogadó szálon fut; lassú source-I/O alatt is kérhető STOP.
Aktív/pending goal, worker/finalizing, behavior, recovery, publikus demand vagy
nem igazoltan leállt natív kimenet mellett vár. Befagyasztott normál admission
után a poller leállása, új inaktivitás-ellenőrzés és tartós World/Brain/Spatial
checkpoint következik. A checkpoint nem foglalja el a prioritásos STOP-utat.
A végső ellenőrzés és cleanup a canonical operator-tranzakcióval egyeztetett;
csak siker után indul a következő hostprocessz, és a régi kilép. A külön
PID/starttime szükséges: az `ObjectClient.close` aszinkron release-t használ,
a ROS-demand owner pedig PID/starttime alapján prune-ol. Azonos PID-et megőrző
`exec` ezt a fallbackot nem érvényesítené a megszűnő release-szálak után. Hibás checkpointnál nincs
csere; részlegesen hibás cleanup után a régi owner nem nyit újra admissiont.
Az SDK és a szinkron kliens kizárólag explicit, dispatch előtti restart-receiptet
ismétel. Elveszett válasz és alkalmazáshiba nem ismétlődik.

A teszt kimutatta, hogy a Brain üres állapotban is ütemezett előreléptetést,
ami indokolatlanul foglaltnak mutathatta a rendszert. Üres goal és inaktív behavior
esetén ez megszűnt; az önálló aktív behavior felügyelete és hibakori STOP-ja megmaradt.
Az élő, 100 ms-os állapotolvasás mellett az első háttérmonitoros változat
`RESTART_PENDING` állapotban maradt: az idle-ellenőrzés rendszeresen egy épp
elfogadott read után futott. Az admission lezárása most megelőzi a rövid drain-t,
majd a teljes idle-ellenőrzés ismétlődik. Külön regresszió védi a sűrű olvasás
melletti cserét és a source-I/O közben fogadott STOP-ot.

Végső élő, motormentes mérés, sűrű állapotolvasás mellett: forrásmódosításra,
majd az eredeti forrás visszaállítására két hostcsere. PID
**5272 → 9672 → 9700**, instance-id `fb7bd908…` → `84e2a6f1…` → `268b97e2…`;
mind a **60** összevetett tartós szemantikus tény változatlan.
A mozgási runtime előtte/utána leállítva.
**Forráscsere + memóriaőrzés e scope-ban: PASS.**
Végső artifact: `tmp/architecture_20261231/live_restart_final.json`;
a korábbi mérés és a kiéheztetést feltáró próbák külön logjai ugyanott maradtak.
Autostart-enable, deploy vagy reboot e munka részeként nem történt.

## HOME-folytatás és ellenőrzés

A `report_home_run(run_id, announce=False)` egy exact `home:run:ID` entitást
olvas. Lezárt summaryval rendelkező futásról restart és RAM-eviction után is
beszámolhat a meglévő SQLite-eseményarchívumból. A legutolsó ledgerverziót
használja, nem összefűzött régi másolatokat. A summary/ledger darabszámának és a
beszédkézbesítési számlálónak egyeznie kell. Hiányos vagy nem lezárt evidence
explicit hiba. A HRI hiánya nem akadályozza a strukturált riportot.
Ez H3/memóriafunkció; H2 vagy emberhez vitt H4-beszámoló nem készült el vele.

Szoftveres evidence:

- **161 PASS:** HYPERACTIVE policy/memória/perception/replay, HOME emlékből keresés,
  origin/target-admission, STOP/yield, worker/runtime-release, Brain TaskGraph és
  publikus SDK/socket/composition célzott packjai.
- **44 PASS:** Brain lifecycle/dispatcher, relokalizáció és az új riport célzott
  ellenőrzése. A korábbi HOME/riport/katalógus körben a funkcionális tesztek is
  sikeresek; az ott előjött lifecycle-hibákat külön javítás és visszamérés zárta.
- A riport **5 PASS** tesztje lefedi az új folyamatban, RAM-eviction után
  előállított azonos eredményt, a ledgerverziókat, a hiányos/ismeretlen futást,
  a nulla látogatást és a voice hiányát.
- **22 PASS:** végső host-lifecycle tesztek: aktív/pending munka és demand,
  mentési/cleanup-hiba, független natív mozgás a checkpoint alatt, source-I/O
  melletti STOP, sűrű read, egyszeri mutáció és kizárólag biztonságos restart-retry.
- **2 PASS:** MCAP activity-olvasó; a skillből visszatérő riport is megmarad a nézetben.
- **24 PASS:** `./r test`; **34 PASS:** `./r test release`.
  A tesztek szoftveres és lezárt replay-határokat igazolnak, nem fizikai H1-et.

Élő HOME: run **`06fcbbec95e14016a2a1f406c9c7c001`**, 2027-01-01 00:36
(Europe/Budapest), `duration_s=45`, `activity_s=30`, `announce=false`,
`return_to_start=true`, `return_timeout_s=45`.
Az eredeti [MCAP](../../runtime/captures/v3_20270101_003603_5272_capture.mcap)
44723 byte, 11 üzenet, integritás **COMPLETE**; **0 tick / 0 activity**.
A futás előkészítés közben `TRANSPORT_FAILURE:RUNTIME_READY_TIMEOUT` hibával
zárult; a natív állapot BOOTING maradt. A runtime-log végül
`STOP_REQUESTED_BEFORE_START / OUTPUT_NOT_OPENED` eredményt adott.
A forrás szerinti 20 s-os friss-ready várakozás kifutása igazolt;
az indulási késés gyökérokát ez a capture nem bizonyítja. A későbbi
`STATUS_FINALIZATION_INCOMPLETE` megfigyelő-finalizálási jelzés nem bizonyított
indulási gyökérok. Timeout/safety-küszöb nem lett feljebb állítva.
A worker és a saját mozgási runtime lezárt; nincs aktív/pending munka.
**E HOME-futás: FAIL; fizikai H1/visszatérés: NOT PROVEN.**

Ugyanerről a sikertelen futásról az új riport külön, motormentes élő SDK-worker
hívása a hostcserék után is `SUCCEEDED`: `phase=ABORTED`, nulla látogatás, tényszerű magyar szöveg,
`announcement=DISABLED`, natív runtime leállítva. Nem állított kitalált sikert.
Artifactok: `tmp/architecture_20261231/live_home.json`, `live_report.json`,
`live_home_activity/activity.json`; eredeti startup-log:
`/tmp/r2b4-runtime.x6d48vln.log` (ideiglenes, nem tartós bizonyítéktár).

A korábbi GOLDEN funkcionális elfogadás megmarad; a teljes korábbi K01–K15
verdict **NOT PROVEN**. A további konkrét HOME-prioritást a roadmap tartja:
fizikai H1/H1-M/visszatérés, majd H2 és emberhez vitt beszámoló.
