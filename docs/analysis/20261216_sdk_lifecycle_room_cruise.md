# Önálló lifecycle, SDK és Room Cruise skill

2026-12-16. Source-bound implementáció és ellenőrzés. A fizikai robotnak
nem adtunk pozitív mozgásparancsot; ez nem új padlós/golden RC-elfogadás.
Normatív alap: [robotalkotmány](../../ROBOT_ALKOTMANY.md).

## Megvalósított határok

- [SLAM](../../tools/slam_toolbox.py) és [Nav2](../../tools/nav2_planner.py):
  a meglévő service-lock alatt fogyasztói acquire/release és külön kézi
  megtartás. A [közös kis helper](../../tools/ros_service_demand.py) csak a két
  ROS-owner demand-fájlját kezeli; nincs broker, új scheduler vagy daemon.
  Token + service PID/start + consumer PID/start az ownership-határ.
  Idegen/megváltozott ownert régi release nem állít le. Sikertelen utolsó
  shutdown után a lease újrapróbálható. PID újrafelhasználása nem élő igény.
- [Production runtime](../../v3/operator_controller.py): a boot SLAM-inputot
  kér, Nav2-t nem. A navigációs művelet vagy `motion.prepare(navigation=True)`
  indítja a navigációt. Ugyanannak a residentnek az ismételt kérése egyetlen
  demand marad. A guidance-input lezárásáig megtartja; a supervisor a resident
  leállítása után ugyanannak a PID/start párnak az igényét engedi el.
  A kézi `start` a runtime-tól független megtartás, a kézi `stop` élő fogyasztó
  mellett `in_use` eredmény.
- [SDK](../../r2b4_orchestration/robot_sdk.py): a bounded
  [wire contract](../../r2b4_orchestration/robot_protocol.py) külön modul,
  nem importálja a hostot. A [képkliens](../../r2b4_orchestration/vision_client.py)
  és [képtípusok](../../r2b4_orchestration/vision_contracts.py) V3-import nélkül
  használhatók; a régi importutak kompatibilisek. A nagy JPEG továbbra is
  közvetlen producer→kliens adatút. A skill library/runtime/worker külön
  CPythonban, V3 importja nélkül fut.
- [Szemantikus adapter](../../v3/adapters/motion_interface.py):
  `motion.session`, `motion.prepare`, navigate/move_relative/turn_by és
  személyhez tartozó motion műveletek. A session csak erőforrásállapot,
  nem friss szenzor vagy pozitív mozgásengedély.
  [Publikus subsystem adapter](../../r2b4_orchestration/subsystems.py):
  `subsystem.mapping.*` és `subsystem.navigation.*`, meglévő ROS-ownerekkel.
- [RC skill](../../robot_skills/room_cruise.py): a CLI és az önálló helyi
  nyelvi RC-javaslat a mentett source-ot futtatja. A worker saját invocationje
  használja a meglévő host behavior acceptance-et; nincs rekurzív skillindítás.
  A szokásos publikus behavior/legacy explore kérés is saved skillre fordul.
  A kifejezett korábbi session-owner/watchdog/completion szerződés, illetve
  összetett behavior-terv kompatibilitási útja megmarad, nem veszít korlátot.
  A CLI sikerhez véglegesített `SUCCEEDED`, hibamentes cleanup és saját
  `COMPLETED` eredményt kér. Ctrl+C csak a saját run-t vonja vissza.
  Argumentum nélkül/0-val 300 s-os háttérskill indul; a korábbi host behavior
  alapértelmezett korlátja is 300 s volt, ezért a „folyamatos” help félrevezető volt.

A canonical gateway, L12 és Pico pozitív mozgásengedélyezése, a natív
Nav2/RPP, az aktív navigációs konfiguráció és a coverage-algoritmus nem
változott ebben a fejlesztésben. A munka elején meglévő RC-coverage módosítás
megmaradt. Az agent nem készített commitot vagy push-t.

Külső megoldás értékelése: a meglévő ROS lifecycle manager/ownerek maradtak.
A [hivatalos ROS lifecycle-leírás](https://design.ros2.org/articles/node_lifecycle.html)
külön felügyelhető állapotátmeneteket ír le. A fogyasztói igény a meglévő
host service-lock körüli adaptáció; új ROS-controller, state machine könyvtár
vagy második navigációs algoritmus nem indokolt.

## Szoftveres eredmény

- Normál `./r test`: 24 PASS a munka első szakaszában.
- A végső `./r test release`: **34 PASS**, a teljes mandatory gate/scenario
  készlet; nincs új manifestbejegyzés.
- Végső célzott SDK/worker, RC, lifecycle, provider mapping, observer,
  CLI/Brain/planner és STOP tesztkör: **264 PASS**.
- A V3-importot tiltó friss subprocessben a valódi SDK/socket és külön skillworker
  szenzormegfigyelést, szemantikus motion-kérést és STOP-ot továbbított egy
  semleges providernek. Ez nem csak import- vagy mock-call ellenőrzés.
- A saved RC-source a valódi worker/socket/host útvonalon bizonyított duration
  eredményt és saját/idegen runtime cleanupot adott. Külön tesztek ellenőrzik
  a STOP/publikálás versenyét és az egyszeri abszolút virtual watchdogot.

A tágabb opcionális kör tíz régi hibát talált:
`test_skill_motion_simulation.py` nyolc esetében legacy planner/full-Nav2
ütközés vagy hiányzó globális anchor; `test_v3_route_optimization_config.py`
két esetében a Pico nulla host-minimuma és a régi center-spin azonosság.
Ugyanez a **10 FAIL / 14 PASS** reprodukálódott a változatlan `273355b`
forrásból, mérési adatok másolása nélkül készített külön baseline-ban.
Ezek nem a release manifest részei és itt nem változtak.
Napló: `tmp/decentralizacio_baseline_20261216.log`.
Egy ffmpeg packteszt első, párhuzamos körben ENCODING időkorlátba futott;
az elkülönített és a végső teljes célzott körben átment, production javítás nem kellett.

## Natív, motormentes teljes RC skillút

A meglévő szimulátor új `--skill room_cruise` opciója a production public host
`serve`/dispatch/admission kódját használja injektált virtuális providerrel.
A workerben az aktuális mentett source fut. A virtuális intent ugyanazon
záron kap egyszeri határidőt, heartbeatet és canonical STOP-ot; a natív
V3/EKF/SLAM/Nav2/Pico-modell változatlan. Az események meglévő passzív journal
és MCAP-follower útja megmarad. Host close után a terminális queue is leürül;
az evidence hiba a már elvégzett STOP/cleanup eredményét nem változtatja meg.

Végső parancs:

```bash
./r sim simulate --scenario explore --duration-s 12 --drive-model pico \
  --skill room_cruise --output tmp/decentralizacio_rc_sdk_final_20261216
```

| Eredmény | Érték |
| --- | --- |
| Szimuláció | PASS; `physical_output=false` |
| Skill | SUCCEEDED, `finalizing=false`, nincs callback/error |
| Szemantikus eredmény | COMPLETED / REQUESTED_DURATION_REACHED |
| Eredeti execution-intervallum | pontosan 12,000 s |
| Virtuális út | 4,011 m |
| Teljes active ablak | 18,98 s; az admission-várakozás is benne van |
| Ütközés | 0 |
| Legkisebb modell-clearance | 0,239 m |
| Végső canonical STOP / body settling | mindkettő igazolt |
| MCAP / replay | 1211 tick, 50 Hz; MATCH, verify PASS; nincs első divergencia |
| MCAP public evidence | 553 event, benne azonos run/hash skill_started és skill_terminal |
| Terminális skill-event | SUCCEEDED / COMPLETED / cleanup COMPLETED |

Az eredeti artifactok: `tmp/decentralizacio_rc_sdk_final_20261216/run/`
(`capture.mcap`, `result.json`, `replay.json`, `source.json`, scenario és config).
További bounded kivonat: `tmp/decentralizacio_rc_sdk_final_evidence_20261216.json`.
Source manifest: `82ad39382a43497fbae594eaf6e1508eed2c13ab05e93bf0aa84dc159e00aa4e`.
Config ID: `af95ad5c3ca390f0737cb90842b255d50ba6a8418df0ca86427995b3a81d003f`.
Skill source hash: `3219d26e16ff69cf6d755329390623a2ee7d22f8c7faaaf3fabf8895435a7ef7`.

Az első integráció is PASS volt: 12 s execution, 3,891 m, 1117 tick MATCH,
`tmp/decentralizacio_rc_sdk_20261216/run/`. A záráskor még queue-ban lévő
terminális journal-evidence megőrzését ezután javítottuk és újramértük;
a végső futásban az MCAP-ban is ott van a terminális skill-event.

## Élő, mozgás nélküli ellenőrzés

A tétlen publikus host újraindítása után a valódi SDK-n át a `motion.session`
és mindkét subsystem státusza elérhető, a motion/mapping/navigation stopped.
A kezdeti átállásnál egy socket reset után a host explicit újraindítása
helyreállította a kapcsolatot; az új host read-útja működött.
Artifact: `tmp/decentralizacio_live_host_20261216.json`,
`tmp/decentralizacio_live_sdk_20261216.json`.

A valódi SLAM service acquire/release próbája V3 runtime nélkül:
STOPPED → RUNNING → STOPPED, saját consumer és ellenőrzött supervisorazonosság.
Nem nyitott fizikai szenzort és nem adott motorparancsot.
Artifact: `tmp/decentralizacio_live_slam_20261216.json`.

A valódi canonical resident runtime-mal külön, kizárólag STOP/zero-output
startup-próba is futott. `runtime_start(full, 50)` után a SLAM futott, Nav2 még
nem; `prepare_navigation()` után a valódi Nav2 readiness igaz lett. A saját
runtime lezárása után mindkét compute-owner leállt. Tizenegy passzív live
snapshot mellett az **eredeti MCAP mind a 373 tickjében** L12 STOP,
`enabled=false`, bal/jobb output 0 volt. Az első 83 tickben
`CRITICAL_DEVICE_DEGRADED`, utána 290 tickben `NOT_ACTIVE` látszott; ez nem
hibamentes boot vagy minden tickben kész szenzorállapot állítása.
A capture final PASS; a teljes natív replay MATCH, verify PASS.

Eredeti mérés:
`runtime/captures/v3_20261216_094607_10560_capture.mcap`.
Bounded eredmények: `tmp/decentralizacio_zero_output_live_20261216.json`,
`tmp/decentralizacio_zero_output_live_replay_20261216.json`.
Ez a valós startup, a külön Nav2-aktiválás és a shutdown bizonyítéka;
fizikai mozgás nem történt.

## Bizonyítási határ és fennmaradó feladat

A production provider továbbra is V3. A szimulátor virtuális sessionadaptere
nem helyettesíti a szenzorminőség vagy fizikai mozgás elfogadását.
A valós startupot a fenti, külön zero-output futás ellenőrizte.
A replay a lezárt natív tickeket futtatja újra, nem a Python skillt vagy a
ROS-algoritmusokat. A modellben 194 tick lépte át a 20 ms-os számítási keretet;
a PASS nem realtime-teljesítménygarancia vagy CPU/RSS A–B mérés.

Az összetett régi behavior-tervek és hardverdiagnosztikai skillek továbbra
is providerhez kötöttek. A safetyhez szükséges fizikai szenzor/drive portok
jelenlegi lifecycle-ownere a motion runtime; teljes hardver-daemon kiváltás
nem történt. Abrupt supervisor-SIGKILL után a megmaradt compute-owner és stale
fogyasztó automatikus, azonnali takarítása nem bizonyított: a következő
lifecycle-művelet kezeli, új watchdog-daemon nélkül.

Nincs új fizikai RC/FP elfogadás; a golden referencia és az FP korábban
feltárt costmap-korlátja külön marad. Következő fizikai kapu a mentett RC skill
véges, külön engedélyezett padlós próbája a megtartott golden környezetében.
