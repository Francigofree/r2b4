# HOME térképi tárgycél és célzott élő kontroll — 2027-01-02

[Aktív HOME-roadmap](../HOME_KEPESSEGEK.md#térképalapú-interakciók--a-h1-mh2h3h4h5-folytatása).
A 13:59-es humán elfogadású HOME GOLDEN alap változatlan.

## Szoftveres szelet

A SpatialService a már minősített, azonos RUN_MAP álló landmarkot friss
lokalizáció mellett kameratrack nélkül is felajánlja. A mentett térképes út
megmarad; a helytanítást minősítő `qualified` flag nem tágult. A látogatás
landmarkazonosító szerint választ, a friss track kiegészítő bizonyíték. Az
újrahasznált trackazonosító nem nyomja el a mentett célt; az újraészlelési siker
az ObjectMemory friss canonical társítását, új képet és range-et igényel.
Lépéshatáron a hiányos kontextus legfeljebb 3 s-os várakozás; konkrét scope- és
helyváltozás külön érvénytelenítés. A futó navigáció minősítése az eddigi
ownerben marad, új parancs vagy motorengedély nem származik a várakozásból.

A hint nélküli globális relokalizáló projektgyökere már explicit supervisor-
argumentum, nem a `/dev/shm/.../slam_status.json` szülőkönyvtárából képződik.
Ez a belépési hiba javítása, nem fizikai relokalizációs elfogadás.

## A 19:55-ös eredeti késés szűk bontása

Forrás: [eredeti MCAP](../../runtime/captures/v3_20270101_195538_37837_capture.mcap),
SHA-256 `868d36a36f944bda9230312b90b6337b5dc6054803d9f7590bcfb67644536c0f`.
A meglévő activity/DIAG nézetet az eredeti interface-eseményekkel és natív
`CommandIngressTiming` adatokkal ellenőriztem. Az alábbiak host-monotonic
határok ugyanabban a rögzített clock epochban; nem fizikai reakcióidők.

| Intervallum | Első H2 próbálkozás | Második H2 próbálkozás |
| --- | ---: | ---: |
| Kiválasztás → `motion.prepare` kérés | 313,511 ms | 203,025 ms |
| `motion.prepare` kérés → eredmény | 144,311 ms | 78,482 ms |
| Előkészítés eredménye → behavior kezdés | 781,876 ms | 39,796 ms |
| `v3.command.navigate` kérés → interface-eredmény | 3045,901 ms | 10354,233 ms |
| Navigate-kérés → FAILED behavior mérési idő | 3027,208 ms | 10297,130 ms |

Eredeti interface-hivatkozások: `msg-000000003168`, `003180`, `003321`,
`003492`, illetve `007382`, `007388`, `007399`, `007894` (mind a
`msg-000000` előtaggal). A roadmap 10,216 s értéke ezekkel a konkrét
határokkal nem reprodukálható; külön időszakasz-definíció nélkül nem keverhető
az itt mért 10,297/10,354 s értékekkel.

A második próbánál a `msg-000000007746` NAVIGATE-mintában a 471-es mailbox
revízió kiadása és natív olvasása között 9,805 ms volt. Az előző, 470-es
publikáció előkészítése 10,197 s-mal a host navigate-kérés után kezdődött;
az előkészítés→kiadás 1,289 ms, kiadás→publikáció-visszatérés 0,370 ms.
Az előző publikáció payloadja/commandazonossága külön nincs megőrizve, ezért
ezt nem nevezem bizonyított első pozitív parancsnak. Az első próbálkozásban
nem maradt NAVIGATE tickminta. Az 5 Hz mintákból a hiányzó köztes tickek és
az első ACK pontos ideje nem rekonstruálható.

A processz indítási időpontja és a teljes host belső út nincs rögzítve;
a régi `/tmp/r2b4-command.*.log` fájlok már nem hozzáférhetők. A spawn,
import/config és várakozás részköltsége ezért **NOT PROVEN**. A PID47465
cleanup-eltérés konkrét folyamata és a korábbi heartbeat/STOP-confirmation
FAIL gyökéroka is nyitott. TTL/watchdog nem változott; Nav2 tervezési hibát
nem következtetek a célvesztésből. A kivonatok:
[interface](../../tmp/home_map_interaction_20270102/latency_events.json),
[natív határok](../../tmp/home_map_interaction_20270102/latency_native.json).

## Élő kontroll és bizonyítási korlát

A felhasználó ebben a feladatban engedélyezte a mozgást. Indulás előtt friss,
fault nélküli canonical STOP, tiltott hajtás és nulla kimenetek igazolódtak.
Az első 10°-os `turn_by` a `NAV2_SUCCESS_UNCONFIRMED / ACTUATION_REVOKED`
átmenetet SAFETY_STOP hibának vette. A véges host-wait és a behavior most ugyanazt
az explicit natív HOLD-értelmezést használja. Az eredeti mission, a határidő,
a progress-watchdog és a valódi biztonsági STOP megmarad; HOLD nem siker.

Az első [capture](../../runtime/captures/v3_20270102_003519_6163_capture.mcap)
SHA-256 értéke `185e0060d9389303abc640151ec22db80d0bb736f0c856b1047333d86c601860`.
A javítás utáni [capture](../../runtime/captures/v3_20270102_003913_7468_capture.mcap)
a külső 25 s-os felügyeleti határidővel megszakított kontrollt és a következő,
45 s-os külső kerettel végzett próbát is tartalmazza. A mozgás saját 15 s-os
határideje változatlan maradt. A második capture SHA-256 értéke
`a6ebbebfcf48707f1d306a2d8d024c48025b82fb5c87ee618eaa3cbc695d4750`.
Mindkét eredeti MCAP Scanner-integritása COMPLETE, jelzett szerkezeti hiba
nélkül; ez nem eseményteljességi vagy fizikai elfogadás.

Az utóbbi `c346ae29ae93425eb7f4c2089edb94ab` futás **FAIL / TIMEOUT**:
a becsült elfordulás 7,37° a kért 10° helyett, a maradó 2,63° meghaladja az
1°-os elfogadási határt; a natív állapot NAV2_SUCCESS_UNCONFIRMED maradt.
A host helyesen nem állított sikert, és az eredeti határidő után STOP-ot kért.
A friss STOP-visszaigazolás és fault nélküli nulla kimenet megmaradt.
[Terminális eredmények](../../tmp/home_map_interaction_20270102/live_turns_after_fix.json).
Újabb mozgást és HOME tárgypróbát nem indítottam: a natív terminális
iránykonvergencia pontos oka még nyitott. A TMP0 két sikeres indulás/megállás
elfogadása **FAIL**, a TMP2 kamera nélküli tárgylátogatás fizikai elfogadása
**NOT PROVEN**. A TMP1 teljes kikapcsolásos visszakeresés, TMP3 bounded
keresés és a H2 fizikai siker sem kapott új PASS-t.

## Célzott ellenőrzés

- A finite-navigation és HOME admission regresszió **65 PASS**:
  [log](../../tmp/home_map_interaction_20270102/hold_fix.log). Natív HOLD-ból
  ugyanaz a parancs folytatódhat; tartós HOLD lejár, valódi safety STOP
  megszakít. Kamerakiesés és tracker-csere után sikerhez friss, ugyanahhoz a
  landmarkhoz kötött újraészlelés kell; hiányzó tárgy nem ad hamis sikert.
- A tárgymemória, RUN_MAP/saved-map határok és SLAM supervisor célzott
  ellenőrzése **37 PASS**: [log](../../tmp/home_map_interaction_20270102/memory_map_final.log).
  A megőrzött SDK/worker journal saját helyi választási replayje is MATCH;
  ez nem natív navigációs vagy fizikai replay.
- `./r test`: **24 PASS**, [log](../../tmp/home_map_interaction_20270102/gate_final.log).
- `./r test release`: **35 PASS**, [log](../../tmp/home_map_interaction_20270102/release_final.log).

A szoftveres eredmények saját határukon érvényesek; a 13:59-es GOLDEN-t és
a korábbi mérési verdictöket nem írják át. Az agent nem végzett commitot vagy
push-t; a session közben kívülről érkezett két HEAD-frissítést megőrizte.

## Folytatás: natív terminális kapu és TMP3

Ugyanannak a `c346ae29ae93425eb7f4c2089edb94ab` futásnak az eredeti
MCAP-jában a `msg-000000004750` natív minta 23,676° térképi yaw-t mutatott
a kért 23,352° mellett, miközben az odometriai szögsebesség −0,434 rad/s
volt. A `msg-000000004756` már natív action `SUCCEEDED` eredményt közölt,
19,621° natív pózzal. Ez konkrét, forgás közbeni idő előtti lezárás;
a host helyesen nem fogadta el véges érkezésnek. A szűk kivonat az
[eredeti határokat](../../tmp/home_terminal_yaw_20270102/original_boundary.json)
őrzi; a host/global és local póz külön mérési mező.

A konfiguráció a karbantartott natív `StoppedGoalChecker` plugint használja,
0,01 m/s transzlációs és 0,02 rad/s forgási megállási küszöbbel. Ez a
[Jazzy implementációban](https://api.nav2.org/nav2-jazzy/html/stopped__goal__checker_8cpp_source.html)
a pózkapu mellé mért sebességkaput ad. A bridge továbbra is a mission saját
szűkített XY/yaw-toleranciáit állítja be; a határidő és progress-watchdog
változatlan. Az installált ROS pluginon, motormentesen végzett C++ kontroll
a forgás közbeni áthaladást és a transzlációt elutasította, álló helyes pózt
elfogadott, álló hibás yaw-t elutasított. A célzott navigációs regresszió
94 PASS, a natív plugin kontroll 1 PASS:
[navigáció](../../tmp/home_terminal_yaw_20270102/native_arrival_tests.log),
[natív kapu](../../tmp/home_terminal_yaw_20270102/native_checker_final.log).
Ez a natív terminális döntés szoftveres javítása; fizikai konvergencia még
NOT PROVEN.

Az engedélyezett új élő kontroll indítása még mozgás előtt meghiúsult:
`PicoDriveProcess` inicializálás → `ProtocolFault:request response timeout;
shutdown STOP acknowledged=False`. A natív peripheral owner kilépett,
a runtime nem lett kész. Új mozgáskérés nem történt, a `./r x` és az utána
végzett `./r s` hostoldalon STOPPED állapotot adott. Ez nem igazolja a hiányzó
Pico STOP-ACK-t. Az [indítási log](../../tmp/home_terminal_yaw_20270102/live_start.log)
és a [startup capture](../../runtime/captures/v3_20270102_005638_10870_capture.mcap)
megmaradt. Automatikus újracsatlakoztatás/rearm nem történt; az új élő próba
a hardver állapotának tisztázását és ellenőrzött új sessiont igényel.

A motormentesen folytatott TMP3 a meglévő `visit_object.Task` v5 inspect
node-jában az új LVL1 `inspect_object` eljárást hívja. Egyetlen 30 s-os
keretben 1,2 s első megfigyelés, legfeljebb 3 s célfenntartás, majd maximum
két kis fordulás (+15°, −30°, egyenként legfeljebb 8 s, 0,25 rad/s cap)
és új megfigyelés történhet. Nincs új LVL2 invokáció vagy cursor.
Az eljárás a Spatial/ObjectMemory canonical landmark-asszociációját kérdezi;
a keresési jelölt még nem látogatási siker.

Az opcionális, generikus repository `Task.receipt` a tényleges host
capability-kezdést és visszatérést ugyanahhoz az aktív run/activityhez köti.
Fordulás közben nincs inspection-elfogadás; csak igazolt `COMPLETED` után
nyílik új host-monotonic képi/range-határ. A Task a független
`inspection_evidence` és `ObjectMemory.visit_target` alapján dönt a
megnevezés előtt. A nézőpontok eredeti határai a meglévő eredményevidence-ben
maradnak. Nem-találat `UNCONFIRMED`; szenzorhiba, bizonyítatlan megfigyelés és
be nem fejezett fordulás külön ok. A sikertelen keresés nem ír új
„utolsó látás” időt vagy bizonyított üres területet a landmarkra.

A végső HOME/keresési/memória-csomag **52 PASS**:
[log](../../tmp/home_terminal_yaw_20270102/tmp3_final.log). Ebben az új keresési
SDK-kontrollok 8 esete az első és második alternatív nézőpontból canonical
új trackhez visszatérést, bounded nem-találatot, fordulás és megfigyelés
közbeni STOP-ot, régi kép/range elutasítását és aktív véges fordulás alatti
abszolút határidő STOP-ját ellenőrizte. A késői natív visszatérés nem indított
új részskillt és nem mentett látogatást. A megőrzött SDK journalok lezárt helyi
választási replayje MATCH; ez nem natív mozgásreplay vagy fizikai minősítés.
A közös SDK/alapskill határ **31 PASS**:
[log](../../tmp/home_terminal_yaw_20270102/tmp3_sdk.log).
Az új host-/receipt-határ és a katalógus kötelező végső ellenőrzése:
`./r test` **24 PASS**, `./r test release` **35 PASS**:
[gate](../../tmp/home_terminal_yaw_20270102/gate_final.log),
[release](../../tmp/home_terminal_yaw_20270102/release_final.log).
TMP0 korábbi fizikai FAIL és TMP2/TMP3 fizikai NOT PROVEN marad;
a humán elfogadású GOLDEN alapot ez nem minősíti át.

## A 11:02–11:08-kor indított négy élő teszt utáni javítás

Mind a négy eredeti MCAP strukturális integritása COMPLETE. Ez nem igazolja
a host-események teljességét; az első futás 1629 eldobott host-eseményt jelzett.
Az időpontok Europe/Budapest szerintiek, a számszerű határok az eredeti
monotonic mérési idők.

| Capture kezdete | Bizonyított eredmény / hiba |
| --- | --- |
| [11:02:34](../../runtime/captures/v3_20270102_110234_2960_capture.mcap) | Megközelítés és újraészlelés sikeres. A név/completion után a futás TimeoutErrorral FAILED. Az eredeti archívumban egy látogatás COMPLETED, a hang TTS-hibás, ezért announced=0. |
| [11:06:27](../../runtime/captures/v3_20270102_110627_2960_capture.mcap) | A friss cél 14,8 ms alatt eltűnik a Spatial indexből; map/runtime/odometry változás nincs. PLACE_LOCATION_UNQUALIFIED, majd LIFE_BLOCKED_OUTCOME_UNPROVEN. |
| [11:07:48](../../runtime/captures/v3_20270102_110748_2960_capture.mcap) | Az ObjectMemory új mérésből MOVING-ra minősíti a landmarkot. A megközelítés helyesen megáll, de ezt a base tévesen map-scope hibának címkézi, ezért a teljes HOME is FAILED. Ez owner-minősítés, nem független fizikai tárgymozgásmérés. |
| [11:08:24](../../runtime/captures/v3_20270102_110824_2051_capture.mcap) | Friss Nav2 STALE válaszok; a konvertált scan/odom/TF idők boot előttiek. Nem indul controller/action, 804 mintavett tickben enabled=false; REQUESTED_EXECUTION_UNPROVEN. Tárgylátogatásig nem jut el. |

A második capture `msg-000000000976` queryje még FRESH/LIKELY STATIONARY
célt tartalmaz, `msg-000000000978` már üres. A kiszorítási számláló
603345→603360. A `SpatialService.sync_world` a kisebb derived indexből már
kiszorított, változatlan World-tényeket minden más robotfrissítésnél
újraimportálta. A javítás a World meglévő per-fact revízióját követi, bounded
aktuális forráskészlettel; cold/restore snapshotot elfogadási revízió szerint
dolgoz fel. Új mérés és elfogadott konfliktus továbbra is átjut, scope/TTL
nem lazult. Az eredeti kvótákon tíz független robotupdate mellett
**715 helyett 1 kiszorítás**, megmaradó friss cél:
[eredeti határok](../../tmp/home_live_1102_20270102/middle/findings.json),
[reprodukció](../../tmp/home_live_1102_20270102/middle/retention_regression.json).

A harmadik capture `msg-000000001757` owner-eredménye MOVING, a következő
query OBJECT_MOVING/STALE. A behavior most a meglévő
`OBJECT_TARGET_UNAVAILABLE` eredménnyel zár. Ebből csak friss, ugyanazon
generációjú canonical STOP után lehet a HOME munkáját folytatni; a régi
tárgyhelyre nem indul új parancs, siker és látogatási megjegyzés nem születik.

A negyedik capture `msg-000000000809` mintájában az odometriai callback
53,153599188 s, a DDS-küldés 53,145186447 s, a konvertált mérés
−13,803051697 s. A lifecycle friss ACTIVE; a guidance saját érvényességi ideje
nem járt le. A bridge a lehetetlen, boot előtti scan/odom-időt most
`NAV2_SENSOR_CLOCK_DOMAIN_INVALID` hibával lezárja az ismétlődő stale HOLD
helyett. A mintát nem időzíti át. A meglévő observation megőrzi a Nav2 és SLAM
ROS-offsetjét, az eredeti ROS-mérést és a callback falióráját is.
A konkrét offsetpár a régi capture-ből hiányzik; a külső óraváltozás oka és
a fizikai helyreállás **NOT PROVEN**:
[natív bizonyíték](../../tmp/home_live_1102_20270102/fourth/summary.json).

Az első futásnál az eredeti SQLite-események alapján a Task.remember és a
persist utáni life:experience-határ között **35,451681577 s** telt el,
meghaladva a 35 s SDK-kéréskeretet. A 310,640502543 s terminal már egy
COMPLETED tervet/látogatást és ABORTED/FAILED futást tartalmaz. A határ
World/Spatial szinkront, storage-/Brain-lock várást és tartós I/O-t is
tartalmazhat; konkrét fsync-stall vagy deadlock nem bizonyított. A reprodukált
retention-terhelés javítása után új mérés kell; külön storage-mechanizmus és
timeoutemelés nem történt:
[archívum és journal határai](../../tmp/home_live_1102_20270102/storage/findings.json).

### Friss sessionben végzett 10°-os kontroll és a natív progress javítása

Az engedélyezett kontroll eredeti forrása
[`v3_20270102_112958_6134_capture.mcap`](../../runtime/captures/v3_20270102_112958_6134_capture.mcap),
SHA-256 `50867f7c5140e47a398cc127b7460d6ca2fe1ea292d509375813af639ec38fdc`,
strukturális integritása COMPLETE. A két induló ROS-offset eltérése
**1,685 µs**, a scan/odom/TF friss és a lifecycle ACTIVE. Ez az új session
időillesztését igazolja, a régi boot időeltérésének okát nem.

A `turn_by(10°, timeout_s=15, max_omega_rad_s=0.25)` eredménye **FAIL**:
9,119 s után SAFETY_STOP. A véges művelet terminális mintájában a lokális
becsült elfordulás 12,168°, a maradó irányhiba −2,168°. A friss canonical STOP
visszaigazolt; a runtime az
explicit `runtime stop` után STOPPED. Az eredeti receiptlánc:

- 1063,330806628 s: natív controller `Failed to make progress`.
- 81,129 µs-mal később explicit nulla sebességű, még ACTIVE guidance.
- 1063,373134631 s: `ZERO_VELOCITY` → motion revocation → `ACTUATION_REVOKED`.
- Ezt követi a finite SAFETY_STOP és a canonical cancel; a cancel következmény.

A nulla parancsnál még 157,8 ms érvényesség maradt, a szenzorok és a lifecycle
frissek voltak. A natív `SimpleProgressChecker` 10 cm / 8 s feltétele a
helyben fordulás alatt nem teljesült. A STOP/revokáció módosítása helyett a
telepített [natív PoseProgressChecker](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/controller_server/controller_server_plugins/pose_progress_checker/)
veszi át a progress ellenőrzését. Kizárólag explicit célirányszögű NAVIGATE-nél
0,05 rad elfordulás is progress. A következő EXPLORE vagy irányszög nélküli
NAVIGATE ugyanabban a meglévő dispatch előtti atomikus paraméterkérésben
visszaállítja a 2π szögküszöböt; a natív legrövidebb szögtávolság ezt sosem
éri el. A szobabejárás transzlációs feltétele és a 8 s keret megmarad.
A mission határideje, a StoppedGoalChecker, a frissesség és a végső safety
változatlan. A cél körüli lengés és a fizikai célba állás továbbra is nyitott.

[Forrásazonosított receiptlánc](../../tmp/home_live_1102_20270102/new_control/summary.json),
[SDK-kontroll és STOP](../../tmp/home_live_1102_20270102/live_control.json).

A retention-/tárgykimenet-/időalapjavítás után **171 célzott teszt PASS**
(40 térindex/idő/diagnosztika, 63 HOME/memória, 68 Nav2/szenzor/követés).
A progress-beállítás után **53 navigációs regressziós teszt és 1 natív
pluginteszt PASS**. A ténylegesen telepített plugin az aktív YAML-lal és
szintetikus ROS-clockkal igazolta a fordulási progresszt, az állás/kis szögzaj
8 s utáni hibáját, a transzlációs progresszt és az EXPLORE visszaállítását.
A végső `./r test`: **24 PASS**, `./r test release`: **35 PASS**;
`git diff --check`: PASS. A HOME-ellenőrzés az érintett döntési journal
replayjét, a release a zárt natív vezérlési lánc replayjét is tartalmazta;
ezek motormentes határok, nem a hiányzó fizikai minősítés helyettesítői.
A progress-javítás után új élő próbát nem futtattunk. TMP0 kontroll **FAIL**,
TMP2/TMP3 fizikai elfogadás **NOT PROVEN**; a humán elfogadású GOLDEN alap
változatlan.
