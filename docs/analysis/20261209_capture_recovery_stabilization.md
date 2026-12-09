# Capture-független recovery és Room Cruise stabilizáció — 2026-12-09

A [decentralizációs terv](../DECENTRALIZACIO.md) pragmatikus folytatása.
A robot működése fontosabb, mint a működésének rögzítése.

## Ellenőrzött ok és változás

- A `process_lidar_port.ProcessLidarPort._recover_owner` raw capture queue
  mellett `LIDAR_RECOVERY_REQUIRES_NEW_CAPTURE_SESSION` terminális hibát adott.
  A production factory, owner és sidecar közötti raw/map queue, sorvégi marker,
  számlálók és csak ezekhez szükséges konfiguráció megszűntek. A meglévő
  LiDAR-restart új bounded state transportot és source sequence tartományt kap.
- A normál megfigyelés completed V3 record és a meglévő
  `Nav2ObservationSampler`: ROS scan-kor/clearance, map/costmap/path,
  SLAM, controller és recovery. Az 50 Hz-es mód lezárt tick/state/checkpoint,
  `raw_evidence_requested=false`; nincs teljes raw-szenzorstream állítás.
  Az encoder/IMU acquisition ownerek nem importálnak capture-t, nem várnak
  recorderre, és nincs capture-specifikus recovery tiltásuk. Az MCU-mérés a
  meglévő L2 `mcu_feedback` nézetben az 5 Hz-es behavior capture-ben is megmarad.
- Capture start/callback/checkpoint/finalize és status publication hibája
  nem production STOP-input. A recorder bounded transporton veszít adatot;
  az undeliverable queue feeder nem foghatja meg a runtime kilépését.
  A recorder lezárási kerete rövid és bounded; timeout után `.partial`
  maradhat. Használt capture-ring vagy eltérő recording-igény nem indítja újra
  a működő ownereket. Explicit runtime start/stop továbbra is lifecycle-művelet.
- A korábbi `R2_MISSING_EDGE` hiba elutasított GOAL ACK-ja `ProtocolFault`
  lett és bezárta a Pico USB-ownert. Az azonos identity/config mellett
  visszaigazolt lease/acquisition/timing/missing-edge revokáció most STOP-ra
  fut ki. Az owner megtartja a mérési csatornát; a hibás mérés nem lesz friss
  egészséges mérés. A firmware már meglévő CLEAR/CONFIRM/ARM protokollját
  használjuk, firmware-frissítés és új dependency nélkül.
- Az acquisition/timing/missing-edge latch új epochja fél másodperces
  cooldownnal és a korábbi parancs eldobásával jár. Új, egészséges paired
  acquisition, nulla output és új L12-engedély kell a CLEAR-hez; post-clear
  baseline és CONFIG CONFIRM kell ARM-hoz. ARM elfogyasztja a finalt, ezért
  pozitív GOAL-hoz ismét friss, aktuális MCU-epochú L12-final szükséges.
  STOP, count/mérési idő, lease, watchdog és identity/config védelem megmarad.
  Az overspeed/invalid-goal nem automatikusan törölhető recovery-eset.

Új driver/algoritmus helyett a meglévő SLAMTEC SDK és ROS interfészek maradnak.
A [hivatalos SDK](https://github.com/Slamtec/rplidar_sdk) támogatja a C1-et;
a [ROS LaserScan](https://github.com/ros2/common_interfaces/blob/rolling/sensor_msgs/msg/LaserScan.msg)
eredeti header-időt és scan-geometriát ad. Nem vezetünk be második drivert,
ROS bag láncot, becslőt, brokert vagy recovery-frameworköt.

A V3 fölötti `BehaviorSystem` korábban a L12 biztonságos STOP-ját és a
status-publikáció kimaradását terminális feladathibává emelte. Most megtartja
az eredeti missiont és abszolút deadline-t; a V3/Pico önállóan tiltja a
mozgást érvénytelen szenzoradat esetén. Status-loss nem frissít measurementet,
FAULT továbbra is terminal, és STOP-ból nem indul a Room Cruise execution-óra.
A duration-completionhöz friss ACTIVE/ALLOW kell; a watchdog bizonyíték nélküli
sikert nem jelenthet. A hostot a végső próba előtt leállított V3 mellett
újraindítottuk a módosított Python-forrás betöltéséhez, Pico-reboot nélkül.

## Nav2 üzemi tolerancia

A 30 s-os, 5 Hz-es capture aktív 30 s-os execution-ablakában 149 Nav2-observation:
scan-kor p95 **373,53 ms**, maximum **440,81 ms**; két minta 400 ms felett,
600 ms felett egyik sem. A 400 ms-os lejárat a Pico minimum lease-tartalékával
és a host döntés késésével rövid restrictive STOP-okat eredményezett.
A feldolgozott ROS scan/odom/TF navigációs tolerancia és az L6
`max_world_freshness_ns` ezért **600 ms**. Nem újraidőzítés: az eredeti
mérésidő és command TTL továbbra is korlátozza az élettartamot.
A közvetlen LiDAR-safety időkapuja, encoder/IMU frissesség és MCU helyi védelmek
ettől nem változtak. A későbbi clearance-hangolást alább külön rögzítjük.
Ez a konkrét lassú szobai próba üzemi ráhagyása, nem mért
fizikai időhibahatár vagy minden sebességre szóló biztonsági elfogadás.

## Validáció és határ

A valódi C motor-modell három hibája (acquisition, timing, missing-edge)
zero-output → cooldown → régi final elutasítása → új engedélyből
CLEAR/CONFIRM/ARM → új GOAL sorozattal helyreállt. A count és idő authorityja
nem ACK vagy capture. Külön tesztek fedik a capture indítás/callback/trigger/
finalize kivételét és a recorder gyermek halálát; ezek nem szakíthatják meg
az ép production futást. A LiDAR/IMU-restart és a megtartott mission korábbi
regressziótesztjei a ténylegesen új transportból származó mérésre várnak.

Az első sorozat `.18 m/s`, `.55 rad/s` mission-korláttal, canonical
Room Cruise és STOP úton futott, kézi beavatkozás és Pico-reboot nélkül.

| Execution-ablak | Eredeti capture a `runtime/captures/` alatt | Eredmény |
| --- | --- | --- |
| 30 s, 5 Hz | `v3_20261209_151758_4360_capture.mcap` | COMPLETED; 244 tick, complete/sample_complete; scan-kor p95 373,53 / max 440,81 ms |
| 60 s, 5 Hz | `v3_20261209_152055_5057_capture.mcap` | COMPLETED; 409 tick, complete/sample_complete; scan-kor p95 346,84 / max 388,19 ms |
| 240 s, 5 Hz | `v3_20261209_152644_6315_capture.mcap` | COMPLETED; 1276 tick, complete/sample_complete; scan-kor p95 349,70 / max 400,19 ms; navigációs elfogadás sikertelen |

Mindhárom mintavett behavior capture: `raw_evidence_requested=false`,
`replay_complete=false`; nem minden tickre exact replay. SHA-256 rendre:
`9c14be0153029a4b18fa98d2bf72151fbca02f26c0469ebeeac9f5cbca7dd959`,
`961b589b7ce85de493cd83ba49c81eab609aa489b6577c3077d7ef41d9cab4a3`,
`02c7555ac34fc51161641584db69cff548ad9d25610e4558350464725f6d7ade`.
Az első 30 s-os, 50 Hz-es próba recordere nem zárt a rövid keretben;
`.partial` maradt, a runtime szabályosan kilépett. Ez hibaizolációs evidence,
nem teljes capture/replay-bizonyíték. A C modell nem fizikai encoderjel- vagy
elakadásbizonyíték; valódi USB-kábelhiba és Pico-tápvesztés nem volt injektálva.

## Navigációs folytatás: körözés

A felhasználó egyenletesnek látta a 240 s-os mozgást, de ismétlődő körözést
vagy célokat jelzett. A negyedik cél 209,17 s-ig aktív maradt, 2,45 m lokalizált
pályahosszal és 92,50 rad összes abszolút yaw-változással. A céltávolság
3,88 → 2,82 m, RC-recovery nulla. A duration-COMPLETED tehát nem megfelelő
navigációs elfogadás. A nyers MPPI a pálya irányának elérése után is tovább
forgott; nem a kerékprojekció vagy collision-elutasítás okozta a fordulatokat.

A [Nav2 SimpleProgressChecker](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/controller_server/controller_server_plugins/simple_progress_checker/)
váltja a forgást is elfogadó PoseProgressCheckert. A külön Python progress-
watchdog és helper megszűnt; a meglévő natív action failure → RC-recovery marad.
A 60 s-os első ellenpróba már automatikus recoveryt indított: három sikeres
natív manővert három sikertelen haladásigazolás követett, majd ellenőrzött
detour-terv. A runtime és USB-owner működött. A recorder itt is timeoutolt:
`.v3_20261209_153610_8179_capture.mcap.8231.2053031068219.partial` olvasható,
de nincs teljességi állítás. A további hangolás a meglévő MPPI konfigurációt érinti:
45° helyett 0,20 rad szögholtjáték, 0,8 helyett 0,35 rad/s forgási mintaszórás.
Nem került be új driver, controller, watchdog vagy függőség.

A hangolt 60 s-os ellenpróba (`v3_20261209_154142_9303_capture.mcap`, SHA-256
`5a66c8b3211d0cc80f59b3337069756cab1d8ddf03c06df54cc05731f2cd330e`)
complete/sample_complete, 398 tick, COMPLETED. Két recovery-epizód, négy
sikeres natív manőver, egy igazolt folytatás; minden mintában GOOD lokalizáció
és OK encoder/IMU/LiDAR/EKF. Még mindig nulla beért coverage-cél: a korai
handoff a célokat akár 1 m-rel érkezés előtt lecserélte. A handoff-kód,
függő action-generation és külön remaining-cache törölve; a következő célt
a natív action eredménye után választjuk. A recovery igazolási ideje
7/5 s helyett bounded 12/10 s: .55 rad/s mellett a félfordulat önmagában
5,7 s, utána még .25 m transzláció kell. Forgás önmagában továbbra sem
igazol kiszabadulást. Célzott lassúfordulás-regresszió ezt ellenőrzi.

A korai handoff nélküli 60 s-os próba:
`v3_20261209_154529_10033_capture.mcap`, SHA-256
`d97d222cb39cde1b2fce244284ea75376e0d01d069015f047b2015cd8248cd64`.
COMPLETED, complete/sample_complete, 386 tick; **két beért coverage-cél**, a
harmadik megkezdve, 4,58 m lokalizált pályahossz. Egy sikeres recovery és
igazolt folytatás, nulla verification failure; mind a 327 EXPLORE-mintában
GOOD local/heading/global quality. A végső 11 különálló friss MCU-minta
1,98 s-on át nulla outputot és változatlan countokat mutatott.

Az utolsó forrásállapot ellenőrzése: `./r test` **24 PASS**;
`./r test release` + coverage/recovery/Nav2 célzott fájlok **92 PASS**;
Nav2-diagnosztika **14 PASS**. A meglévő motormentes natív Nav2-probe hiányzó
controller-limit argumentuma javítva; az izolált 75-ös ROS-domainen a
26,6 s-os coverage-probe PASS. Ez szintetikus lokalizáció, nem fizikai
mozgásbizonyíték és nem az eredeti live környezet egzakt reprodukciója.

## Costmap-padding miatt tiltott recovery

Az első handoff nélküli 240 s-os próba négy coverage-célt elért és 16,50 m-t
tett meg, de a végén a local costmap az indulópózt is blokkolta. Emiatt
15 cél sikertelenül zárult, a behavior végül `FAILED / DURATION_LIMIT`;
ez nem elfogadott 240 s-os navigáció. A runtime szabályosan leállt, a
capture teljes: `v3_20261209_154750_10660_capture.mcap`, SHA-256
`aef41c57b0026cb288e8601351d232f0073a2059f7356043dd5b3e0068e22d30`.
Az MCAP runtime-PASS státusza itt nem a behavior sikere.

A megállt pózban a közvetlen LiDAR 12,8 cm első és 17,1 cm jobb oldali
test-clearance-t mutatott. Az eredeti MCAP local-costmap-ablakán ugyanazzal
a production footprint/sweep kóddal: 10 cm padding minden manővert tiltott
már t=0-nál; 8 cm-nél a söprés ráhagyása még tiltott. **7 cm-rel a 25 cm-es
hátramenet és a jobbra .70 rad-os fordulás szabad**, a balra fordulás továbbra
is blocked. Fizikai test-overlapot a padding nélküli ellenőrzés sem talált.
Ez map/scan alapú ellenőrzés, nem független chassis-ground-truth.

Az aktív `lidar_safety.minimum_clearance_m` ezért .10 → .07 m; a launcher
ugyanezt a feloldott közös paddinget adja a Nav2-nak és RC-recoverynek.
Nem lett kivétel az indulópózra, törölt obstacle vagy kihagyott collision-check.
Release **34 PASS**, normál gate **24 PASS**, directional-LiDAR **27 PASS**;
az utóbbiban a két konkrét geometriai/időkorlát-fixture explicit, így a
testcorner- és ray-age-invariáns nem függ a production hangolástól.

A .07 m-rel indított következő 60 s-os próba elmozdult a korábbi helyről,
de `LIDAR_SAFETY_COVERAGE_INSUFFICIENT` HOLD miatt `DURATION_LIMIT` lett.
Az owner és a mission életben maradt. Mozgás nélküli, 50 Hz-es lezárt
méréscapture készült: `v3_20261209_155753_13031_capture.mcap`, 81 külön scan.
Irányonként legalább 143 érvényes ray, a hátsó/bal félkör legnagyobb rése
18,1714°; elöl/jobbra legfeljebb 4,6143°. Ez alapján a provisional
`LidarCoveragePolicy.maximum_angular_gap_deg` 15 → **20°**; count, quality,
timestamp, clearance és policy-identity ellenőrzése megmarad. A 20° feletti
rés továbbra is STOP. A negatív coverage-tesztek most két hiányzó 10°-os
rayjel 30°-os rést adnak; a teljes capture → canonical replay teszt is PASS.
Utolsó ellenőrzés: normál **24 PASS**, release + directional-LiDAR **61 PASS**.

A felhasználó ezután áthelyezte a robotot, és a következő próbához 120 s-ot
kért. Az új pozíciójú próba külön scope; a korábbi 240 s-os hibát nem
minősíti át sikeressé.

A 120 s-os új pozíciójú próba `COMPLETED`: a felhasználó változatosnak és
szépnek látta a haladást, de más elérhető célok mellett indokolatlan helyben
forgásokat jelzett. A `v3_20261209_155949_13461_capture.mcap` navigation
eredményeiben 105 (`FAILED_TO_MAKE_PROGRESS`) és 208 (`NO_VALID_PATH`) után
is ugyanarra az opcionális coverage-célra indultak további manőverek.
Ezért ezeknél a natív eredménykódoknál most `finish(False)` kizárja a célt
60 s-ra/.65 m környezetében, majd a meglévő selector másik szektort választ.
Frontier-, controller-patience- és collision-hiba továbbra is használhatja a
bounded recoveryt. Nincs új watchdog vagy recovery-framework.
A meglévő forward-score súlya .7 → 2.5; egy szabad előre mutató szektor
nem veszít automatikusan egy új, de félfordulatot igénylő hátsó szektorral
szemben. Célzott regresszió ezt ellenőrzi. Utolsó tesztek: **24 gate PASS**,
**87 release + coverage/Nav2/recovery PASS**.

## A kért 120 s-os navigációs ellenpróba eredménye

Mindkét alábbi próba `.18 m/s`, `.55 rad/s` korláttal, 5 Hz-es passzív
capture-rel, canonical Room Cruise/STOP úton futott. Mindkettő
`COMPLETED / REQUESTED_DURATION_REACHED`; nem kontrollált A–B mérés,
mert a kezdőpóz és a menet közben felépített térkép eltér.

| Próba | Eredeti capture a `runtime/captures/` alatt | L3 pályahossz | Elért / választott cél | Recovery |
| --- | --- | --- | --- | --- |
| Áthelyezés után, régi célhiba-kezelés | `v3_20261209_155949_13461_capture.mcap` | 7,21 m | 1 / 3 | 2 epizód, 10 kísérlet, 8 sikertelen haladásigazolás, 1 igazolt folytatás |
| Új célhiba-kezelés és forward-score | `v3_20261209_160457_14661_capture.mcap` | 14,03 m | 4 / 9 | 1 epizód, 1 elutasított detour-terv; nincs végrehajtott recovery-forgás |

SHA-256 rendre:
`6ccbb24a1bc5c4290a29ef29371ff3b57dd10beb418c1259d9758b52133ca816`,
`d46cbbb8a5fd73cae4ee28a18d7269ad65a307e0b8e27262ceaad5f1e4ce4388`.
Mindkettő `complete=true`, `sample_complete=true`, `replay_complete=false`;
713, illetve 695 tick. A végső capture nem veszített ingress- vagy
subscription-adatot; továbbra sem minden tickre exact replay vagy raw stream.

A végső 120 s-os execution-ablakban három 105-ös hibát (3., 4., 7. cél)
új szektor követett recovery-manőver nélkül. A leghosszabb megszakítatlan
célkövetési szakasz kb. 27 s és 4,06 m; nincs a korábbihoz hasonló,
háromperces célon körözés. A felhasználó visszajelzése: „Igen,
folyamatosabban halad”. Ez és a célok elérése együtt bizonyítja a javulást;
teljes szobai lefedettséget vagy minden helyben fordulás indokoltságát nem mér.

A 119,43. s-nál a 8. cél 104-es `PATIENCE_EXCEEDED` hibát adott. A
friss local costmap az aktuális footprintet blokkolta, ezért a reverse,
spin és a natív Smac által visszaadott detour-path sem kapott mozgásengedélyt.
A bounded epizód 0,16 s alatt kimerült; a 9. cél 119,93 s-nál megjelent.
Nem lett runtime-leállás vagy USB-owner-vesztés, de az innen történő fizikai
kiszabadulás a hátralevő időből nem bizonyítható. Ez a konkrét fennmaradó
costmap/recovery-korlát; nem került be collision-check kivétel.

A scan-kor p95 **342,93 ms**, maximum **477,42 ms**, 600 ms felett nulla
minta. Mind a 641 EXPLORE-tickben GOOD lokális/heading/globális quality és
OK encoder/IMU/LiDAR/lokális odometria. A STOP utáni 11 különálló friss
MCU-minta 1,94 s-on át nulla outputot és változatlan countokat mutatott;
a runtime és a Nav2 bridge végállapota `STOPPED`. Pico-reboot nem történt.

A végső kód ellenőrzése változatlanul **24 gate PASS**, **87 release +
coverage/Nav2/recovery PASS**; a clearance/coverage változás külön **61
release + directional-LiDAR PASS** eredménye megmarad. Azóta csak a mérési
eredményt leíró dokumentáció változott. A felhasználó 120 s-ot kért; a
végső forrásállapot 240 s-os stabilitása nincs ezzel igazolva.
