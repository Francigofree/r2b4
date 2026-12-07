# Decentralizálás: terv és első fázis

2026-12-07. Normatív alap: [robotalkotmány](../ROBOT_ALKOTMANY.md).
Ez source-bound terv és eredménylap. A teljes célarchitektúra nem készült el
az első fázisban; a padlós navigáció külön fizikai elfogadási lépés.

## A két contract felülvizsgálata

A két korábbi contract minden production authorityt egyetlen L0–L12 tickhez
kötött. Ez a motorengedély és a reprodukálható végrehajtás számára hasznos,
de egész-robot szabályként indokolatlanul V3-hoz köti a lokalizációt,
perceptiont és feladat-végrehajtást. A forrás már külön állapottartó SLAM/Nav2
ownereket, V3-független vision/skill/public-world futtatást és Pico helyi
kerékszervót használ.

Döntés: egy robotalkotmány adja az egész-robot szabályokat. A két részletes
V3 dokumentum a működő végrehajtó kompatibilitási specifikációja marad;
nem követel központi tick-et az önálló alrendszerektől. Teljes törlésük most
elveszítené a jelenlegi L12-, replay- és input-authority részletes szabályait.

## Teljes felelősségleltár és production wiring

A [NativeControlComposition](../v3/composition/native_control.py) a
[TickEngine](../v3/engine.py) közvetlen wiringja. Az aktív
[vezerles.json](../conf/vezerles.json) `drive.provider=motor.pwm_backend=pico2w`,
20 ms hosttick, 1 ms MCU-szervó, legfeljebb 100 ms helyi lease és feedbackkor.
A [hardver-runtime](../v3_hardware_runtime.py) egy `PicoDriveProcess` ownert ad
egyszerre encoder-source-ként és L12 final portként. A GPIO/RP1 alternatíva
létezik, az aktív Pico-út nem használja.

| Réteg / capability | Ellenőrzött owner / kapcsolat | Első fázis / további irány |
| --- | --- | --- |
| L0 | `resident_live_control`, `multirate_inputs`: tickzárás | V3 adapter; később csak a safety/motion szükséges bemeneteit zárja |
| L1 | `l1_acquisition.acquire`: lezárt samples/health | Nincs új I/O vagy központi polling |
| L2 | `InputAdmission`: sorrend/idő/health | Egyszeri integráció és friss MCU-state külön nézet; valódi invalid/stale fail closed |
| L3 | `NativeStateEstimator`: encoder/IMU, map–odom | Duplicate nincs újraintegrálva; ROS `robot_localization` későbbi önálló kiváltás |
| L4 | `ShadowWorldModel`; full Nav2-ben natív mapping tiltva | Nincs második térkép; később kompakt world/track fogyasztó |
| L5 | `MissionManager.evaluate`, canonical gateway | Kérés és mission identity marad; később a meglévő host behavior-ownerhez szűkül |
| L6 | `TrajectoryNavigator.evaluate_with_nav2`, `_l6_nav2` | Nav2-acceptance/progress; a működő külső controller marad |
| L7 | `MotionSelector.evaluate` | Egy objective és eredeti lejárat; később szűk motion arbitration |
| L8 | `MotionRealizer.evaluate` | Szándék/authority; nincs új Nav2 path tracker |
| L9 | `OperationalConstraintLayer.evaluate` | Fizikai envelope/rampa, MCU PI-vel nem duplázódik |
| L10 | `DifferentialDriveKinematics` | Kis twist → wheel transzformáció marad |
| L11 | `WheelServoController` a Pico-ágban | Cél/lease/feedback validáció; nincs host encoder-estimator, FF, PI vagy PWM |
| L12 | `FinalSafetyGate.finalize` | Egyetlen végső V3 pozitív mozgásengedélyező; health/LiDAR/latch/STOP megmarad |
| Pico | `PicoControlOwner`, `PicoFinalPump`, `PicoDriveProcess` | Folyamatos mérés külön a permission-qualified sessiontől; restrictive STOP generációt von vissza |
| Perifériák | `process_imu_port`, `process_lidar_port`, `vision_owner` | Meglévő külön ownerek; kamera demand-driven, stabil driverek megmaradnak |
| SDK / skills | `AsyncRobotSDK`, `robot_runtime`, `skill_worker` | Meglévő async képesség/megfigyelés/megszakítás; motor csak canonical gateway |
| CLI / evidence | `interface_cli`, `operator_controller`, `resident_status`, capture/replay/DIAG | Typed servo/apply ACK és abszolút időkorlát; m/s és legacy duty külön jelentés |

## Céladatút

```mermaid
flowchart LR
  AI[AI / skill / CLI] --> SDK[Robot SDK]
  SDK --> V[Vision / voice / world ownerek]
  SDK --> N[Nav2 / feladat owner]
  S[Szenzor ownerek] --> E[Lokalizáció]
  S --> N
  E --> N
  N --> G[Canonical command / motion acceptance]
  G --> F[L12 final safety]
  S --> F
  F --> P[Pico: helyi motorhurok és lease]
  P --> E
  S --> C[MCAP / observation]
  P --> C
```

Ez célkép, nem a teljes jelenlegi processztopológia. Az első fázisban `G`
továbbra is a meglévő V3 L5–L11 lánc. SDK/vision közvetlen adatút már létezik;
a Pico-count → L3 út még a V3 closure-on keresztül fut. Nem vezetünk be buszt,
új scheduler/frameworköt vagy párhuzamos SDK-t feltételezett későbbi igényre.

## Külső megoldás vagy saját implementáció?

- A [hivatalos Pico SDK](https://www.raspberrypi.com/documentation/pico-sdk/hardware.html)
  PIO-, PWM-, időzítő- és watchdog API-t ad. A meglévő natív Pico/PIO drivert
  tartjuk meg; nem indokolt új Linux-Python kerékhurok vagy micro-ROS transport
  ehhez a zárt USB-lease protokollhoz.
- A [ROS 2 diff_drive_controller](https://control.ros.org/jazzy/doc/ros2_controllers/diff_drive_controller/doc/userdoc.html)
  kész kinematikát, odometriát, limiteket és parancstimeoutot kínál. Most
  bevezetése megismételné az L9/L10 és Pico felelősségeit. Konkrét owner
  kiváltásakor értékeljük újra; közvetlen ROS→motor él nem nyílik.
- A [robot_localization upstream specifikációja](https://github.com/cra-ros-pkg/robot_localization/blob/rolling-devel/doc/state_estimation_nodes.rst)
  alapján ez a későbbi külső becslőjelölt. Jazzy-kompatibilis verziópin,
  eredeti szenzoridő/kovariancia, `two_d_mode`, frame/TF authority, timeout és
  CPU/késés mérés szükséges. Prediction-only továbbfutás nem pótolja a robot
  safety-frissességét. Új EKF ebben a fázisban nincs telepítve vagy bekötve.

## Fázisok és kilépési feltételek

1. **Pico/motion stabilizálás (ez a változás).** Négy P0 source+MCAP reprodukció,
   külön mérési/permission út, CLI és időkorlát, capture/checkpoint/replay,
   C motor-modell és regresszió, motormentes readiness, majd 3 s / 0,08 m/s
   bakos próba. Váratlan hiba után okvizsgálat; nincs automatikus élő újraindítás.
   Sikertelen fizikai kaput nyitva jelölünk.
2. **Képességhatárok és demand.** A meglévő SDK szemantikus felületét tesszük
   technológiafüggetlenné; a hardverkonfigurációt a provider oldja fel.
   Hajtás/encoder és lokalizáció közvetlen bounded adatútja kiválthatja a teljes
   robotticket. Capability nélkül ne induljon ROS/camera. Elfogadás: V3 nélkül
   szenzor/vision/SDK használható, demand-release után mért erőforrás-visszaadás;
   STOP továbbra is független a skilltől.
3. **ROS 2 lokalizáció.** Eredeti MCAP-on shadow/A–B, majd egyetlen aktív
   becslő. L3 vékony acceptance adapterré válik; csak elfogadás után törlődik a
   saját EKF aktív útja. CPU/RSS/p95/p99 késés, drift, kovariancia, dropout/restart
   és TF-folytonosság azonos szakaszon összehasonlítandó.
4. **Motion és navigáció szűkítése.** L5/L6 ismétlődő lifecycle/progress és
   L7/L8 feladatfüggő részei a konkrét ownerhez kerülnek; a kis safety/motion
   executor csak szükséges friss evidence-t és rövid érvényű célt kezel.
   Minden kiváltás egyetlen production-wiring váltás, replay és faultteszt mellett.
5. **Padlós navigáció.** Sikeres bakos indulás/megállás és irányok, motor/encoder
   integritás, friss IMU/LiDAR, akadály-STOP, óra/lease/timing és cél→STOP
   bizonyítás után. Padlóra helyezés és konkrét padlós mozgás külön egyeztetendő.

## Az első fázis négy P0 oka és javítása

Forrás: [`v3_20261206_193418_5951_capture.mcap`](../runtime/captures/v3_20261206_193418_5951_capture.mcap),
SHA256 `261b324286dd74a9c5e0a0565ecd86604c69adbea2ac4aeb1041f2c514efc543`.
822 tick; 38 encoder-duplicate, mindegyikben L11 `motion_revoked`; 57 tickben
hiányzó wheel sample. Nem nulla szervócél első/utolsó tickje 406/711, köztük
6,101 s. Ez célidő-tartomány, nem független fizikai forgásmérés.

- **P0.1:** `InputAdmission.accepted` egyszeri esemény, de L11 aktuális
  MCU-state-ként olvasta. Most `AdmittedFrame.mcu_feedback` külön friss,
  identityben változatlan snapshot. `DUPLICATE` audit megmarad, L3 nem integrálja
  újra. Changed/failed/stale/out-of-order/missing nem engedély. A szükséges
  utolsó MCU-minta L2 checkpoint része.
- **P0.2:** `PicoControlSession.latest()` STOP-pending, ACK epochváltás és lease
  miatt a motor readiness mellett a mérést is eltüntette. Az encoderhiány
  health-STOP-ot generált, ami újabb engedélyezést szakított félbe. A külön
  `latest_measurement()` csak mérési érvényességhez és eredeti időhöz kötött.
  Motortranzakcióhoz a pump továbbra is a szigorú `latest()` kaput és az eredeti
  L12 permit/epoch/config/lease-t kéri. A saját STOP pontos ACK-ja által
  visszavont előző epochból késve érkező host-munka STOP alatt eldobódik;
  epochátírás, implicit CLEAR/ARM vagy sikeres alkalmazás-visszaigazolás nincs.
  Ismeretlen epoch, boot/session/config eltérés továbbra is terminális hiba.
- **P0.3:** a CLI csak `left_output/right_output != 0` értéket fogadott el,
  typed Pico servo esetén mindkettő `None`. Status most servo célt és eredeti
  MCU-visszajelzést publikál. ACK: saját mission, ALLOW, nem ARM-zero cél,
  friss ACTIVE MCU, matching permit és tényleges nem nulla alkalmazott output.
  Host final önmagában nem fizikai alkalmazás-ACK.
- **P0.4:** az RPC/ACK utáni új időablak és `seconds+5` watchdog hosszabb
  mozgást engedett. A véges CLI parancs nem indít második időablakot; a manual
  producer watchdogja a kért idő. Minden ACTIVE heartbeat abszolút session
  lejárathoz szűkül, így producerhalál esetén sem marad túlnyúló utolsó TTL.
  Az MCU konzervatív lease-guardja lejárat előtt STOP-ot kérhet.

A DIAG m/s servo célt és legacy duty-t külön értelmez; egyik sem fizikai
tracking-bizonyíték. A szimulátor a produkciós C motor-modellt és külön plantet
használja. Az új L2 feedback capture/replay része; régi capture authorityját
nem írjuk át az új döntésekre.

## Validáció és fizikai eredmény

**Állapot: a szoftveres javítások elkészültek, az első fázis fizikai elfogadása
nyitott. Padlós navigációs próbára még nincs elegendő bizonyíték.**

A célzott regresszió kiterjedt a friss/duplicate/stale/failed/missing/changed/
regressed MCU-bemenetre, checkpoint/capture/replay-re, STOP–CLEAR–ARM és
lease/epoch/config kapukra, a produkciós C motor-modellre külön szimulált
planttel, CLI-ACK-ra, producerhalálra és az abszolút véges időkorlátra.
A negatív esetekben a korábbi safety-korlátok megmaradtak. Firmware-flash,
aktív konfigurációváltás és ROS EKF-átállás nem történt.

Utolsó ellenőrzések:

- `./r test`: 24 PASS a Pico-ACK időrendjének véglegesítése után.
- `./r test release`: 34 PASS a végső forrásállapoton; napló:
  [`release_final.log`](../tmp/decentralization_20261207/release_final.log).
- IMU processzhiba, mérési idő és szenzorrecovery célzott pack: 55 PASS,
  beleértve a valódi spawnolt, mintát nem adó és hirtelen kilépő owner
  hibájának megkülönböztetését és teljes cleanupját, fizikai I2C nélkül.
- Pico/P0 és operator célzott regresszió: 70 PASS az ACK-időrend javítása után;
  korábban a Pico process/runtime/recovery/szimulátor/DIAG és perifériaizoláció
  ellenőrzései is sikeresek voltak.
- A saját STOP-ACK utáni, későn érkező régi host-permit reprodukciója javítás
  előtt mindkét változatban `ProtocolFault`; javítás után a teljes release és
  a Pico owner/runtime/P0 pack együttesen 71 PASS. Az eldobás mellett az új
  zero-permit teljes CLEAR/CONFIG/ARM útja és hat idegen/ismeretlen identity/
  epoch/config negatív eset is ellenőrzött.
- `git diff --check`: PASS; a replay eredményének külön checksum- és
  trace-ellenőrzése: PASS.

Az eredeti MCAP azonos raw bemenetével, rögzített L10 kimenetével és aktív
konfigurációjával az új L2+L11 a 21 aktív `DUPLICATE`-eredetű
`ACTUATION_REVOKED` esetet megszünteti. Példa: tick 422, eredeti encoderkor
30,713 ms; az új kerékcélok 0,079940 / 0,080060 m/s. Ez célzott source-first
ellenpróba, nem a teljes régi fizikai futás újrajátszott mozgásbizonyítéka.

### Élő próbák, 2026-12-07

1. Az első új runtime motormentes readiness-e 20 egymást követő mintában
   megfelelő volt: friss encoder/IMU/LiDAR, nulla kimenet. A canonical
   `./r f 3 0.08 --capture-mode full --capture-hz 50` parancs körülbelül
   1,35 s után CLI-ACK hibával kilépett. Az egész MCAP-ban STOP maradt;
   CLEAR/ARM/GOAL és tényleges nem nulla motoralkalmazás nem igazolható.
   A producer logja üres; a korai CLI-kilépés konkrét oka nem bizonyított.
   Az érintett várakozás most külön jelzi a producer/resident eltűnését és
   az ACK-határidő lejártát.
2. Külön felhasználói újraengedélyezés után a második próba már a motormentes
   startupnál megállt: `BNO055 acquisition process failed during startup:
   owner closed, silent or exited`. Mozgásparancsig nem jutott el.
   Runtime log: `/tmp/r2b4-runtime.hwg7ph66.log`.
   Az általános üzenetből timeout, processzhalál és hardverhiba nem
   különböztethető meg. A startup-hibajelzés most az eredeti gyermekhiba
   megtartása mellett külön timeout/exit okot, pid/exitcode/ready/failed és
   mintaszámot ad, a határidő vagy readiness feltételeinek módosítása nélkül.

Ezt követően a felhasználó újraindította az IMU-t, és kifejezetten
engedélyezte a többszöri próbát. A következő motormentes futásban az IMU és
a V3 readiness megfelelő lett, de a Nav2 lifecycle 25 s után timeoutolt.
A canonical startup leállította a runtime-ot. Az ismételt motormentes futás
Nav2-vel együtt sikeres volt: 99 readiness-minta, friss kritikus szenzorok,
nulla MCU-output, szabályos leállítás. A Nav2-timeout konkrét oka nyitott;
timeout-emelés vagy safety-lazítás nem történt.

A két következő mozgáspróba CLI-je már Pico-visszajelzés alapján `motor:
ALLOW confirmed` állapotot adott. Mindkét kerék countja és utolsó encoderéle
végig nulla maradt. Az elsőben egy LiDAR-stale STOP után megszűnt a Pico-owner;
az akkori log a belső okot nem őrizte meg. Az ennek megfelelő saját STOP → régi
host-permit átmenet a C modellen terminális hibát reprodukált, ez külön javult.
A runtime terminális logja most a korlátos eredeti exception-cause láncot is
megőrzi.

A második mozgáspróba pontos oka már bizonyított:
`control ACK rejected or invalid (result=2, kind=8, state=3, fault=5)`;
`fault=5` a produkciós firmware-ben `R2_MISSING_EDGE`. Nyolc nem nulla
output-minta 0,140 s mintatartományban, count 0 / 0, utolsó él 0 / 0.
A gyermek cleanup STOP-jának visszaigazolása igaz. A felhasználó megerősítette,
hogy a kerekek álltak, majd újracsatlakoztatta a motortápot. A következő
motormentes startup helyesen elutasította a még reteszelt 5-ös MCU-faultot.
Ezután a felhasználó a Picót is újraindította; a folytató próba külön artifactba
kerül. A motorengedély és a hiányzó encoderél védelme végig változatlan.

Ezek a köztes futások nem fizikai mozgás-elfogadások. Az eredménylap az
eredeti és a sikertelen futásokat is megőrzi; a folytatáshoz adott felhasználói
engedély nem alakítja azokat sikeres tesztté.

### MCAP és replay

Az első új futás eredeti mérési forrása:
[`v3_20261207_190032_4931_capture.mcap`](../runtime/captures/v3_20261207_190032_4931_capture.mcap),
183 707 477 byte; SHA256
`be7274d9cb85478fb3f207a551b09256905e54a067d3ec9864c76bbea6619ccf`.
5044 tick, mind STOP; encoderhiány 0; 249 duplicate mindegyike rendelkezik
eredeti időbélyegű, minősített MCU-state-tel. MCU nem nulla kimeneti minták
száma 0, encoder-count változás 0 / 0. Ez a mérés folytonosságát STOP alatt
igazolja; a mozgás alatti STOP–CLEAR–ARM ciklust még nem.

A natív replay mind az 5044 ticken `MATCH`, hat egymástól független
checkpoint-ablakban, ismételt trace-egyezéssel. A hat ablak közötti folytonos
állapotlánc nincs összehasonlítva (`continuous_state_comparison=false`).
Eredmény és checksum-ellenőrzés:
[`live_replay.json`](../tmp/decentralization_20261207/live_replay.json).
A további helyi evidence a
[`tmp/decentralization_20261207/`](../tmp/decentralization_20261207/) könyvtárban
van: readiness- és próbanaplók, tömörített mezőszintű összesítés, eredeti
capture-referenciák és a második startup hibája. Az MCAP marad a mérési forrás.

### Erőforrás és timing: kiinduló mérés, nem A/B eredmény

| Mérőszám | Eredeti futás | Új STOP-futás |
| --- | ---: | ---: |
| Host CPU minták átlaga | 42,42% (26 minta) | 52,40% (105 minta) |
| Control p99 / maximum | 6,2 / 11,14 ms | 5,1 / 23,49 ms |
| Tickperiódus p99 / maximum | 25,6 / 39,61 ms | 24,3 / 59,37 ms |
| 40 ms feletti periódusok | 0 | 5 |
| Control work > 20 ms | 0 | 1 |

A futások hossza, mozgásállapota és háttérterhelése különbözik. Ezekből
hatékonyságjavulás vagy -romlás nem tulajdonítható a refaktornak. Az új capture
után az L2 fölösleges második Observation-konstrukcióját megszüntettük; ennek
élő hatása még nincs mérve. A timingcsúcsok oka és a mozgás alatti időzítés
elfogadása nyitott. Következő elfogadáshoz azonos konfigurációjú/aktív
képességű mérés, CPU/RSS és motoralkalmazás/STOP időbizonyíték szükséges.
