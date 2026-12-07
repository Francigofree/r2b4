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
  L12 permit/epoch/config/lease-t kéri.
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

A futtatások, artifactok, nyitott fizikai kapuk és az erőforrásmérés eredménye
a munka lezárásakor ebben a szakaszban szerepel.
