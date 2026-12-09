# Decentralizálás: aktív terv és állapot

2026-12-09. Normatív alap: [robotalkotmány](../ROBOT_ALKOTMANY.md).
Ez source-bound terv. A Pico és a külső lokális becslő szoftveresen be van
kötve; a teljes padlós mozgás/navigáció elfogadása még nyitott. Részletes
bizonyíték: [Pico első fázis](analysis/20261207_decentralization_pico.md),
[ROS lokalizáció és padlós próbák](analysis/20261208_robot_localization_floor.md),
[Room Cruise folytatás](analysis/20261208_room_cruise_decentralization.md),
[mozgáscél/drive-state/acquisition szétválasztás és új élő próbák](analysis/20261209_nav_drive_acquisition.md),
[5 V-os encoder és új Room Cruise próba](analysis/20261209_encoder_5v_room_cruise.md).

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
| L3 / lokalizáció | `RobotLocalizationSource` → ROS `ekf_node` → `local_odometry` → L3 acceptance/map–odom | Aktív `local_provider=robot_localization`; a natív lokális EKF ezen az úton nem fut |
| L4 | `ShadowWorldModel`; full Nav2-ben natív mapping tiltva | Nincs második térkép; később kompakt world/track fogyasztó |
| L5 | `MissionManager.evaluate`, canonical gateway | Kérés és mission identity marad; később a meglévő host behavior-ownerhez szűkül |
| L6 | `TrajectoryNavigator.evaluate_with_nav2`, `_l6_nav2` | Nav2-acceptance/progress; a működő külső controller marad |
| L7 | `MotionSelector.evaluate` | Egy objective és eredeti lejárat; később szűk motion arbitration |
| L8 | `MotionRealizer.evaluate` | Szándék/authority; nincs új Nav2 path tracker |
| L9 | `OperationalConstraintLayer.evaluate` | Fizikai envelope/rampa, MCU PI-vel nem duplázódik |
| L10 | `DifferentialDriveKinematics` | Kis twist → wheel transzformáció marad |
| L11 | `WheelServoController` a Pico-ágban | Eredeti kerékcél/lease/identity validáció; CLEAR/CONFIRM/ARM a Pico-ownerben; nincs host encoder-estimator, FF, PI vagy PWM |
| L12 | `FinalSafetyGate.finalize` | Egyetlen végső V3 pozitív mozgásengedélyező; health/LiDAR/latch/STOP megmarad |
| Pico | `PicoControlOwner`, `PicoFinalPump`, `PicoDriveProcess` | Folyamatos mérés külön a permission-qualified sessiontől; restrictive STOP generációt von vissza |
| Perifériák | `process_imu_port`, `process_lidar_port`, `vision_owner` | Nyers LiDAR-safety a relatív lokalizációtól független cache-projekció; kamera demand-driven, stabil driverek megmaradnak |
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

Ez célkép, nem a teljes jelenlegi processztopológia. `G` továbbra is a
meglévő V3 L5–L11 lánc. SDK/vision közvetlen adatút már létezik. A
kerék/IMU acquisition közvetlen bounded adatot ad a külön ROS becslőnek;
annak kompakt eredménye kerül a V3 closure-ba. Nem vezetünk be buszt,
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
  alapján a karbantartott Jazzy-csomag váltja a lokális EKF-et. A meglévő
  Python 3.12-es RoboStack-prefixhez illő **3.8.3** artifact lett pinnelve;
  nincs új ROS-disztribúció vagy második odometriai integrátor.

## Aktív lokalizációs határ

Production: [resident indítás](../v3_hardware_runtime.py) →
[multirate wiring](../v3_runtime.py) →
[bounded source](../v3/adapters/robot_localization.py) →
[ROS bridge](../v3/robot_localization_bridge.py) →
[L3 acceptance](../v3/layers/l3_state_estimation.py).
A [YAML](../conf/robot_localization.yaml) 2D, 50 Hz, kerék-vx/vy=0 és gyro-wz
fúziót választ; nincs ROS control input vagy EKF TF-publikáció. A SLAM bridge
marad a továbbadott odom/TF ownere.

Az adapter eredeti signed count-időközből képez sebességmérést a Pico
alacsony sebességen nem kvalifikált scalarja helyett. Pózt csak a ROS EKF
integrál. A countkvantálás varianciája megmarad. L3 a frame-et, generációt,
forrásidőket és pozitív definit kovarianciát ellenőrzi. Az eredeti
kerék/IMU-idő korlátozza a frissességet; ROS-predikció nem ad új szenzoréletet.
Nincs automatikus fallback vagy processz-restart. Az eredeti állapotidő jut a
scan-pose historyba is. Replay rögzített külső snapshotból fut, ROS nélkül;
a ROS algoritmus újrafuttatása külön shadow-bizonyíték.

## Következő fejlesztési sorrend és kilépési feltételek

1. **Pico szoftveres integráció lezárva, terheléses elfogadás nyitott.**
   Egy USB owner, MCU kerék-FF/PI, L12-permit, helyi lease és STOP marad.
   A padlós próbán előjött final-mailbox ütközés két bounded slottal javult;
   a paused consumer nem blokkolhatja a producert. Acquisition fault esetén
   a host a konkrét faultot őrzi meg; shutdown nem vár egészséges IDLE-ra.
   Váratlan hiba után nincs automatikus élő újraindítás vagy faulttörlés.
2. **ROS lokalizáció aktív.** Shadow, negatív boundary-tesztek, motormentes
   readiness és előre/hátra padlós mozgás lefutott. A halmozódó XY-variancia
   nem válik az aktuális lokális mozgásminőség második kapujává; map/globális
   bizonytalanságként megmarad. Hosszabb pályák, drift, fordulás és azonos
   feltételű teljes CPU/RSS A–B továbbra is hiányzik.
3. **Rövid, felügyelt padlós teszt és hangolás.** Előre, hátra, kétirányú
   fordulás, sebességtartás, STOP és véges Nav2 cél→STOP együtt ellenőrzendő.
   A felhasználó ehhez a feladathoz kifejezett mozgásengedélyt adott.
   A felhasználó az encoder tápját 5 V-ra módosította és ismét engedélyezte a
   felügyelt élő teszteket. Az új 20 s-ra kért próbában az encoder végig OK,
   nincs acquisition fault; a STOP után friss, állandó countok mérhetők.
   A Room Cruise azonban nem sikeres: 0,68 s nemnulla MCU-output után
   tartós globális lokalizációs HOLD, végül IMU-degradáció miatti FAILED.
   A felhasználó féloldalas hajtást/jobbra kanyarodást látott; az encoder és
   a gyro is alátámasztja az erős aszimmetriát, miközben az MCU a bal
   kimenetet már visszavette. A bal fizikai hajtás/PWM eltérésének oka nyitott.
   A 60 és 120 s futás, majd a további decentralizáció a sikeres rövid
   fizikai validáció után következhet; most nem indultak el.
   Rövid/lassú egyenesből a tracking bolygókerék miatt nem állítunk chassis
   iránytartási vagy kalibrációs eredményt. Akadály-STOP és kifutás külön kapu.
4. **További refaktor konkrét hibára.** Elsősorban a feltárt adat-/lifecycle-
   hibák szűk runtime-edge javítása; stabil L5–L11 kód általános átrendezése
   nem indokolt mérési bizonyíték nélkül. Capability/demand függetlenítés
   következő külön slice: erőforrás-visszaadás és V3 nélküli működés méréssel.

## Jelenlegi bizonyíték és fennmaradó probléma

- `./r test`: **24 PASS**, `./r test release`: **34 PASS**;
  a végső célzott Pico/owner/acquisition ellenőrzés **124 PASS**, natív C **4 PASS**.
- A végleges hosttal, aktív ROS EKF-fel és valódi Nav2-vel végzett,
  fizikai eszköz nélküli Pico-szimuláció **25 s Room Cruise PASS**:
  nulla virtuális ütközés, végső STOP/testnyugalom, **1413 tick MATCH**.
- Az eredeti nav-lease lejárat nem teljes USB/session-hiba. A késői ACK,
  lejárat miatt elutasított GOAL és ismert korábbi MCU-epoch munkája
  restrictive STOP/eldobás; új mozgáshoz új L12-engedély kell.
- STOP/CLEAR nem törli az ép acquisitiont. Egy motor-control mintavételi rés
  nem fagyasztja örökre a count-mérést; aktív motor mellett a timing-fault
  megmarad. Már leállított motor ismételt STOP-ja nem éhezteti a TIME_SYNC-et.
- Három 25 s-ra kért, 50 Hz-es padlós próba készült; egyik sem sikeres
  fizikai elfogadás. Az alapmérés lease→ACK→L12 hibáját és az első javított
  mérés count-idő befagyását szűk source-javítás követte. A végső firmware
  próbáját valódi bal encoder-integritási jelzés szakította meg.
- A korábbi végső **869 tick replay MATCH**, a lezárt capture állapota **FAULT**.
  A közvetlen Pico-diagnosztika **fault 3 / maszk 5**, STOP-ACK és friss
  MCU-zero-output commit; az encoder HEALTHY hiányzik. Ez nem igazol
  hibamentes 20 s navigációt vagy encoderrel bizonyított chassis-megnyugvást.
- Az 5 V-os új próba **4568 tick replay MATCH**, öt független checkpoint-
  ablakban; `verify-result` PASS. A capture/runtime shutdown PASS nem
  behavior-siker: a 20 s Room Cruise FAILED. Encoder-acquisition végig OK,
  a végső 1,979 s-ban 92 friss, nulla outputú, állandó countú MCU-minta;
  a hajtásaszimmetria és a lokalizációs HOLD oka továbbra is nyitott.

A korábbi source, MCAP/runtime/Pico artifactok és bizonyítási korlátok a
[december 9-i jelentésben](analysis/20261209_nav_drive_acquisition.md) vannak.
A korábbi mozgástilalmat a felhasználó új engedélye felváltotta. Az
[5 V-os új próba](analysis/20261209_encoder_5v_room_cruise.md) az encoder
folytonosságát és a STOP utáni keréknyugalmat igazolja a mért scope-ban,
de sikeres 20 s Room Cruise-t és a hajtás fizikai helyességét nem.
A konkrét következő kérdés a bal driver bemenetein ténylegesen megjelenő
PWM és a visszaigazolt MCU-output megfelelése; külön nyitott a globális
kovariancia miatti HOLD és az egyszeri IMU I²C-hiba. A fizikai stabilitás,
drift, akadály-STOP és CPU/RSS A–B továbbra is külön nyitott kérdés.

**Felfüggesztve a felhasználó kérésére.** A felhasználó elektromos ellenőrzést
jelzett szükségesnek, és a fejlesztés lezárását/leállítását kérte. A runtime
STOPPED; nincs további élő próba vagy refaktor a munka kifejezett folytatásáig.
