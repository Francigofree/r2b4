# Decentralizálás: aktív terv és állapot

2026-12-09. Normatív alap: [robotalkotmány](../ROBOT_ALKOTMANY.md).
Ez source-bound terv. A Pico és a külső lokális becslő szoftveresen be van
kötve; a teljes padlós mozgás/navigáció elfogadása még nyitott. Részletes
bizonyíték: [Pico első fázis](analysis/20261207_decentralization_pico.md),
[ROS lokalizáció és padlós próbák](analysis/20261208_robot_localization_floor.md),
[Room Cruise folytatás](analysis/20261208_room_cruise_decentralization.md),
[mozgáscél/drive-state/acquisition szétválasztás és új élő próbák](analysis/20261209_nav_drive_acquisition.md),
[5 V-os encoder és új Room Cruise próba](analysis/20261209_encoder_5v_room_cruise.md),
[NXP-szűrés utáni cruise és recovery-javítás](analysis/20261209_nxp_room_cruise.md),
[ROS2/SLAM posterior-határ és új live elfogadás](analysis/20261209_slam_posterior_boundary.md),
[capture-független recovery és stabilizáció](analysis/20261209_capture_recovery_stabilization.md).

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
| L3 / lokalizáció | ROS `ekf_node` → `local_odometry`; SLAM Toolbox → scan-posterior → L3 acceptance | Aktív `local_provider=robot_localization`, `global_provider=slam_toolbox`; nincs host lokális EKF vagy ismételt globális Kalman-fúzió |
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
Nincs automatikus becslő-fallback; az önálló szenzorownerek lokális recoveryje nem vált becslőalgoritmust. Az eredeti állapotidő jut a
scan-pose historyba is. Replay rögzített külső snapshotból fut, ROS nélkül;
a ROS algoritmus újrafuttatása külön shadow-bizonyíték.

A SLAM Toolbox scan-pózát és kovarianciáját L3 közvetlenül veszi át, az
eredeti scan-idejű lokális pózzal párosítva. A globális quality basis
`SLAM_SCAN_POSTERIOR`: friss natív anchor és megfelelő jelenlegi lokális
tracking együtt szükséges a globális navigációhoz. A jelen idejű map-póz
konzervatív kovarianciája külön megmarad; az egzakt időbeli keresztkovariancia
a standard ROS margóhatárból nem állítható helyre. Session/generation-váltás,
duplicate vagy stale adat nem frissít anchort. Részletek és a történeti
garanciák összevetése a fenti posterior-határ jelentésben.

## Egyszerűsítési és stabilizációs sorrend

Cél: a meglévő robotikai képességeket megtartó, egyszerűbb és üzembiztosabb
hibrid ROS 2 rendszer. A robot működése elsőbbséget élvez a rögzítéssel szemben.
Ez a meglévő decentralizáció következő, hibavezérelt része; nem külön projekt.

| Szakasz | Konkrét változás / kilépés |
| --- | --- |
| 1. Capture egyszerűsítése | Nincs LiDAR-owner → raw capture queue/end-marker vagy capture miatti restarttiltás. Lezárt tick/measurement és meglévő ROS/Nav2/SLAM observation a forrás. Capture/status hiba nem runtime STOP-input; használt ring nem indítja újra az ownereket. |
| 2. Fault-tolerance | Pico acquisition/timing/missing-edge revokáció nem zárja be az USB-ownert. Friss, ép paired mérés és nulla output, fél másodperces cooldown, új L12-engedély → CLEAR/CONFIRM/ARM; új epochú final → GOAL. LiDAR-restart új transportot/szekvenciát kap. IMU/encoder acquisition független a recordertől. |
| 3. ROS 2 stabilizálása | Meglévő EKF/SLAM/Nav2 ownerek; 600 ms navigációs freshness. Egy natív progress-checker; korai goal-preemption törölve. Coverage haladáshiány/no-path esetén új szektor, valódi controllerhibánál meglévő recovery. Mérésből 7 cm clearance és 20° C1-fedettségi rés. |
| 4. Decentralizáció | A fenti szűk adapter/lifecycle változtatásokkal csökken a V3- és megfigyelési függőség. Csak ténylegesen kiváltott adatút törlendő; nincs általános L5–L11 átrendezés vagy új broker/framework. |
| 5. Élő validáció | 30/60/240 s-os sorozat után a navigációs javítások ellenpróbája a felhasználó kérésére **120 s**: COMPLETED, négy elért cél, kb. 14 m, szemre folyamatosabb haladás. A végső forrásállapot 240 s-os próbája még nincs meg. |

A korábbi 120 s-os szőnyegszéli `R2_MISSING_EDGE` hiba eredeti evidence-e
megmarad a posterior-jelentésben. Az új slice ezt a lokális motorrevokációt
nem kezeli USB/protokollhalálként. Ez nem igazolja önmagában az encoderjel
helyességét vagy a fizikai elakadás megszűnését. Érvénytelen/stale mérés,
identity/config sérülés és overspeed nem válik egészséges mérési evidence-szé.

## Aktuális validáció és fennmaradó kapu

A részletes source-, teszt- és live evidence a stabilizációs jelentésben van.
A szoftveres gate/release és a célzott C motor-modell, capture-hibaizoláció,
LiDAR/IMU-recovery tesztek külön bizonyítékok. A 30/60/240 s-os élő sorozat
eredménye és capture-scope-ja ott szerepel; mintavett behavior capture-ből
nem állítunk minden tickre exact replayt.

A korábbi 240 s-os próbák közül az egyik tartós körözést, a másik a végén
costmap miatti megakadást mutatott; ezek nem navigációs elfogadások. A
célpreemptálás törlése, az opcionális hibás célok lecserélése és az előre
mutató szektorok preferálása után a kért 120 s-os próba négy célt elért,
14,03 m lokalizált pályát tett meg, és a felhasználó folyamatosabbnak látta.
A capture teljes a kért 5 Hz-en, a runtime szabályosan leállt. Ez a rövidebb
ellenpróba igazolja a javulást; a korábbi 240 s-os kilépési feltételt nem
minősíti teljesítettnek.

Konkrét maradék: a 120 s végén egy controller-patience hiba után a costmap
az aktuális footprintet is blokkolta. A bounded recovery feladta ezt a célt
és másikat indított; az új cél fizikai végrehajtására a mérési ablakban már
nem maradt idő. Nem következett terminális runtime-hiba vagy USB-owner-vesztés.

Nem cél minden elméleti hiba előzetes megoldása vagy ipari üzembiztonság.
A hosszú távú drift, egzakt jelen idejű joint map-kovariancia, független
chassis-ground-truth, maximális encoder-terhelés, fizikai akadály-STOP/kifutás
és összehasonlítható teljes CPU/RSS A–B továbbra is külön mérési kérdés.
