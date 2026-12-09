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
[ROS2/SLAM posterior-határ és új live elfogadás](analysis/20261209_slam_posterior_boundary.md).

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
Nincs automatikus fallback vagy processz-restart. Az eredeti állapotidő jut a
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
3. **Felügyelt padlós teszt és hangolás folyamatban.** A felhasználó ehhez
   kifejezett mozgásengedélyt adott. Az NXP-szűrés utáni korábbi 12 s sikerült;
   a két korábbi 20 s-os covariance-HOLD regresszió forráselemzése elkészült.
   A ROS2/SLAM posterior közvetlen átvételével az új **20 s COMPLETED**.
   Az első 60 s-os folytatás scan-feedback quality-kört tárt fel; a validált
   ROS-forrás érvényességének továbbadása után az ismételt **60 s COMPLETED**.
   Mindegyik mostani futás 0,18 m/s / 0,55 rad/s korláttal ment.
   A **120 s nem teljesült**: a felhasználó szerint szőnyegre felugráskor
   megállt; a Pico `R2_MISSING_EDGE` faultot jelzett. A jobb count az utolsó
   mintákban állt, aktív hajtás mellett. A 150 ms-os védelem változatlan.
   Nincs automatikus faulttörlés vagy élő újraindítás; a következő fizikai
   kapu a szőnyegszéli terhelés/elakadás kontrollált vizsgálata.
   Rövid/lassú egyenesből a tracking bolygókerék miatt nem állítunk chassis
   iránytartási vagy kalibrációs eredményt. Akadály-STOP és kifutás külön kapu.
4. **További refaktor konkrét hibára.** Elsősorban a feltárt adat-/lifecycle-
   hibák szűk runtime-edge javítása; stabil L5–L11 kód általános átrendezése
   nem indokolt mérési bizonyíték nélkül. Capability/demand függetlenítés
   következő külön slice: erőforrás-visszaadás és V3 nélküli működés méréssel.
   A 120 s-os hibából feltárt public-preemption/shutdown IDLE-várás javult;
   a runtime és ROS ownerek elengedése, valamint a public-world olvasás
   leállított V3 mellett ellenőrzött. Ez nem vision/perception elfogadás.

## Jelenlegi bizonyíték és fennmaradó probléma

- `./r test`: **24 PASS**, `./r test release`: **34 PASS**;
  ROS/SLAM/scan-feedback **39 PASS**, végső posterior-pack **14 PASS**,
  public-interface/shutdown **38 PASS**.
- A mostani négy mozgásos FULL 50 Hz MCAP **14 183 tickje MATCH**;
  mind a négy `verify-result` PASS. A sikertelen első 60 s hat független
  checkpoint-ablak; a többi folyamatos natív replay. A korábbi NXP-futások
  evidence-e a hivatkozott előző jelentésben marad.
- A sikeres 20/60 s próbák mindkét keréken 17,05 / kb. 39,06 s tényleges
  outputot adtak, 0,400 / 1,144 m lokális becsült úttal. Mindkettő végén
  95 friss MCU-minta nulla outputot és állandó countokat mutat.
- A 120 s-ra kért próba 42,22 s tényleges output és 3,973 m lokális becsült
  út után MCU-faulttal zárult. A faultig a négy kritikus forrás OK, global
  végig GOOD; két tick heading DEGRADED után helyreállás. A shutdown STOP
  visszaigazolt, de nincs új, fault utáni 2 s-os MCU-nyugalmi mintaablak.

A friss SLAM-fix ellenére tartós globális HOLD regressziója a 20 s-os próbán
megszűnt. Küszöbemelés vagy kovariancia-nullázás nem történt: a host ismételt
globális fúzióját a natív SLAM-posterior átvétele váltotta. Az egzakt jelen
idejű joint map-kovariancia továbbra sem áll rendelkezésre; nem nevezhető
annak a scan-időpontbeli posterior. A teljes fizikai stabilitás, drift,
akadály-STOP/kifutás, maximális encoder-terhelés és CPU/RSS A–B nyitott.
A 60 s-os folytatásban a scan-feldolgozásnak visszaadott L3 motion-quality
helyett az elfogadott ROS-odom source-validityja lett a geometry authority.
Így a HOLD nem tiltja le saját helyreállító mérését. A sikeres ismétlésben
3 tick heading-romlás után helyreállt a navigáció; 423 ticknyi NAV2_STALE
miatti restrictive STOP még timing-feladat. A STOP utáni 95 friss MCU-minta
nulla outputot és állandó countokat mutatott.
Az első stale példákban a Nav2 által látott scan már 420–455 ms idős volt,
friss guidance-publikáció mellett; source-élettartamot nem hosszabbítottunk.

Jelenleg runtime **STOPPED**, a Pico fault nem lett törölve. A konkrét
következő akadály a szőnyegszéli kerékterhelés/elakadás; külön timing-feladat
a Nav2 scan-age miatti restrictive STOP. Részletes források, hash-ek és
mérési scope a posterior-határ jelentésben. A következő szoftveres slice
a meglévő producer→fogyasztó út késésének és demand-életciklusának mérése.
