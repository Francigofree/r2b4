# Decentralizálás: aktív terv és állapot

2026-12-16. Normatív alap: [robotalkotmány](../ROBOT_ALKOTMANY.md).
Ez source-bound terv. A Pico és a külső lokális becslő productionban működik;
a felhasználó a natív RPP-s 120 s-os padlós próbát golden futásként elfogadta.
Ez véges navigációs elfogadás, ismert recovery/HOLD korlátokkal. Részletes
bizonyíték: [Pico első fázis](analysis/20261207_decentralization_pico.md),
[ROS lokalizáció és padlós próbák](analysis/20261208_robot_localization_floor.md),
[Room Cruise folytatás](analysis/20261208_room_cruise_decentralization.md),
[mozgáscél/drive-state/acquisition szétválasztás és új élő próbák](analysis/20261209_nav_drive_acquisition.md),
[5 V-os encoder és új Room Cruise próba](analysis/20261209_encoder_5v_room_cruise.md),
[NXP-szűrés utáni cruise és recovery-javítás](analysis/20261209_nxp_room_cruise.md),
[ROS2/SLAM posterior-határ és új live elfogadás](analysis/20261209_slam_posterior_boundary.md),
[capture-független recovery és stabilizáció](analysis/20261209_capture_recovery_stabilization.md),
[RPP-referencia és 120 s-os golden futás](analysis/20261209_navigation_quality.md).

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
| 3. ROS 2 stabilizálása | Meglévő EKF/SLAM/Nav2 ownerek; 600 ms navigációs freshness. Natív Smac2D/RPP, egy progress-checker; korai goal-preemption nincs. Natív contextual costmap-retry után opcionális coverage 104/105/208 esetén új szektor; más hibánál meglévő bounded recovery. Mérésből 7 cm clearance és 20° C1-fedettségi rés. |
| 4. Decentralizáció | A fenti szűk adapter/lifecycle változtatásokkal csökken a V3- és megfigyelési függőség. Csak ténylegesen kiváltott adatút törlendő; nincs általános L5–L11 átrendezés vagy új broker/framework. |
| 5. Élő validáció | Megőrzött RPP 60 s-os referencia: 16,75 m, 0,279 m/s, 4 elért cél. A contextual recovery/célcsere utáni **120 s golden**: COMPLETED, 25,26 m, 0,210 m/s, 5 elért cél, 4,50 m² becsült body raster. Felhasználó: „gyönyörű mozgás és viselkedés”, kérésére lezárva. |

A korábbi 120 s-os szőnyegszéli `R2_MISSING_EDGE` hiba eredeti evidence-e
megmarad a posterior-jelentésben. Az új slice ezt a lokális motorrevokációt
nem kezeli USB/protokollhalálként. Ez nem igazolja önmagában az encoderjel
helyességét vagy a fizikai elakadás megszűnését. Érvénytelen/stale mérés,
identity/config sérülés és overspeed nem válik egészséges mérési evidence-szé.

## Önálló lifecycle, SDK és Room Cruise — 2026-12-16

A [SLAM](../tools/slam_toolbox.py) és [Nav2](../tools/nav2_planner.py) meglévő
ownerei fogyasztói igényt tartanak nyilván a saját `command.lock` záruk alatt.
A token, fogyasztó PID/start és service PID/start együtt akadályozza meg,
hogy régi cleanup új ownert állítson le. A kézi `start` külön megtartási igény;
a kézi `stop` élő fogyasztó mellett `in_use` eredményt ad. Nincs új broker vagy
lifecycle-daemon. Az elhalt fogyasztót a következő lifecycle-művelet takarítja.

A [resident supervisor](../v3/operator_controller.py) a szükséges SLAM-input
fogyasztója. Nav2-t a runtime boot már nem indít: konkrét navigációs kérés,
illetve `motion.prepare(navigation=True)` aktiválja. A resident a guidance-port
lezárásáig megtartja ezt az igényt; shutdown után a supervisor ugyanannak a
PID/start párnak az igényét engedi el. Kézzel megtartott vagy lecserélt owner
megmarad. Vision/observer és skill továbbra is saját, már meglévő lifecycle-t
használ; a safetyhez szükséges hardverportokat a mozgási runtime tartja meg.

Az [async SDK](../r2b4_orchestration/robot_sdk.py) már nem importálja a host
runtime-ot vagy V3-at. Közös [wire contract](../r2b4_orchestration/robot_protocol.py),
önálló [képkliens](../r2b4_orchestration/vision_client.py) és
[képtípusok](../r2b4_orchestration/vision_contracts.py) szolgálják ki.
A [vision owner](../r2b4_perception/vision_owner.py), kamera/rectification/LiteRT
és observer/recorder implementációja is V3-import nélkül működik. A közös
[vision parser](../r2b4_perception/vision_config.py) a meglévő JSON-ok saját
szakaszait zárja; a V3 resolver ugyanazt hívja. A cold, V3-importot tiltó
service-próba a tényleges vision-configot motor/LiDAR/speed-map konfiguráció
nélkül betölti, majd fake hardveren, valódi socketen és ffmpeg encoderrel
ellenőrzi a kép/person/skill adatút és a disconnect utáni demand-release működését.
Az SDK/ER2 képkliens és a kamera-owner indítása nem igényel V3-futást.
Az IMU, LiDAR, Pico és lokális becslő lifecycle-ja továbbra is a residenthez
kötött; ez a vision-leválasztás nem váltja ki azokat vagy a Motion Core-t.

A [motion adapter](../v3/adapters/motion_interface.py) fordítja a szemantikus
SDK-műveleteket a meglévő canonical providerre. A production backend továbbra
is V3; a régi diagnosztikai skillek provider-specifikus API-ja kompatibilis marad.

`./r rc SECONDS` → `skill.run(room_cruise)` → mentett
[Room Cruise](../robot_skills/room_cruise.py) → host behavior acceptance →
canonical CommandGateway → változatlan Nav2/RPP/L12/Pico.
Az önálló természetes nyelvi RC-kérés is mentett skilljavaslatot ad.
A szokásos publikus `behavior.room_cruise`/legacy explore út ugyanerre kerül;
a kifejezett régi host-session kontrollok és összetett behavior-tervek
kompatibilitási útja megmarad. A worker belső behavior-hívása nem indít új skillt.
A CLI csak véglegesített `SUCCEEDED` + `COMPLETED` eredményt fogad el;
a `0`/argumentum nélküli indítás 300 s-os, háttérben felügyelt skill.

Bizonyítás: V3-importot tiltó valódi SDK/socket/worker próba; célzott lifecycle,
megszakítás és canonical mapping tesztek; natív ROS/Pico-szimuláció a mentett
skilllel, 50 Hz MCAP és verified replay. A fizikai robot nem mozgott.
Motormentes élő SDK-státusz, valódi SLAM acquire/release, valamint canonical
zero-output resident boot → külön Nav2-aktiválás → cleanup is futott. Az eredeti
373 live tick mind STOP/0 output; a natív replay MATCH, verify PASS.
A részletes eredmény, artifactok és korlátok a
[2026-12-16-i jelentésben](analysis/20261216_sdk_lifecycle_room_cruise.md) vannak.

## Aktuális validáció és fennmaradó kapu

A [2026-12-15-i RC-kontroll](analysis/20261215_rc_quality.md) megtartotta a
golden alsó hajtásútját és natív navigációját. A host behavior határidő utáni
ALLOW-várását javította: végső HOLD nem hosszabbíthatja meg a már megkezdett
futást az admission-watchdogig. A 60 s-os élő próba COMPLETED, 16,598 m,
0,277 m/s, négy elért cél, MCU-fault és lokalizációs HOLD nélkül;
teljes 50 Hz-es capture és verified replay MATCH. Ez nem új golden-elfogadás.
Konkrét maradék: 180 ms Nav2-stale a friss fizikai scan és a ROS scan-adatút
között; a részletes evidence és a célzott következő vizsgálat a jelentésben.

A Follow Person az upstream Jazzy `FollowObject`/Following Server útjára
került; a régi GoalUpdater-tree megszűnt. L6 a személyazonosságot és a natív
guidance eredeti élettartamát fogadja el, nem futtat második követőcontrollert.
A normál stand-off nulla atomikus natív proposalban érkezik, és az L9 rámpáját használja;
STOP, célvesztés és lejárat továbbra is azonnali revokáció. A Following és RC
külön service/lifecycle/bridge hibadomént kapott. Részletek és mért határok:
[Following integráció](analysis/20261216_following_server.md).

A motormentes követési és takarásos ROS-szimuláció natív replayje MATCH.
Az első élő próbában minden motoroutput nulla volt. A képi detekció és L4
közötti geometriahiány, valamint a belépési bizalomküszöb akadályozta a követést;
ez még nem fizikai FP-elfogadás. A személyfúzió a Following bridge saját
PERSON/ROS scan adatútjára került; a tiszta tracker V3 nélkül importálható és
futtatható. Az álló roboton mért önálló perception és az első új 12 s-os
mentett FP-skill működött; a felhasználó túl lassúnak találta. A 0,519 m-es
becsült út mellett kilenc action-dispatch látszott, sensor-hold nélkül.
A várakozó képek FIFO-blokkolását javítottuk, de az élő megállások oka még
nem bizonyított. A következő 20 s-os próbán a felhasználó szerint követett,
de gyakran megállt; mind a tizenegy hold céladat-lejárat volt. Álló emberrel
a megkötés utáni követési adat folyamatos volt. A detektor bilineáris
előfeldolgozásra váltott, ugyanazon képen kedvezőbb pontszámmal; élő hatása
még mérendő. A mozgásminőség, az L4 teljes kivezetése és a minimális
Motion Core továbbra is hátralévő munka; új 60 s-os RC/FP elfogadás nincs.
Élő futásnál 5 Hz capture használatos; az 50 Hz-es szimulációs replay nem
bizonyítja az élő rögzítés terhelésfüggetlenségét.

A részletes source-, teszt-, szimulátor/replay- és live evidence a
[navigációs minőség jelentésében](analysis/20261209_navigation_quality.md) van.
A golden eredeti MCAP-je és reprodukálható forrás/config állapota a
`runtime/captures/references/20261209_rpp120_golden/` alatt megmarad;
a 60 s-os referencia külön marad. Mindkét élő capture teljes a kért 10 Hz-en,
nem exact tick-replay input. A felhasználó kifejezett golden-lezárása után
nem indult további fizikai próba. Ezen a végső állapoton nincs új 240 s-os futás.

A golden 13 coverage-célból ötöt elért, hetet sikertelenként cserélt, egy még
aktív volt az időkorlátnál. A 104-es célok után 0,15–0,35 s-on belül új cél
látszott; a kiválasztás nem fizikai érkezés. Egy bounded custom recovery
valós transzlációval és path-progresszel helyreállt. A 143 külön rögzített
natív RPP collision WARN bizonyítja a követési ütközés-előrejelzést; a valódi
akadály, costmap-eltérés és saroklevágás közötti gyökérok még nincs szétválasztva.

Konkrét maradék: 12 automatikusan helyreálló MCU missing-edge epoch és három
lokalizációs HOLD, összesen 1,340 s. Kettő elöregedett scan–scan ellenőrzés,
egy 40 ms-os HOLD a headinget korlátozó IMU-adatkor miatt történt. Nincs
terminális runtime-hiba vagy USB-owner-vesztés. Az alsó mozgásrendszer nem változott.
A golden a felhasználó által elfogadott mozgásminőségi referencia; nem jelenti
minden metrika vagy az összes Pico előtti futás számszerű felülmúlását.

Nem cél minden elméleti hiba előzetes megoldása vagy ipari üzembiztonság.
A hosszú távú drift, egzakt jelen idejű joint map-kovariancia, független
chassis-ground-truth, maximális encoder-terhelés, fizikai akadály-STOP/kifutás
és összehasonlítható teljes CPU/RSS A–B továbbra is külön mérési kérdés.
