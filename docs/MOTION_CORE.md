# Motion Core

2026-12-26-i source-check. Az aktív full-Nav2 production kompozíció a
[`MotionCore`](../r2b4_motion/core.py) osztályt használja. Ez valódi vezérlési
átkötés; V3 runtime/resolver/CLI kompatibilitási burkolatok megmaradtak.
A [GOLDEN roadmap](AGENTIKUS_KEPESSEGEK.md) szerint csak igazolt K-kritérium
vagy működési/safety-hiba miatt változtatandók; teljes kivezetésük nem külön feladat.

A Core lezárt immutable `TickInputs`-ot fogyaszt, `TickResult`-ot állít elő,
és a `FinalSafetyGate` egyszer hívja a befecskendezett final portot. A modul
V3-import nélkül indul. A shared DTO-k owning forrása
[`r2b4_motion.contracts`](../r2b4_motion/contracts/); a régi importhelyeken
egyelőre azonos típusokra mutató kompatibilitás marad, második implementáció nélkül.

Az aktív trace sorrendje `L1,L2,L3,L5,L6,L7,L8,L9,L10,L11,L12`.
`TickTrace.stage_order` ezt kifejezetten rögzíti; hiánya a történeti V3
L1–L12 sorrendet jelenti. Nincs üres vagy mesterséges L4-kimenet.

| Határ | Feladat |
| --- | --- |
| Input admission és state acceptance | Eredeti idő/sorrend/health, külső EKF és scan-posterior ellenőrzése |
| Command | Canonical gateway kérés, mission identity és STOP |
| Guidance admission | Natív Nav2/Following javaslat identity, generation és abszolút lejárat ellenőrzése; TELEOP lokális command |
| Motion | Egy objective, fizikai envelope/rampa, differenciálkinematika |
| Final | Kerékcél/lease/MCU-permit és független health/LiDAR/latch safety |

Nincs világmodell, occupancy-map, trajectory rollout, ROS-várakozás,
detektor vagy második követőcontroller. FACE ugyanazon külső személy-ownerből
kap eredeti target evidence-t, mint FP, és csak nulla transzlációjú javaslatot
fogad el. Lejárat vagy target/worker-váltás nem válik új mozgásengedéllyé.

Az önálló native producer `odometry_generation` mezője az eredeti becslő
epochja. Core-újraindítás nem helyezi át a fizikai koordinátarendszert.
Control-időrés megszünteti a folytonossági/mozgási jogot, de nem gyárt új
odom-epochot. Az eredeti source idő és generáció változása fail-closed.
A mező nélküli történeti input megőrzi korábbi generációértelmezését.

Az aktív L3 a natív EKF és SLAM eredményét fogadja el: nincs második
kerék/IMU-becslés, sodródásnövelés, relatív scan-alapú slip-/yaw-minősítés vagy
kovarianciaküszöbös GOOD/DEGRADED váltás. A natív kovariancia megmarad;
`in_local_frame()` az eredeti EKF-kovarianciát adja. A map–odom kompozíció és
konzervatív kovarianciatranszport csak reprezentáció, nem új lokalizációs mérés.
Az eredeti mérési idő, owner-/odom-/SLAM-generáció, frame, folytonosság és
globális anchor frissessége továbbra is ellenőrzött. Az odom/TF közvetlen
producerútját ez nem váltja ki.

L6 és L9 azonos használhatósági feltételt fogyaszt: helyi `LOST` vagy törött
folytonosság tilt; map-mozgáshoz friss, `GOOD` globális anchor kell. A helyi
`DEGRADED` címke nem töröl kérést és nem vezet be sebesség-/gyorsulásszorzót.
Valódi átmeneti kieséskor az azonos generációjú kérés megmarad, a kimenet nulla;
resume csak a hold utáni friss controller-javaslatból lehetséges. STOP, hibás
frame vagy folytonosságvesztés továbbra is elengedi a kérést. A korábbi
L9-szorzómezők csak történeti capture-konfigurációk dekódolásához maradtak meg.

`checkpoint()` a legelső tick előtt is érvényes (`engine_last_context=None`).
`restore()` és `run_tick()` ugyanazt a döntést adja ugyanarra az előállapotra
és lezárt inputra. Az 5 Hz-es flight recorder csak a kért minták előtti
checkpointot veszi át, és a replayer minden megőrzött döntést önállóan,
kétszer számol újra. A köztes tickeket nem interpolálja.

A Core még nem a végleges minimális változat: a régi, bounded state-acceptance
pose-history-ja és az offline PWM-replay opcionális útja megmaradt.
Ezek további szűkítése és a runtime/host V3-függőségeinek megszüntetése
fennmaradó feladat. A közös [resolver](../r2b4_orchestration/config.py) és
konfigurációtípusai már V3-import nélkül használhatók, a végrehajtó L4/L6
algoritmusait nem töltik be. Az aktív Pico konfiguráció nem ad host speed-map/PI
konfigurációt a Core-nak; a kerékszervó a Pico-ban marad.

Validáció: [Core regression](../tests/packs/feature/test_motion_core.py),
[Nav2 integration](../tests/packs/feature/test_nav2_control_integration.py),
[sampled replay](../tests/packs/deep/test_sampled_core_replay.py).
Ezek szoftveres határokat bizonyítanak. Az első közös ROS-szimulációk és az
álló fizikai capture eredményei az [iterációs jelentésben](analysis/20261218_motion_core_owner_flight_recorder.md)
vannak. A végleges topológia 60 s-os RC elfogadása külön kapu.
