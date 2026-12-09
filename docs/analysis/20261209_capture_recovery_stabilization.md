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
A közvetlen LiDAR-safety, encoder/IMU frissesség és MCU helyi védelmek
változatlanok. Ez a konkrét lassú szobai próba üzemi ráhagyása, nem mért
fizikai időhibahatár vagy minden sebességre szóló biztonsági elfogadás.

## Validáció és határ

A valódi C motor-modell három hibája (acquisition, timing, missing-edge)
zero-output → cooldown → régi final elutasítása → új engedélyből
CLEAR/CONFIRM/ARM → új GOAL sorozattal helyreállt. A count és idő authorityja
nem ACK vagy capture. Külön tesztek fedik a capture indítás/callback/trigger/
finalize kivételét és a recorder gyermek halálát; ezek nem szakíthatják meg
az ép production futást. A LiDAR/IMU-restart és a megtartott mission korábbi
regressziótesztjei a ténylegesen új transportból származó mérésre várnak.

A live futások eredeti MCAP-jei, scope-ja és mért eredményei az alábbiakban
kerülnek rögzítésre. A mintavett capture nem minden tickre exact replay.
A C modell eredménye nem fizikai encoderjel- vagy elakadásbizonyíték.
