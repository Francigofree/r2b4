# Dátumozott robotikai elemzések

[Dokumentációs térkép](../README.md) · [Bizonyítási határok](../../ROBOT_ALKOTMANY.md#validáció-és-bizonyítási-határok)

2026-12-28-tól a [HOME roadmap](../HOME_KEPESSEGEK.md) a következő irány.
A [GOLDEN funkcionális lezárása](../AGENTIKUS_KEPESSEGEK.md) megőrzi a humán
elfogadást és a mérési korlátokat. A korábbi architektúra-, decentralizációs,
mozgásoptimalizálási és infrastruktúra-javaslatok nem automatikus HOME-feladatok.

Konkrét futások és fejlesztési állapotok; az eredeti eredmények megmaradtak.
A source/config/tuning, tesztszám, parancs és következő lépés az akkori
időszakhoz kötött. Nem a mai production állapot vagy elfogadott roadmap.
A runtime/tmp és külső artifactok elérhetősége nem garantált; hiányuk nem
minősíti át az eredeti mérési állítást újonnan ellenőrzött bizonyítékká.

| Idő / fájl | Téma |
| --- | --- |
| [20270101_home_runs](20270101_home_runs.md) | Öt HOME-capture, SLAM-fixhiányos visszatérés, élő státuszkiesés/CPU2 és célzott LIFE-olvasási javítás |
| [20270101_high_level_ownership](20270101_high_level_ownership.md) | Public Host/Brain/Policy ownership-refaktor, inaktív automatikus forráscsere, motormentes tartós HOME-beszámoló és élő startup-korlát |
| [20261231_home_stabilization](20261231_home_stabilization.md) | Hat december 30-i capture; státuszfájlok tmpfs-bekötése, friss tárgymegfigyelés és activityhez kötött történeti vizsgálati eredmény; motormentes lezárás |
| [20261223_l3_native_acceptance](20261223_l3_native_acceptance.md) | L3 célzott egyszerűsítés; 125 ms-os második IMU-minősítés, natív SLAM-késés, közös capability-kapu és 317 döntéses offline összevetés |
| [20261223_m2_m3_lezaras](20261223_m2_m3_lezaras.md) | M2–M3 közös funkcionális elfogadás; tartós hely-/tárgymemória, automatikus lokalizáció, yaw-javítás, élő futások, 78/78 szemantikus replay és fizikai bizonyítási határok |
| [20261220_semantic_follow_fusion](20261220_semantic_follow_fusion.md) | Külső komponensek rögzített forrású döntése, teljes ROI-fúzió, tartós objektummemória, Lite1 és 5 Hz, mérés/predikció szétválasztása, fizikai visszamérések |
| [20261220_follow_person_startup](20261220_follow_person_startup.md) | Két FP-skill előkészítési timeoutja, CPU/startup scope, passzív fájltól független readiness és külön SDK-előkészítési keret |
| [20261220_follow_person_005312](20261220_follow_person_005312.md) | Visszamérő fizikai futás: fokozódó detektálási rések, eredeti target-lejárat, TF callback-sor; kétlépcsős társítás és motormentes ellenőrzés |
| [20261220_follow_person_capture](20261220_follow_person_capture.md) | Teljes MCAP-feldolgozás, identitás/range/action gyökérokok, külső komponensek összevetése és általános objektum-perception refaktor; külön offline és fizikai elfogadási scope |
| [20261219_decentralizacio_szakmai_ertekeles](20261219_decentralizacio_szakmai_ertekeles.md) | Source-first kritikai audit, reprodukált journal/lifecycle csatolás, moduláris System Validation és szűk lezárási roadmapjavaslat; nem jóváhagyott roadmap |
| [20261218_motion_core_owner_flight_recorder](20261218_motion_core_owner_flight_recorder.md) | L4 nélküli production Core, önálló mérési adatút, megosztott személy-owner, 5 Hz-es döntés-replay, öt ROS/Pico-szimuláció és álló fizikai lifecycle-próba |
| [20261216_sdk_lifecycle_room_cruise](20261216_sdk_lifecycle_room_cruise.md) | Fogyasztói ROS-lifecycle, V3-import nélküli SDK/worker, RC skillút; natív ROS/Pico-szimuláció és motormentes élő ellenőrzés |
| [20261215_rc_quality](20261215_rc_quality.md) | RC/golden összevetés, végrehajtási deadline és relatív scan-éhezés javítása; iterált 60 s live és verified replay, fennmaradó ROS scan-frissességi hiány |
| [20261209_navigation_quality](20261209_navigation_quality.md) | Natív RPP, megőrzött 60 s-os referencia, recovery/célváltás és lokalizációs HOLD vizsgálata; ROS/Pico szimuláció és élő visszamérés |
| [20261209_follow_person_audit](20261209_follow_person_audit.md) | FP production costmap-blokkolás, ROS/Pico személy/takarás szimuláció, evidence-frissesség javítása és motormentes élő vision |
| [20261209_capture_recovery_stabilization](20261209_capture_recovery_stabilization.md) | Capture-független szenzor/Pico-recovery, 30/60/240 s live sorozat; a mért körözés miatt folytatott Nav2-stabilizáció |
| [20261209_nxp_room_cruise](20261209_nxp_room_cruise.md) | NXP-szűrés után három live cruise; 12 s COMPLETED, két 20 s FAILED; recovery-korlát/progress javítás, globális kovariancia HOLD, 11 417 tick MATCH |
| [20261209_nav_drive_acquisition](20261209_nav_drive_acquisition.md) | Nav2-cél, Pico drive-state és encoder-acquisition szétválasztás; három élő próba, 869 tick MATCH, ismételt bal encoder-integritási blokkoló |
| [20261208_room_cruise_decentralization](20261208_room_cruise_decentralization.md) | Room Cruise hold/lease/scan-lifecycle javítás, ROS EKF-es Pico-szimuláció, padlós evidence és encoder-tápellátási blokkoló |
| [20261208_robot_localization_floor](20261208_robot_localization_floor.md) | Aktív ROS lokális EKF, padlós előre/hátra/fordulás, emberi mérés és Pico acquisition fault |
| [20261207_decentralization_pico](20261207_decentralization_pico.md) | Pico integráció első fázis, raw safety leválasztása, eredeti bakos MCAP/replay és timing |
| [20261129_agent_infrastructure_refactor](20261129_agent_infrastructure_refactor.md) | F1–F6 megvalósítás, összehasonlító offline mérések, interop és integrációs validáció |
| [20261129_agent_infrastructure_audit](20261129_agent_infrastructure_audit.md) | Agentikus infrastruktúra: AGENTS, toolok, MCAP–DIAG–Replay–Simulator, forrásalapú audit és rangsorolt javaslatok |
| [20261119_encoder_minimal_probes](20261119_encoder_minimal_probes.md) | Encoder: minimális production szondázás |
| [20261118_runtime_cpu_ros_edges](20261118_runtime_cpu_ros_edges.md) | CPU-refaktor: a két production ROS bridge executor-költsége |
| [20261118_runtime_cpu_encoder_host_lidar](20261118_runtime_cpu_encoder_host_lidar.md) | Élő CPU-refaktor: encoder, host és LiDAR |
| [20261118_room_cruise_localization_hold](20261118_room_cruise_localization_hold.md) | Room Cruise: rövid localization HOLD után felesleges újraindulás |
| [20261118_encoder_stops_and_recovery](20261118_encoder_stops_and_recovery.md) | 2026-11-18: encoder-jelcsend, hibás nulla sebesség és recovery |
| [20261117_capability_recovery](20261117_capability_recovery.md) | Szenzor- és Nav2-helyreállítás, 2026-11-17 |
| [20261115_runtime_cpu_reuse](20261115_runtime_cpu_reuse.md) | Production runtime CPU: azonos számítások újrahasznosítása |
| [20261115_room_cruise_motion_quality](20261115_room_cruise_motion_quality.md) | Szobacirkálás: sebesség és mozgásminőség — 2026-11-15 |
| [20261115_navigation_simulator_stability](20261115_navigation_simulator_stability.md) | Navigációs stabilitás — 2026-11-15 |
| [20261115_amr_room_cruise](20261115_amr_room_cruise.md) | Room Cruise: célfolytonosság és blokkoló napló-I/O |
| [20261114_smac_mppi_room_cruise](20261114_smac_mppi_room_cruise.md) | Smac/MPPI Room Cruise — 2026-11-14 |
| [20261114_rc_navigation_stability](20261114_rc_navigation_stability.md) | RC navigáció stabilizálása — 2026-11-14 |
| [20261113_navigation_stability](20261113_navigation_stability.md) | Navigációs stabilitás — 2026-11-13 |
| [20261113_navigation_followup](20261113_navigation_followup.md) | Room Cruise stabilizálás és életciklus — 2026-11-13, esti folytatás |
| [20261111_nav2_lifecycle_room_cruise](20261111_nav2_lifecycle_room_cruise.md) | Nav2 lifecycle, diagnosztika és Room Cruise — 2026-11-11 |
| [20261110_ros2_frontier_exploration](20261110_ros2_frontier_exploration.md) | ROS2 frontier exploration — 2026-11-10 |
| [20261109_full_nav2_migration](20261109_full_nav2_migration.md) | Teljes Nav2 átállás — 2026-11-09 |
| [20261108_slam_missing_returns](20261108_slam_missing_returns.md) | SLAM: hiányzó LiDAR-visszaverődések hibás illesztése — 2026-11-08 |
| [20261108_nav2_live_roomcruise](20261108_nav2_live_roomcruise.md) | Nav2 és Room Cruise élő ellenőrzés – 2026-11-08 |
| [20261107_amr_navigation_development](20261107_amr_navigation_development.md) | Pozícióbecslés, SLAM és Nav2 – 2026-11-07 |
| [20261106_navigation_map](20261106_navigation_map.md) | Navigáció és térképi bizonytalanság – 2026-11-06 |
| [20261105_motion_quality](20261105_motion_quality.md) | Room Cruise és 5 Hz-es 2D helyzetkép – 2026-11-05 |
| [20261104_room_cruise_navigation_validation](20261104_room_cruise_navigation_validation.md) | Room Cruise navigációs validáció – 2026-11-04 |
| [20261103_room_cruise_navigation_validation](20261103_room_cruise_navigation_validation.md) | Room Cruise navigáció: 2026-11-03 |
| [20261016_room_cruise_start_failure](20261016_room_cruise_start_failure.md) | Room Cruise indítási hiba — 2026-10-16 20:43 |
| [20261016_room_cruise_runs](20261016_room_cruise_runs.md) | Room Cruise: 2026-10-16 19:21 és 19:23 |
