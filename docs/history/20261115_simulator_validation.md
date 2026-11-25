# Navigációs szimulátor — 2026-11-15-i evidence

> Történeti fejlesztési/mérési feljegyzés. Az állítások és tervek az eredeti
> időszakra vonatkoznak; nem aktuális üzemeltetési utasítások és nem új validáció.
> Az artifactok elérhetősége hostfüggő. [Mai dokumentáció](../README.md),
> [történeti mutató](README.md).

## Fejlesztési ellenőrzés, 2026-11-15

- Új célzott pack: **8 PASS**; canonical `./r test`: **14 PASS**.
- Valódi Pi/ROS/SLAM/Nav2, motormentes LiDAR-kieséses integráció:
  **PASS**, 60 aktív tick, 0 ütközés, virtuális végső STOP és megállt test.
  Futás (`../../tmp/nav_sim_final_9mxqxv6u/evidence/run/result.json`; hiányzó helyi artifact).
- Ugyanennek a teljes **242 tickje natív replay MATCH**, ismételt trace-egyezéssel.
  Replay (`../../tmp/nav_sim_final_9mxqxv6u/evidence/run/replay.json`; hiányzó helyi artifact).
- Közvetlen MCAP → explicit compiler **COMPLETE**, source integrity **COMPLETE**,
  321 üzenet; navigation, navigation_root_cause és motion_performance riport.
  Elemzés (`../../tmp/nav_sim_final_9mxqxv6u/analysis/analysis.json`; hiányzó helyi artifact).
- Valódi 5 Hz-es mintavett capture-re a célzott teszt
  **BLOCKED / CAPTURE_INCOMPLETE** replay-t bizonyít.
- A 20 s-os, 1 m-es célteszt **FAIL** maradt: 0.0412 m megtett út,
  0.9589 m végső célhiba, 0 ütközés, replay MATCH.
  Sikertelen navigáció (`../../tmp/nav_sim_05wmht5f/run/result.json`; hiányzó helyi artifact).
  Ez reprodukálható vizsgálati helyzet; a navigációs ok nincs bizonyítva/javítva.
- A régi `test_skill_motion_simulation.py` opcionális packban **8 FAIL / 13 PASS**:
  a legacy L6 backend összeállítása full-Nav2 módban tiltott, a régi skill-plant
  pedig Nav2 provider nélkül nem kap navigációs útmutatást. Ez a pack jelenlegi
  production konfigurációval nincs összhangban; a fejlesztés nem állította át
  emiatt az aktív konfigurációt.

Nem futott teljes release, többórás RC-stressz, minden recovery/lifecycle fault,
valódi paraméterjavulást igazoló teljes keresés vagy fizikai mozgásteszt.
A felhasználó meglévő `conf/nav2_planner.yaml` módosítása tartalmilag megmaradt.

## Navigációs javítások utáni ellenőrzés

A fenti fejlesztési alapállapotot követő source-first vizsgálat az odometria
szimulációs minősítését, a tickhatáron érkező Nav2 completiont, lifecycle
completion-időt és recovery-határidőt javította. Az 1 m-es célteszt PASS,
a Nav2-kiesés és a controller rövid felfüggesztése után a mozgás folytatódott;
a teljes szimulációs capture-ek replaye MATCH. Az aktív FollowPath ACK-budget
200 → 500 ms változása külön dokumentált, a fizikai safety változatlan.

Az MPPI-súlykeresés nem igazolt jobb változatot. A részletes mérés, a sikertelen
kísérletek és az élő MCAP bizonyítási korlátai a
[2026-11-15-i elemzésben](../analysis/20261115_navigation_simulator_stability.md)
találhatók. Az új `max_linear_jerk_mps3` virtuális plant-metrika; nem fizikai
komfort- vagy safety-kalibráció.
