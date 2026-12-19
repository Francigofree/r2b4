# Korábbi natív navigációs korszerűsítés

A 2026-10-14-i lokális map/rollout munkák
[mérési eredménye](history/20261014_native_navigation.md) történeti evidence.
A korábbi általános megvalósítási és recovery-terv nem a mai aktív navigation út.

Jelenlegi [V3 runtime](V3_RUNTIME.md), [teljes Nav2/Room Cruise](NAV2_PLANNER.md),
[hangolási scope](MOTION_TUNING.md), [fejlesztési határok](../ROBOT_ALKOTMANY.md#validáció-és-bizonyítási-határok).
A natív algoritmus más explicit módokban/replayben továbbra is létezhet;
nem automatikus Nav2-fallback.
[Dokumentációs térkép](README.md).

A jelenlegi fejlesztési sorrendet a 2026-11-29-i
[egységes fizikai refaktorterv](PICO2W_HAJTAS_INTEGRACIOS_TERV.md) adja:
egyetlen Pico 2 W-re kerülő motorhurok, utána gyártói SDK-ra épülő LiDAR-driver
és adatút, végül fúziós/navigációs AMR-elfogadás. A meglévő SLAM Toolbox,
Nav2 MPPI, MCAP, Replayer és Simulator a kiindulópont; új natív navigációs
framework és RP1-fejlesztés nincs tervben. Prioritás és mérési kapu csak azon
a lapon szerepel, itt nem készül második teendőlista.
