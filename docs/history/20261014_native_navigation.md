# Natív navigáció — 2026-10-14-i evidence

> Történeti fejlesztési/mérési feljegyzés. Az állítások és tervek az eredeti
> időszakra vonatkoznak; nem aktuális üzemeltetési utasítások és nem új validáció.
> Az artifactok elérhetősége hostfüggő. [Mai dokumentáció](../README.md),
> [történeti mutató](README.md).

## Evidence és elfogadás

A normal/escape családok törlése helyett a számítás osztozik: 54 normal ID mögött
40, 108 normal+escape ID mögött 45 különböző geometriai számítás volt a célzott
szintetikus próbákban. A request-local cache nem él át új requestet; más pose,
map, coverage vagy uncertainty új számítást kap.

Helyi offline CPU-mérésben, azonos inputokkal:

| Mérési scope | Előtte → utána | Eredmény |
| --- | --- | --- |
| L4: 96 pontos, 5 Hz scan / 50 Hz control, 7 kör | 352,82 → 320,49 µs/tick | 9,16% kevesebb process CPU |
| L6: sűrű szoba, 25 rollout | 55,59 → 43,46 ms/request | 21,8% kevesebb process CPU |
| L6: escape, 25 rollout | 14,02 → 10,28 ms/request | 26,7% kevesebb process CPU |
| L6: induló margin HOLD, 25 rollout | 11,97 → 9,25 ms/request | 22,8% kevesebb process CPU |

4 800 L4 tick kimenete, három sűrű rollout-scenario és 80 változatos rollout
kimenete egyezett a módosítás előtti source-szal. Ezek réteg-/compute-mérések,
nem teljes robot CPU- vagy live jitter-bizonyítások. A fiatal terv friss
geometriai ellenőrzése szándékosan hozzáad egy bounded ellenőrzést a controlhoz;
annak költsége külön mérendő a worker megtakarításától.

Öt, 100 tickes, késleltetett completionnel futó szintetikus control-körben a
változatlan geometria median thread CPU-ideje 0,110 → 0,110 ms volt. Új, 10 Hz-es
térképrevíziókkal ez 0,119 → 0,723 ms lett: a régi terv új geometriával való
ellenőrzése többe kerül, mint a korábbi ellenőrizetlen cache-olvasás. A bounded
reverse/pivot újraigazolás kis geometriai próbában 0,177/0,148 ms volt. Ezek nem
worst-case vagy hard realtime garanciák; a control költségét és a planner
megtakarítását külön kell látni.

Az új lineage mezők a sekély behavior capture → MCAP → explicit EVI compiler →
DIAG útvonalon is megmaradnak. Az eredeti geometry-captured idő, revision,
source-sequence, goal-selected idő és guidance-expiry együtt vizsgálandó.

```bash
./r test
./r test release
./r test tests/packs/feature/test_v3_lidar_world_model.py
./r test tests/packs/feature/test_v3_rollout_reuse.py
./r test tests/packs/feature/test_v3_cached_geometry.py
./r test tests/packs/feature/test_tools_diag_evidence.py
python3 -m v3.replay replay capture.mcap --output /tmp/v3-navigation-replay.json
./r evi capture.mcap --output /tmp/v3-navigation.evidence --workers 1
./r evi query /tmp/v3-navigation.evidence --field 'expected.layers.L6.motion_validity.*' --limit 20
./r diag navigation /tmp/v3-navigation.evidence --json --no-save
./r diag world_model /tmp/v3-navigation.evidence --json --no-save
```

Mintavett behavior capture nem exact replay evidence; ehhez teljes lezárt input,
completion-láthatóság és megfelelő prefix/checkpoint kell. A megváltozott
geometry-elfogadási döntést érintő történeti capture-nél eltérés várható a régi
kódtól; az algoritmus-újrahasználat változatlan compute-szemantikája ettől külön
ellenőrizhető. Live mozgás vagy fizikai recovery-minőség ezen refaktor offline
validációjában nincs bizonyítva.

A végleges source-on a `./r test release` 23 esetben sikeres volt, a robot-gate-et
is beleértve. Célzott evidence: 37 L4-es eset; 13 rollout-reuse eset; 18 cache/
HOLD/felső-logikai eset; 21 status/MCAP/EVI/DIAG eset; további native L4 checkpoint
replay. A 80 tickes szintetikus, hardware nélküli MCAP teljes, raw evidence-je
hiánytalan, a teljes és checkpointból induló native replay egyaránt `MATCH`.
Az explicit EVI compiler 99 message-et exportált `COMPLETE` státusszal;
source-ellenőrzése `PASS`, a navigation és world_model DIAG alkalmazható, teljes
required coverage-dzsel. Fizikai robotmozgás nem történt.

A helyi mérési/evidence artifactok:

- `/tmp/r2b4-l4-scan-bench-UhJuZOYI/report.md`
- `/tmp/r2b4-l6-rollout-mRO9Eq7H/before.json`, `after.json`
- `/tmp/r2b4-nav-geometry-2g35pmfw/benchmark.json`
- `/tmp/r2b4-nav-geometry-2g35pmfw/navigation_complete.mcap`
- `/tmp/r2b4-nav-geometry-2g35pmfw/replay_full.json`, `replay_checkpoint.json`
- `/tmp/r2b4-nav-geometry-2g35pmfw/navigation.evidence/`
- `/tmp/r2b4-nav-geometry-2g35pmfw/diag_navigation.json`, `diag_world_model.json`

Ezek fejlesztői diagnosztikai outputok; a `/tmp` tartalma nem tartós regressziós
követelmény vagy új workflow authority.
