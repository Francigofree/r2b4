# Felvételtől a mérhető fejlesztésig

[Dokumentációs térkép](README.md) · [flight recorder](FLIGHT_RECORDER_P0.md)

A meglévő út: observation → MCAP → explicit EVI → DIAG → célzott kísérlet.
Nem jár automatikus tuninggal, configtelepítéssel vagy új robotmozgással.

## Lezárt felvétel feldolgozása

```bash
./r evi CAPTURE.mcap --output tmp/EGYEDI/run.evidence --workers 1
./r evi verify tmp/EGYEDI/run.evidence --source CAPTURE.mcap
./r diag navigation_root_cause tmp/EGYEDI/run.evidence --json
./r diag motion_performance tmp/EGYEDI/run.evidence --json
```

A konkrét capture/output azonosítóit a tényleges fájlokra kell cserélni.
A [compiler](MCAP_EVIDENCE.md) az eredeti source-byte/mező lineage-et őrzi,
a [DIAG](DIAG.md) a rögzített döntési mechanizmust és mért kapcsolatot vizsgálja.
A hiányos capture, a szoftverben elutasított terv és a fizikai elakadás nem ugyanaz.

Az első hibás tick/boundary/érték megkereséséhez a command–mission–navigation
identity, measurement-idő, frame/generation és source-reference együtt kell.
A wall–CPU különbség nem önálló GIL-gyökérok. L3-becslés nem független fizikai mérés.

## Kísérlet kiválasztása

| Nyitott kérdés | Meglévő eszköz |
| --- | --- |
| Skill logikája vagy szemantikus feltétel | [motormentes learning trial](SKILL_DEVELOPMENT.md) |
| Natív motion/kerék/PI vagy régi rollout hangolása | [konfigurációs kísérletek](ROBOT_MOTION_EXPERIMENTS.md) |
| Teljes SLAM/Nav2/frontier/recovery adatút | [ROS navigation simulator](LOCAL_NAVIGATION_SIMULATOR.md) |
| Egy konkrét live fizikai hiba | Meglévő capture/replay elemzése; új motoros próba csak aktuális engedéllyel |

A modellfeltételek, baseline, source/config/seed és a független check az
összevetés része. Történeti capture nem határozza meg a teljes szoba geometriáját,
talajtapadását vagy drive fizikáját.

A `./r tune auto` a [navigation autotuner](../tools/tuners/r2b4_navigation_autotuner.py)
külön offline útja: eredeti capture hash, explicit train/holdout környezetsor,
párosított eredmények és replay. [Surrogate példa](examples/navigation_autotune_surrogate.json).
A `./r sim autotune` teljes ROS-folyamatokat használó másik út. A kettő hatóköre
nem felcserélhető; a pontos opciókat a saját help mutatja.

Nagy eredmény méretkorlátos agent-projekciója omission/pointer/hash mezőket ad;
a teljes artifact marad az authority. Szimulációs javulás nem bizonyít fizikai
javulást vagy élő jitter-csökkenést. További [bizonyítási határok](DEVELOPMENT.md).
