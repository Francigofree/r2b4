# Motormentes mozgás- és konfigurációs kísérletek

[Dokumentációs térkép](README.md) · [hangolási paraméterek](MOTION_TUNING.md) ·
[teljes ROS-szimulátor](LOCAL_NAVIGATION_SIMULATOR.md)

Ez az oldal a meglévő offline eszközöket írja le. Nem fejlesztési roadmap,
nem automatikus configtelepítés és nem fizikai mozgásengedély.

## Natív konfigurációs kísérletek

A `./r tune simulate` a [motion tuner](../tools/tuners/r2b4_motion_tuner.py)
útja. A [DifferentialDriveExperiment](../r2b4_orchestration/motion_simulation.py)
virtuális kerék/PWM plantet és szenzort kapcsol a canonical V3-hoz. Kalibrált
Speed Map, PI, geometria és L9 korlát is szerepel; a plant dinamikája
modellfeltevés. A source-ban létező natív navigation út mérése nem automatikusan
az aktív Nav2/MPPI viselkedésének mérése.

```bash
./r tune simulate --list-scenarios
./r tune simulate --scenarios straight,straight_asymmetric --replay --output tmp/EGYEDI_MOTION
./r tune simulate --override docs/examples/motion_tuning_angular_gain.json --replay --output tmp/EGYEDI_GAIN
./r tune roomcruise --help
./r tune auto --help
```

Az `--override` fájl `R2B4_OFFLINE_CONFIG_OVERRIDE_V1` sémájú overlay,
nem módosítja a production configot. Azonos scenario/seed/plant mellett a
baseline és a változat külön capture/eredményt kap.
A [RoomCruise tuner](../tools/tuners/r2b4_roomcruise_tuner.py) régi natív
rolloutváltozatokhoz hasznos; full Nav2 tuninghoz a
[ROS simulator](LOCAL_NAVIGATION_SIMULATOR.md) owning útját kell választani.

## Mit jelent a mérés?

| Eredmény | Határ |
| --- | --- |
| L9 referencia ↔ következő L3 becslés | Időben párosított tracking/RMSE; nem független chassis-ground-truth |
| Virtuális plant út/collision/cél | Független a V3 becsléstől, de csak a megadott modellben igaz |
| Canonical replay MATCH | Ugyanazon lezárt input/state/config reprodukciója |
| Páros javulás | Azonos feltételek és megadott oracle mellett mért delta |
| Holdout | Külön környezeten vizsgált regresszió; nem minden valós szoba lefedése |

Frame/generation/quality/recording-gap fölött a metrika nem feltételez folyamatos
mozgást. A command, actuator, localization, safety és coverage külön mérendő.
A [navigation autotuner](../tools/tuners/r2b4_navigation_autotuner.py) eredeti
capture-hez és explicit train/holdout sorhoz kötött surrogate kísérleteket futtat;
nem tanulja ki egy 5 Hz-es capture-ből a teljes környezet fizikáját.

## LCE-kapcsolat

A `learning.trial/compare/read` a [közös learning owner](../r2b4_orchestration/learning_tools.py)
felülete. A visszajelzés a konkrét checket, source/skill bindingot, replayt és
artifactot követi. A `learning.live_plan` csak terv; a live feedbackhez külön
eredeti fizikai capture kell. Részletek: [skillfejlesztés](SKILL_DEVELOPMENT.md).

Korábbi bizonyítás: [2026-10-14](history/20261014_motion_experiments.md).
Aktuális eszközhasználat előtt `./r help tune` és a konkrét parser/source
ellenőrzendő. A kísérlet sikere nem változtatja meg a
[validáció és mozgásengedély](../ROBOT_ALKOTMANY.md#validáció-és-bizonyítási-határok) meglévő határait.
