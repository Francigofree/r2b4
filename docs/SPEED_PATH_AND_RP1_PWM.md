# Sebességút, Pico-szervó és kalibráció

[Dokumentációs térkép](README.md) · [konfiguráció](CONFIGURATION.md) · [hangolás](MOTION_TUNING.md)

2026-12-09-i source/config: az aktív provider Pico 2 W. A host kerékcélt és
L12-engedélyt ad; a helyi encoder-becslés, FF/PI/PWM a Picón fut. A host final
duty mezői `None`; az MCU `applied_sequence/output_applied_us` és output-ppm
adata alkalmazási evidence, nem független kerékmozgás- vagy chassis-mérés.
A [megőrzött decentralizációs állapot](DECENTRALIZACIO.md) külön kezeli a korábbi
fizikai elfogadást; a program felfüggesztve, az [aktív irány GOLDEN](AGENTIKUS_KEPESSEGEK.md).
K03 mozgásminőség és K06 követés az elfogadott RC/FP alapból indul; a natív
dinamikai mérés és a független fizikai referencia mérési szerződése a roadmapben van.
A fájlnévben megmaradt RP1 [korábbi mérései](history/20261116_19_pwm_encoder_validation.md)
nem a Pico kalibrációs eredményei.

## Sebességút

| Határ | Jelenlegi szerep / source |
| --- | --- |
| Kérés → mission | [Command ingress](../v3/adapters/resident_command.py), [L5](../v3/layers/l5_command_mission.py): cap, TTL és mission |
| Nav2 javaslat | [Natív RPP config](../conf/nav2_planner.yaml), [ROS bridge](../v3/nav2_navigation_bridge.py): pályakövetés/collision check, külön mission-sebességkorlátok és csak csökkentő, görbülettartó határillesztés |
| L6/L7 | [Nav2 acceptance](../v3/layers/_l6_nav2.py), [motion selection](../v3/layers/l7_motion_selection.py): lineage, frissesség, egy objective |
| L8 | [Motion realization](../v3/layers/l8_motion_realization.py): objective realizáció; Nav2 útban nincs második steady wheel projection/path tracker |
| L9 | [Operational constraints](../v3/layers/l9_operational_constraints.py): közös fizikai envelope és stateful gyorsulási átmenet |
| L10 | [Kinematika](../v3/layers/l10_chassis_control.py): bal/jobb = v ∓ ω·nyomtáv/2, felfelé clamp nélkül |
| L11 | [Servo control](../v3/layers/l11_servo_control.py): m/s cél, eredeti authority/lejárat és MCU identity; nincs host FF/PI |
| L12 / output | [Safety](../v3/layers/l12_safety_final.py) → [Pico final port](../v3/adapters/pico_drive_process.py): végső hostengedély → helyi lease/FF/PI/PWM |

A ROS proposal acceleration és az L9 végrehajtott fizikai rámpája eltérő
modell. A kerékminimum alatti tartós célt nem lehet dokumentációs capemeléssel
megoldani. A `startup_pwm` kalibrációs metadata, nem automatikus indulási boost.
Az MCU scalar velocity-valid és az ép signed count külön evidence;
egyik hiánya sem indokol automatikus PI-emelést vagy watchdog-lazítást.

A [DRC1 config](../v3/adapters/pico_drive_config.py) ugyanabból a feloldott
snapshotból adja a négy Speed Map görbét, PI-t és időkorlátot a
[helyi szabályozónak](../firmware/pico_drive/src/drive_core.c).
Konfigurált szervóperiódus 1 ms, maximális lease 100 ms; az eredeti cél lejárata
ezt tovább szűkíti. STOP visszavonja a pending mozgást, a folyamatos count-mérést
nem törli. USB/ACK nem hosszabbíthatja meg a lease-t.

## Alternatív RP1 output

Az explicit RP1-provider a [host L11 FF/PI](../v3/layers/l11_actuator_control.py)
és [RP1 sink](../v3/adapters/rp1_motor.py) útja; nem automatikus Pico-fallback.
8 kHz, brake PWM és négy hostpin (12/13/18/19) használható; az
[overlay](../deploy/r2b4-pwm-overlay.dts) a PWM0 négy csatornájához rendeli őket.
A sink DT identityt és pinmuxot ellenőriz, ownership lockot tart, előre megnyitott
duty FD-ket használ. STOP/close: normal polarity, enabled, zero duty.

A hardveres PWM túlélhet processzhalált, ezért külön, kizárólag nullázni képes
watchdog figyeli az owner/heartbeat elvesztését. Megakadt ownert identity alapján
megállíthat, majd nulláz; nem második pozitív motorwriter.
Ez nem külső hardveres watchdog és nem bizonyít egyszerre meghaló control/guardian
melletti fizikai biztonságot.

Telepítési forrás: [install_rp1_pwm.sh](../deploy/install_rp1_pwm.sh).
Leállított canonical runtime mellett overlayt/pinmuxot és bootkonfigurációt kezel;
nem automatikus boot utáni vagy oszcilloszkópos hullámforma-elfogadás.
E dokumentációs feladatban nem futott telepítés vagy hardverpróba.

## Speed Map eszköz

A [wheel_speed_calibration](../tools/wheel_speed_calibration.py) három külön útja:

- `plan`: véges mérési terv, nincs mozgás.
- `run`: canonical SDK/command útján **fizikai mozgás**, külön aktuális engedéllyel.
- `generate`: konkrét lezárt, teljes 50 Hz-es MCAP-ból offline pontok/jelentés.

```bash
python -m tools.wheel_speed_calibration --help
python -m tools.wheel_speed_calibration plan --speeds .15 .19 .26 --duration-s 4 --track-length-m 3 --direction both --output tmp/EGYEDI_SPEED_PLAN
python -m tools.wheel_speed_calibration generate CAPTURE.mcap --required-maximum .45 --output tmp/EGYEDI_SPEED_MAP
```

`both` esetén a megadott szabad hossz mindkét irányra értendő. A mérés stop/fault
után nem folytathatja automatikusan a sweepet. Külön fizikai setup/capture
határokat a generátor nem olvaszthat folytonos encoder-intervallummá.
Hiányos négygörbés evidence nem aktiválható új térkép.

Az új map és PI teljes fizikai tartományának elfogadása a történeti jelentésekből
nem következik. A mechanikai terhelés, encoder-integrity, buszfeszültség,
PWM-hullámforma és becsült sebesség eltérő megfigyelés.
Célzott teszt: [Pico-provider](../tests/packs/feature/test_pico_provider_runtime.py),
[servo/L12](../tests/packs/feature/test_pico_servo_boundary.py),
[kalibrátor](../tests/packs/feature/test_wheel_speed_calibration.py).
