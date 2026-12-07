# Sebességút, RP1 PWM és kalibráció

[Dokumentációs térkép](README.md) · [konfiguráció](CONFIGURATION.md) · [hangolás](MOTION_TUNING.md)

Ez a lap a 2026-11-25-i source/config működését írja le; a korábbi fizikai
mérések [külön történeti lapon](history/20261116_19_pwm_encoder_validation.md) vannak.
A konkrét backend és gain nem architekturális előírás.

**Aktuális kiegészítés, 2026-12-07:** a kiválasztott provider Pico 2 W.
L11 [typed m/s célt](../v3/layers/l11_servo_control.py), L12 végső engedélyt
ad; helyi FF/PI/PWM a Picón fut. Host final duty mezői ebben az ágban `None`;
fizikai kimenetet az MCU `applied_sequence/output_applied_us` és output-ppm
visszajelzése bizonyít. A lent leírt RP1 külön alternatív provider, nem az aktív
konfiguráció. [P0 javítás és további terv](DECENTRALIZACIO.md).

Fejlesztési irány: [Pico → LiDAR → AMR terv](PICO2W_HAJTAS_INTEGRACIOS_TERV.md),
2026-11-29. Az alább leírt RP1-út az átállás előtti baseline; további
RP1-fejlesztés nincs. A teljes kétkerék-szervó egy Pico 2 W-re kerül,
hostoldali második PI és automatikus RP1-fallback nélkül. Ez még terv;
az aktív config és a következő rendszerleírás nem változott.

## Sebességút

| Határ | Jelenlegi szerep / source |
| --- | --- |
| Kérés → mission | [Command ingress](../v3/adapters/resident_command.py), [L5](../v3/layers/l5_command_mission.py): cap, TTL és mission |
| Nav2 javaslat | [MPPI adapter](../deploy/nav2_wheel_adapter/controller.cpp), [wheel projection](../deploy/nav2_wheel_adapter/wheel_projection.hpp), [critic](../deploy/nav2_wheel_adapter/wheel_critic.cpp): steady kerékmegvalósíthatóság és costmap-újraellenőrzés |
| L6/L7 | [Nav2 acceptance](../v3/layers/_l6_nav2.py), [motion selection](../v3/layers/l7_motion_selection.py): lineage, frissesség, egy objective |
| L8 | [Motion realization](../v3/layers/l8_motion_realization.py): objective realizáció; Nav2 útban nincs második steady wheel projection/path tracker |
| L9 | [Operational constraints](../v3/layers/l9_operational_constraints.py): közös fizikai envelope és stateful gyorsulási átmenet |
| L10 | [Kinematika](../v3/layers/l10_chassis_control.py): bal/jobb = v ∓ ω·nyomtáv/2, felfelé clamp nélkül |
| L11 | [Actuator control](../v3/layers/l11_actuator_control.py): négygörbés Speed Map feed-forward és minősített feedback PI |
| L12 / output | [Safety](../v3/layers/l12_safety_final.py), [motor composition](../v3/composition/motor_output.py), [RP1 sink](../v3/adapters/rp1_motor.py): egyetlen normál pozitív writer |

A ROS proposal acceleration és az L9 végrehajtott fizikai rámpája eltérő
modell. A kerékminimum alatti tartós célt nem lehet dokumentációs capemeléssel
megoldani. A `startup_pwm` kalibrációs metadata, nem automatikus indulási boost.
Gyenge encoder velocity-fit és accepted edge-liveness külön tény;
ebből nem következik automatikus PI-emelés vagy watchdog-lazítás.

## Alternatív RP1 output

RP1 választásakor 8 kHz, brake PWM és négy hostpin (12/13/18/19) használható; az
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
Célzott teszt: [RP1](../tests/packs/feature/test_v3_rp1_motor.py),
[kalibrátor](../tests/packs/feature/test_wheel_speed_calibration.py).
