# Mozgási paraméterek és effektív tartományok

[Dokumentációs térkép](README.md) · [konfiguráció](CONFIGURATION.md) ·
[kísérletek](ROBOT_MOTION_EXPERIMENTS.md)

A [ConfigResolver](../v3/config.py) `configuration_diagnostics` nézete
hardverindítás nélkül mutatja a feloldott korlátokat és az árnyékolt mezőket:

```bash
python -m v3.control_cli config
```

Nem minden jelen levő paraméter aktív minden navigation módban.
Teljes Nav2 esetén a Smac/RPP/costmap hangolása a
[Nav2 YAML](../conf/nav2_planner.yaml) és a
[generált geometry/limit override](../tools/nav2_planner.py) része;
a natív rollout pontozása nem ennek másik neve.

## Paramétertérkép

Az utak a [vezerles.json](../conf/vezerles.json) fájlhoz tartoznak.

| Kérdés / owner | Elsődleges mezők | Érvényesség |
| --- | --- | --- |
| Room Cruise / FOLLOW kérési cap | `behavior.roomcruise.*`, `behavior.followperson.*` | Host kérés, mission/platform/kerék tovább szűkíti |
| Nav2 planner/controller | Külön `conf/nav2_planner.yaml`; `_write_geometry` override | Aktív NAVIGATE/EXPLORE ROS út |
| L8 feedback / waypoint | `layers.motion_realization.heading_gain/cross_track_gain/angular_velocity_gain/max_tracking_correction_rad_s`; cruise/distance | Natív realizáció, nem második Nav2 path tracking |
| L9 fizikai rámpa | `layers.operational_constraints.max_v_mps/max_omega_rad_s/max_curvature_rad_per_m/max_acceleration_mps2/max_angular_acceleration_rad_s2` | Coupled kerék/body envelope; hard cap és STOP külön szemantika |
| Lokalizáció használhatósága | [natív state acceptance](../r2b4_motion/state_acceptance.py), [közös capability-feltétel](../r2b4_motion/contracts/localization.py) | Stale/LOST/folytonosságvesztés tilt; helyi DEGRADED nem ad külön L9 sebesség- vagy rámpaszorzót |
| Kerékcél-tartalék | `minimum_target_wheel_speed_mps` | Aktívan 0; a planner és kerékminimum is 0 |
| Pico helyi PI | `layers.wheel_pi.kp/ki/integrator_limit/max_normalized_output` | DRC1 CONFIG viszi az MCU-ra; L11 csak m/s célt validál |
| Natív L6 pontozás | `layers.navigation.*weight`, rollout samples/horizon, progress/clearance | Natív út/FOLLOW/korábbi replay; nem full-Nav2 rollout |
| Natív FOLLOW cél és keresés | `layers.navigation.follow_person_*` | Detection/target freshness, stand-off, heading és bounded search |
| L7 folytonosság | `layers.motion_selection.*` | Objective érvényességét nem hosszabbítja meg |
| Safety | `layers.lidar_safety.*`, `sensor_policy.*` | Mérési/safety policy; nem minőségjavító gain |

A konkrét mezőszemantika a [L6](../v3/layers/l6_navigation.py),
[L8](../v3/layers/l8_motion_realization.py), [L9](../v3/layers/l9_operational_constraints.py),
[L11 servo](../v3/layers/l11_servo_control.py), [MCU-config](../v3/adapters/pico_drive_config.py) és
[WheelMotionLimits](../v3/wheel_motion.py) source-ában található.

## Alacsony sebességű célok

Az operatív kerékminimum, az L9 célminimum-tartalék és az L6 planner minimum
egyaránt **0 m/s**. Nincs 0,15/0,19 m/s-os célvisszautasítás vagy ebből
származtatott pozitív pivotminimum; a mission/platform felső korlátok és a
rámpák változatlanul érvényesek. A Nav2 is nulla kerékminimumot és a fizikai
gyorsulási korlátokat kapja. A lokalizációs recovery fordulási referenciája
külön cél, a meglévő csökkentett szögsebesség-tartományból származik.

A tárolt kalibrációs pontok változatlanok: a 0,08 m/s-os első pont alatt a
maintenance-PWM-ből extrapolálunk, nem hozunk létre új mért pontokat.
A 0,13–0,15 m/s-os scalar velocity-minőségi sáv nem sebességminimum.
A Pico helyi szabályozója saját count/window/velocity-valid evidence-et használ.
Az aktív [ROS EKF-adapter](../v3/robot_localization_bridge.py) ép signed count
időközéből képez vx-et, countkvantálási varianciával; pózt csak a ROS EKF integrál.
A GPIO host-PI és a natív lokális EKF külön konfigurációhoz megmaradt.

`startup_pwm`, `corridor_radius_m` és `encoder_impulzus_per_fordulat` egyes
útvonalakon metadata; a `follow_person_search_step_ns` compatibility mező.
A completion-input mód release-tick mezői nem feltétlenül az aktív scheduler
hangolói. Ezeket a resolver diagnosztikája külön jelzi.

A párosított, azonos scenario/seed/plant kísérlet és külön holdout a meglévő
[tuning toolok](ROBOT_MOTION_EXPERIMENTS.md) feladata. Szimulációs javulás után sem
módosul automatikusan a production config; frissesség/safety küszöb lazítása nem
következik tracking-hibából.
