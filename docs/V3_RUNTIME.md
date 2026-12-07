# V3 runtime és alrendszerek

[Dokumentációs térkép](README.md). Ez megvalósítási térkép, 2026-11-25-i
source/config állapot. A [rétegcontract](../STRUKTURALIS_RETEGEK_V3.md) és az
[async contract](../ASZINKRON_RUNTIME_CONTRACT_V3.md) a
[robotalkotmánynak](../ROBOT_ALKOTMANY.md) alárendelt V3 részletspecifikáció;
ez a lap nem rögzít új algoritmust vagy processz-topológiát.

## Production út

```text
r / RobotInterface / host behavior → canonical CommandGateway
                                            ↓
device/compute edge → input closure → TickInputs → L1…L12 → motor writer
                              completed értékek → observation → sidecar/MCAP
```

A tényleges resident belépő a [v3_process_runtime.py](../v3_process_runtime.py).
Ez oldja fel a konfigurációt, építi az async command gatewayt, status- és
capture-sidecart, processzes IMU/LiDAR éleket, majd a
[hardver-ownert](../v3_hardware_runtime.py) és a
[resident futtatót](../v3_runtime.py) hívja. Az lgpio production encoder külön
processzes source; a közvetlen/fake adapterek létezése nem bizonyít live használatot.

A [ResidentLiveControlComposition](../v3/composition/resident_live_control.py)
végzi a preflight/lifecycle és a tick inputjainak lezárását. A
[NativeControlComposition](../v3/composition/native_control.py) állítja össze a
[TickEngine](../v3/engine.py) rétegeit. L0 az inputzárás fogalma; nincs külön
`l0.py`-re vagy mindenkori egyetlen fájlra vonatkozó követelmény.

## Rétegenkénti forrástérkép

| Határ | Jelenlegi felelősség | Forrás |
| --- | --- | --- |
| L0 | Megszerzett szenzorértékek, health, command és completion tick-zárása | [multirate reader](../v3/adapters/multirate_inputs.py), [resident composition](../v3/composition/resident_live_control.py) |
| L1 | Acquisition frame és I/O health | [l1_acquisition](../v3/layers/l1_acquisition.py) |
| L2 | Idő/sorrend/trust admission | [l2_admission](../v3/layers/l2_admission.py) |
| L3 | Lokális encoder/IMU becslés, globális LiDAR-fix és map–odom viszony | [l3_state_estimation](../v3/layers/l3_state_estimation.py) |
| L4 | World snapshot; natív módban lokális tér/temporal memória | [l4_world_model](../v3/layers/l4_world_model.py) |
| L5 | Parancsvalidáció és mission lifecycle | [l5_command_mission](../v3/layers/l5_command_mission.py) |
| L6 | Navigációs eredmény elfogadása, progress; módfüggő natív tervezés | [l6_navigation](../v3/layers/l6_navigation.py), [Nav2 acceptance](../v3/layers/_l6_nav2.py) |
| L7 | Egy kiválasztott objective és annak időbeli érvényessége | [l7_motion_selection](../v3/layers/l7_motion_selection.py) |
| L8 | Objective → kinematikai szándék; Nav2 guidance esetén nincs második path tracker | [l8_motion_realization](../v3/layers/l8_motion_realization.py) |
| L9 | Fizikai/sebesség/lokalizációs korlátok és gyorsulási átmenet | [l9_operational_constraints](../v3/layers/l9_operational_constraints.py) |
| L10 | Differenciális kinematika | [l10_chassis_control](../v3/layers/l10_chassis_control.py) |
| L11 | Speed Map feed-forward, minősített encoder PI, actuator request | [l11_actuator_control](../v3/layers/l11_actuator_control.py) |
| L12 | Végső health/safety/latch döntés és normál motorírás | [l12_safety_final](../v3/layers/l12_safety_final.py) |

A 2026-12-07-i aktív Pico-ágban L11 a
[WheelServoController](../v3/layers/l11_servo_control.py), FF/PI/PWM a Pico
ownere. L2 `accepted` csak egyszer integrálható adat, `mcu_feedback` a még
friss latest-state. A Pico owner `latest_measurement()` útja STOP/CLEAR/ARM és
lease mellett is szolgáltat mérési evidence-t; motortranzakcióhoz külön,
szigorú permission-qualified `latest()` kell. Részletek: [első fázis](DECENTRALIZACIO.md).

Teljes Nav2 módban a composition `mapping_enabled=False` értékkel építi L4-et,
és nem engedélyezi a régi L6 rollout backendet. L4 ekkor bounded health/person
trackinget tart, gridet/structural memoryt nem épít. L6 NAVIGATE/EXPLORE/STOP
esetén a Nav2 acceptance-et hívja; más módot, például FOLLOW-t a natív ágra ad.
A ROS map/costmap/path nem épül újra a control interpreterben. A natív map/rollout
más explicit konfigurációhoz és régi replayhez megmaradt; nem automatikus
Nav2-fallback. Részletek: [Nav2](NAV2_PLANNER.md).

## Device és runtime élek

| Él | Production source / transport | Megjegyzés |
| --- | --- | --- |
| Encoder | [process_encoder_backend](../v3/adapters/process_encoder_backend.py), [gpio_counter](../v3/adapters/gpio_counter.py), [counter_encoder](../v3/adapters/counter_encoder.py) | Source-idő, számlálás, velocity-fit és integrity külön tény. |
| BNO055 | [process_imu_device](../v3/adapters/process_imu_device.py), [bno055_device](../v3/adapters/bno055_device.py), [live_imu](../v3/adapters/live_imu.py) | Busz/driver a gyermekben; calibration és rate/heading minőség nem azonos. |
| RPLIDAR C1 | [process_lidar_port](../v3/adapters/process_lidar_port.py), [rplidar_c1](../v3/adapters/rplidar_c1.py), [latest_lidar](../v3/adapters/latest_lidar.py) | Külön közvetlen safety geometria, lokális perception/relatív mérés és globális backend. |
| SLAM/Nav2 | [SLAM transport](../v3/adapters/slam_toolbox_transport.py), [Nav2 client](../v3/adapters/nav2_navigation.py) | Bounded kompakt lezárt eredmény; [ROS-leltár](ROS2_COMPONENTS.md). |
| Kamera/személydetektor | [vision_owner](../v3/adapters/vision_owner.py), [process_vision_port](../v3/adapters/process_vision_port.py) | V3-tól független igényvezérelt owner; [perception](PERCEPTION_AND_VOICE.md). |
| Command | [resident_command](../v3/adapters/resident_command.py), [ports.CommandGateway](../v3/ports.py) | Reader/TTL/revision → lezárt command; nem közvetlen mission-state írás. |
| Motor | [motor_output](../v3/composition/motor_output.py), [motor_writer](../v3/adapters/motor_writer.py), [rp1_motor](../v3/adapters/rp1_motor.py) | Aktív RP1 backend, külön csak-nullázó watchdog; [sebességút](SPEED_PATH_AND_RP1_PWM.md). |
| Observation/status/capture | [observation](../v3/observation.py), [process_sidecars](../v3/process_sidecars.py), [capture_ipc](../v3/capture_ipc.py) | Passzív kimenet, nagy raw LiDAR közvetlen producer → capture; [flight recorder](FLIGHT_RECORDER_P0.md). |

## Idő, recovery és korlát

A névleges tick 20 ms. Ez konfiguráció, nem mért worst-case garancia. Freshness
az eredeti mérésből számítódik; worker completion, collector receipt és tickbeli
láthatóság külön időpont. Generation/sequence/revision és mission/frame identity
a stale vagy korábbi worker eredményének elutasítását szolgálja. A transport
és adapterenkénti határok: [config](CONFIGURATION.md), [async capability](../v3/async_capability.py).

Capability-hiánynál a megtartott mission, zero-motion HOLD, STOP és terminal FAULT
eltérő eredmény. A [device health policy](../v3/device_health_policy.py), L6/L7 és
L12 konkrét ágai döntik el, mikor folytatható a feladat friss adatból. Egy korábbi
pozitív guidance nem kap új lejáratot a receipt miatt.

A közvetlen LiDAR-safety a fizikai testkörvonaltól mért clearance-t használja,
nem az optikai origótól mért sugártávolságot. A konfigurált küszöb és a frissességi
kapu nem bizonyít minden akadályra teljes érzékelést vagy fizikai megállási távolságot.
Replay-egyezéshez az adott módhoz tartozó lezárt input/state/config kell;
[a bizonyítási határokat](DEVELOPMENT.md) külön kell értelmezni.
