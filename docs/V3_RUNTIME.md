# V3 runtime és alrendszerek

[Dokumentációs térkép](README.md) · [GOLDEN roadmap](AGENTIKUS_KEPESSEGEK.md).
Aktív Core/legacy határ ellenőrzése: 2026-12-26; ez source/config, nem új fizikai mérés.
A tartós végrehajtási és safety-garanciákat a
[robotalkotmány](../ROBOT_ALKOTMANY.md) rögzíti; ez a lap a jelenlegi
implementációt írja le.

## Production út

```text
r / RobotInterface / host behavior → canonical CommandGateway
                                            ↓
device/compute edge → input closure → TickInputs → Motion Core / FinalSafetyGate → Pico
                              completed értékek → observation → sidecar/MCAP
```

A tényleges resident belépő a [v3_process_runtime.py](../v3_process_runtime.py).
Ez oldja fel a konfigurációt, építi az async command gatewayt, status- és
capture-sidecart, majd a
[hardver-ownert](../v3_hardware_runtime.py) és a
[resident futtatót](../v3_runtime.py) hívja. Aktív Pico + robot_localization
mellett a [native peripheral owner](../r2b4_hardware/peripheral_owner.py)
birtokolja a kerék/IMU/LiDAR/EKF adatútját; a resident kliens. Az encoder és
final port ugyanazon Pico-ownert használja; az aktív configban nincs RP1 fallback.

A [ResidentLiveControlComposition](../v3/composition/resident_live_control.py)
végzi a preflight/lifecycle és a tick inputjainak lezárását. A
[NativeControlComposition](../v3/composition/native_control.py) full-Nav2 ága a
[MotionCore](../r2b4_motion/core.py) egyetlen példányát komponálja. A megmaradt
V3 komponenshandle-ök ugyanarra az állapotra mutatnak. L0 az inputzárás fogalma; nincs külön
`l0.py`-re vagy mindenkori egyetlen fájlra vonatkozó követelmény.

## Rétegenkénti forrástérkép és kompatibilitási trace

Az aktív Core trace `L1,L2,L3,L5,L6,L7,L8,L9,L10,L11,L12`, **L4 nélkül**.
Az alábbi V3-nevek logikai határokat és régi explicit módokat is jelölnek;
a Core owning implementációit a [Motion Core](MOTION_CORE.md) írja le.

| Határ | Jelenlegi felelősség | Forrás |
| --- | --- | --- |
| L0 | Megszerzett szenzorértékek, health, command és completion tick-zárása | [multirate reader](../v3/adapters/multirate_inputs.py), [resident composition](../v3/composition/resident_live_control.py) |
| L1 | Acquisition frame és I/O health | [l1_acquisition](../v3/layers/l1_acquisition.py) |
| L2 | Idő/sorrend/trust admission | [l2_admission](../v3/layers/l2_admission.py) |
| L3 | Külső lokális odometria elfogadása, globális LiDAR-fix és map–odom viszony | [l3_state_estimation](../v3/layers/l3_state_estimation.py) |
| L4 | Aktív full-Nav2 Core-ban nincs; régi explicit natív mód/replay lokális tér/temporal memóriája | [l4_world_model](../v3/layers/l4_world_model.py) |
| L5 | Parancsvalidáció és mission lifecycle | [l5_command_mission](../v3/layers/l5_command_mission.py) |
| L6 | Navigációs eredmény elfogadása, progress; módfüggő natív tervezés | [l6_navigation](../v3/layers/l6_navigation.py), [Nav2 acceptance](../v3/layers/_l6_nav2.py) |
| L7 | Egy kiválasztott objective és annak időbeli érvényessége | [l7_motion_selection](../v3/layers/l7_motion_selection.py) |
| L8 | Objective → kinematikai szándék; Nav2 guidance esetén nincs második path tracker | [l8_motion_realization](../v3/layers/l8_motion_realization.py) |
| L9 | Fizikai/sebesség/lokalizációs korlátok és gyorsulási átmenet | [l9_operational_constraints](../v3/layers/l9_operational_constraints.py) |
| L10 | Differenciális kinematika | [l10_chassis_control](../v3/layers/l10_chassis_control.py) |
| L11 | Eredeti m/s kerékcél, lejárat és MCU-permit validálása | [l11_servo_control](../v3/layers/l11_servo_control.py) |
| L12 | Végső health/safety/latch döntés és normál motorírás | [l12_safety_final](../v3/layers/l12_safety_final.py) |

FF/PI/PWM a Picón fut; nincs host kerékhurok. L2 `accepted` egyszer integrálható
adat, `mcu_feedback` friss latest-state. A Pico `latest_measurement()` STOP/CLEAR/ARM
mellett is mérés; motortranzakcióhoz külön permission-qualified `latest()` kell.
Az aktív `robot_localization` külön ROS EKF-je közvetlen acquisition-adatot kap;
L3 ezen az ágon nem futtat natív lokális EKF-et. [Megőrzött bekötési állapot](DECENTRALIZACIO.md).

Az aktív teljes Nav2 Core nem épít L4-et, helyi rolloutot vagy második
FP-controllert. A navigáció és Following külön ROS-ownertől érkező, eredeti
időhöz és missionhöz kötött guidance-ot ad a közös admission/motion/final útnak.
A ROS map/costmap/path nem épül újra a control interpreterben. A natív map/rollout
más explicit konfigurációhoz és régi replayhez megmaradt; nem automatikus
Nav2-fallback. Részletek: [Nav2](NAV2_PLANNER.md).

## Device és runtime élek

| Él | Production source / transport | Megjegyzés |
| --- | --- | --- |
| Encoder | [Pico owner](../v3/adapters/pico_drive_process.py), [cached source](../v3/adapters/pico_encoder.py) | MCU signed count, eredeti idő/ablak, velocity-valid és integrity. |
| BNO055 | [process_imu_device](../v3/adapters/process_imu_device.py), [bno055_device](../v3/adapters/bno055_device.py), [live_imu](../v3/adapters/live_imu.py) | Busz/driver a gyermekben; calibration és rate/heading minőség nem azonos. |
| RPLIDAR C1 | [process_lidar_port](../v3/adapters/process_lidar_port.py), [SLAMTEC SDK](../v3/adapters/slamtec_lidar.py) | Közvetlen raw safety; külön deskew/perception és globális SLAM-ág. |
| Lokális odometria | [bounded source](../v3/adapters/robot_localization.py), [ROS bridge](../v3/robot_localization_bridge.py) | Kerék/IMU → `ekf_node` → lezárt `local_odometry`; eredeti forrásidők, fallback nélkül. |
| SLAM/Nav2 | [SLAM transport](../v3/adapters/slam_toolbox_transport.py), [Nav2 client](../v3/adapters/nav2_navigation.py) | Bounded kompakt lezárt eredmény; [ROS-leltár](ROS2_COMPONENTS.md). |
| Kamera/személydetektor | [vision_owner](../r2b4_perception/vision_owner.py), [process_vision_port](../v3/adapters/process_vision_port.py) | V3-tól független igényvezérelt owner; [perception](PERCEPTION_AND_VOICE.md). |
| Command | [resident_command](../v3/adapters/resident_command.py), [ports.CommandGateway](../v3/ports.py) | Reader/TTL/revision → lezárt command; nem közvetlen mission-state írás. |
| Motor | [Pico owner/final port](../v3/adapters/pico_drive_process.py), [helyi szabályozó](../firmware/pico_drive/src/drive_core.c) | L12-permit, MCU lease/watchdog/STOP; [sebességút](SPEED_PATH_AND_RP1_PWM.md). |
| Observation/status/capture | [observation](../v3/observation.py), [process_sidecars](../v3/process_sidecars.py), [capture_ipc](../v3/capture_ipc.py) | Passzív completed tick/measurement és meglévő ROS/Nav2/SLAM-diagnosztika; nincs LiDAR-owner → capture csatorna; [flight recorder](FLIGHT_RECORDER_P0.md). |

## Idő, recovery és korlát

A névleges tick 20 ms. Ez konfiguráció, nem mért worst-case garancia. Freshness
az eredeti mérésből számítódik; worker completion, collector receipt és tickbeli
láthatóság külön időpont. Generation/sequence/revision és mission/frame identity
a stale vagy korábbi worker eredményének elutasítását szolgálja. A transport
és adapterenkénti határok: [config](CONFIGURATION.md), [async capability](../v3/async_capability.py).

Capability-hiánynál a megtartott mission, zero-motion HOLD, STOP és terminal FAULT
eltérő eredmény. A host behavior-owner sem szakítja meg a missiont pusztán
biztonságos STOP vagy megfigyelési adatkimaradás miatt. Az eredeti feladat-
és watchdog-deadline megmarad; a hiányzó/stale status nem lesz siker- vagy
mozgásbizonyíték. A [device health policy](../v3/device_health_policy.py), L6/L7 és
L12 konkrét ágai döntik el, mikor folytatható a feladat friss adatból. A Pico friss, egészséges mérés mellett az acquisition/timing/missing-edge revokációt USB-owner kilépése nélkül kezeli. Fél másodperc nulla kimenet után csak új L12-engedély indíthat CLEAR/CONFIRM/ARM-ot; a GOAL-hoz ismét új, aktuális epochú final kell. A LiDAR saját új transporttal és forrásszekvenciával restartolhat capture mellett is. Az encoder és IMU ownernek nincs capture-függősége. Egy korábbi pozitív guidance nem kap új lejáratot a receipt miatt.

A közvetlen LiDAR-safety a fizikai testkörvonaltól mért clearance-t használja,
nem az optikai origótól mért sugártávolságot. A konfigurált küszöb és a frissességi
kapu nem bizonyít minden akadályra teljes érzékelést vagy fizikai megállási távolságot.
Replay-egyezéshez az adott módhoz tartozó lezárt input/state/config kell;
[a bizonyítási határokat](../ROBOT_ALKOTMANY.md#validáció-és-bizonyítási-határok) külön kell értelmezni.
