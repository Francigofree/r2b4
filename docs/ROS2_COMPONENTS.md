# Használt ROS 2 komponensek

[Dokumentációs térkép](README.md) · [Nav2 adatút](NAV2_PLANNER.md) ·
[SLAM adatút](SLAM_TOOLBOX_INTEGRACIO.md)

Ez a leltár a 2026-12-08-i production launchert és repository-konfigurációt írja
le. A beállított komponens nem feltétlenül fut; a readiness és az elfogadott
adatfrissesség az adott session állapota. A plugin- és verzióválasztás jelenlegi
implementáció, nem architekturális előírás.

## Komponensek és bekötés

| Komponens | Jelenlegi szerep | Közvetlen source/config |
| --- | --- | --- |
| `robot_localization/ekf_node` 3.8.3 | Aktív lokális állapotbecslő a resident runtime-ban; kerékből test-vx és vy=0, IMU-ból gyro wz; saját TF nélkül | [owner](../v3/adapters/robot_localization.py), [ROS bridge](../v3/robot_localization_bridge.py), [paraméterek](../conf/robot_localization.yaml), [provider](../conf/vezerles.json) |
| SLAM Toolbox `async_slam_toolbox_node` / `localization_slam_toolbox_node` | Online/folytatott mapping vagy mentett posegraph lokalizáció, occupancy map és scanhez kötött globális pose | [launcher](../tools/slam_toolbox.py), [paraméterek](../conf/slam_toolbox.yaml) |
| Karto + Ceres solver plugin | SLAM scan matching/posegraph optimalizálás; saját overlay a solver szálkorlátjához | [build](../deploy/build_slam_toolbox_solver.sh), [patch](../deploy/slam_toolbox-solver-thread-limit.patch) |
| `v3.slam_toolbox_bridge` | Native scan/odom ↔ ROS LaserScan/TF/pose, map mentés és lineage | [bridge](../v3/slam_toolbox_bridge.py), [transport](../v3/adapters/slam_toolbox_transport.py) |
| `nav2_planner/planner_server` | `nav2_smac_planner::SmacPlanner2D` globális útjavaslat | [Nav2 YAML](../conf/nav2_planner.yaml), [indítóparancsok](../tools/nav2_planner.py) |
| `nav2_controller/controller_server` | Natív `RegulatedPurePursuitController`: Smac-pályakövetés, cost/curvature/approach szabályozás, heading és collision check | [aktív YAML](../conf/nav2_planner.yaml), [mission-illesztés](../v3/nav2_navigation_bridge.py) |
| Global costmap | StaticLayer a SLAM `/map`-ből, ObstacleLayer a scanből, InflationLayer | [Nav2 YAML](../conf/nav2_planner.yaml) |
| Local costmap | Gördülő odom-frame costmap, ObstacleLayer + InflationLayer | [Nav2 YAML](../conf/nav2_planner.yaml) |
| Progress/goal checkerek | PoseProgressChecker és StoppedGoalChecker; szög szerinti progress csak explicit célirányszögnél, a célba éréshez mért nyugalom is kell | [alap YAML](../conf/nav2_planner.yaml), [mission-paraméterek](../r2b4_navigation/navigation_bridge.py), [generált override](../tools/nav2_planner.py) |
| `nav2_behaviors/behavior_server` | Wait, Spin, BackUp pluginek; recovery actionök a bridge felügyeletével | [YAML](../conf/nav2_planner.yaml), [recovery-választó](../v3/adapters/room_cruise_recovery.py) |
| `nav2_bt_navigator/bt_navigator` | NavigateToPoseNavigator, ComputePathToPose + FollowPath, egyszeri natív costmap-recovery | [BT XML](../conf/nav2_navigate.xml), [YAML](../conf/nav2_planner.yaml) |
| `opennav_following/opennav_following` | FollowObject: lokális személypozícióból stand-off és SmoothControlLaw követési javaslat; canonical safety mögött | [build](../deploy/build_nav2_following.sh), [YAML](../conf/nav2_planner.yaml) |
| `nav2_lifecycle_manager/lifecycle_manager` | Nav2 configure/activate és bond; a launch-lista servereinek ROS lifecycle ownere | [launcher `_commands`](../tools/nav2_planner.py), [readiness monitor](../v3/adapters/nav2_lifecycle.py) |
| `explore_lite`, `explore_lite_msgs` | EXPLORE mission alatti frontier céljavaslat, mission-gated action relay | [build](../deploy/build_frontier_exploration.sh), [paraméterek](../conf/frontier_exploration.yaml), [relay](../v3/adapters/ros2_frontier.py) |
| `v3.nav2_navigation_bridge` | ROS action/cmd_vel → kompakt V3 guidance; frontier/coverage/recovery és passzív diagnosztika | [bridge](../v3/nav2_navigation_bridge.py), [coverage](../v3/adapters/room_cruise.py) |
| rclpy, tf2, lifecycle/action/message interfészek | ROS kliens, idő/frame korreláció, szolgáltatás/action/status | [SLAM env](../deploy/slam_toolbox-environment.yml), [Nav2 env](../deploy/nav2-planner-environment.yml) |
| diagnostic_updater / diagnostics, rosout | Manager health, bridge health publikálása és ROS-logok passzív megfigyelése | [launcher](../tools/nav2_planner.py), [diagnosztikai adapter](../v3/nav2_diagnostics.py) |
| Fast DDS / RMW | Lokális UDPv4 ROS kommunikáció; Nav2 service response writer várakozási profil | [környezet](../tools/slam_toolbox.py), [Nav2 profil](../conf/nav2_fastdds.xml) |

A BT hibakód szerint egyszer próbál natív global/local costmap-törlést. A bridge
friss local costmap alapján választhat további manővert, és ugyanazon canonical
guidance útra küldi; az opcionális coverage-cél lecserélhető.
A szokásos Nav2 bringup csomagok teljes készlete nem következik a telepített
függőségekből: az indított executable-lista a launcher `_commands` függvénye.
Velocity_smoother és collision_monitor nem szerepel ebben a production launch-listában.
Mentett térkép automatikus lokalizációjakor a SLAM bridge külön, véges
AMCL + map_server inicializálót indít az ugyanebből a mentésből ellenőrzött,
csak olvasott raszterhez. Az AMCL `tf_broadcast=false`, nincs sebességkimenete;
a globális jelöltből `/initialpose` hint lesz, majd friss SLAM-utómérések
egyezése szükséges. A két segédprocessz utána megszűnik. A térkép és a
globális póz authorityja továbbra a SLAM Toolbox. A [natív inicializáló](../r2b4_hardware/global_relocalization.py)
90 s alatt sikert vagy hibát ad; nincs mozgásos keresés.

A közös ROS-környezet explicit XML-profilt ad minden SLAM-, localization-,
Nav2- és Following-gyermeknek: UDPv4, kizárólag loopback interfésszel és helyi
discoveryval. Az RMW `SYSTEM_DEFAULT` módja megtartja ezt a transportválasztást;
a LOCALHOST mód saját SHM-transportot is hozzáadna. A profil kihagyja az offline
reprodukált, node-létrehozást blokkoló SHM-portnyitást; a service writer külön
várakozási profilja továbbra is csak a Nav2 edge-re vonatkozik. A bizonyíték és
a fizikai visszamérés határa az [indulási elemzésben](analysis/20261220_follow_person_startup.md).

A bridge-ek közvetlen ROS interfészcsomagjai: `sensor_msgs` (LaserScan/Imu),
`nav_msgs` (Odometry/OccupancyGrid/Path), `geometry_msgs` (pose/TF/stamped twist és kovariancia),
`nav2_msgs` (navigation/recovery actionök, BT log), `std_msgs`, `std_srvs`
(manager readiness), `lifecycle_msgs` (SLAM lifecycle), `rcl_interfaces`
(paramétertranzakció/log), `diagnostic_msgs` és `explore_lite_msgs`.
A pontos importok a linkelt bridge-ekben, a C++ függőségek a
[package.xml](../deploy/nav2_wheel_adapter/package.xml) és
[CMakeLists](../deploy/nav2_wheel_adapter/CMakeLists.txt) fájlban vannak.
Az összes tranzitív csomagot a lockok sorolják fel; attól még nem lesznek külön
indított production node-ok.

## Frame-ek és adatok

| ROS adat | Forrás / jelentés |
| --- | --- |
| `/r2b4/slam/scan`, `r2b4_laser` | Fizikai scan midpoint-idővel, feloldott extrinsicből |
| `/r2b4/localization/wheel_twist`, `/r2b4/localization/imu` | A localization bridge eredeti időhöz kötött kerék/gyro bemenete; a count-intervallum vx-időpontja annak közepe |
| `/r2b4/localization/filtered` | A `robot_localization` kimenete; bounded snapshotként kerül L0/L2/L3-ba, nincs párhuzamos aktív natív lokális EKF |
| `/r2b4/odom`, `R2B4_ODOM_LOCAL` | L3 által elfogadott lokális odometria eredeti állapotidővel, a SLAM bridge ROS-publikációja; nem visszacsatolt globális pose |
| `/map`, `R2B4_BOOT_ROBOT_MAP` | Futási frame; a tartós geometria külön `map_id`/mentett gráfverzióval kapcsolódik, friss lokalizáció után |
| `/r2b4/relocalization/map`, `/r2b4/relocalization/pose` | Privát, csak olvasott mentett raszter és véges AMCL-jelölt; nem globális póz-authority |
| `base_link` és TF | Robotbázis, odom és map kapcsolata; a név önmagában nem frissességbizonyíték |
| `/r2b4/nav2/cmd_vel` | Controller/behavior stamped velocity; a bridge fogyasztja, közvetlen motorbekötése nincs |
| `/r2b4/nav2/follow_target`, `/r2b4/nav2/follow_proposal` | Eredeti idejű lokális person-pose; egy bounded natív packetben velocity, command/target-idő és stand-off jelölés |
| Global/local costmap topicok | ROS-ownerek és frontier/coverage/recovery fogyasztók; teljes grid nem control input |

## Reprodukció és üzemeltetés

A Jazzy/RoboStack prefixek a `runtime/deps/slam-toolbox` és
`runtime/deps/nav2-planner` alatt vannak. Közvetlen csomagigény:
[SLAM env](../deploy/slam_toolbox-environment.yml),
[Nav2 env](../deploy/nav2-planner-environment.yml). A teljes aarch64 artifact-lista
a [SLAM lock](../deploy/slam_toolbox-linux-aarch64.lock) és
[Nav2 lock](../deploy/nav2-planner-linux-aarch64.lock). A deklarált SLAM 2.8.5,
a rögzített fő Nav2-csomagok 1.3.13 verziójúak. A `robot_localization` 3.8.3
pin ugyanebben a Nav2-prefixben van; az owner a telepített verziót is ellenőrzi.

```bash
micromamba create --prefix runtime/deps/slam-toolbox --file deploy/slam_toolbox-linux-aarch64.lock
micromamba create --prefix runtime/deps/nav2-planner --file deploy/nav2-planner-linux-aarch64.lock
bash deploy/build_slam_toolbox_solver.sh
bash deploy/build_nav2_wheel_adapter.sh
bash deploy/build_frontier_exploration.sh
bash deploy/build_nav2_following.sh
```

Ezek reprodukciós telepítési/build parancsok. A Following build az installed
Jazzy 1.3.13-mal azonos `f4108e5b1c2bce804a1aa0c7be6673a8eb4a1501` upstream
revisiont használja; overlayje `runtime/deps/nav2-following`. A szükséges graceful
control law és docking könyvtárak fordulnak, külön docking node nem indul.
A [szűk adapterpatch](../deploy/nav2-following-completed-pose.patch) a jelenlegi
upstream Following mintájára elkészült, korhatárral ellenőrzött robot-TF-et
használ az iterációban. Kikapcsolt collision detection mellett a docking
könyvtár pusztán vizualizációs pálya/TF munkája kimarad: diagnosztikai TF-várakozás
nem akadályozhatja a követést. A patch hash-e az overlayben és a simulator
source-bindingban megmarad.
A patch a normál stand-off nulla javaslatot külön stamped portra adja. A
hibás/cancel nulla a korábbi porton marad; a bridge közös időrendi watermarkkal
és actionhöz kötött hard-revokációval fogadja mindkettőt.
A solver- és frontier-build
pinnelt upstream source-ot használ; a wheel adapter a repo saját C++ forrása.
A solver szálkorlátja nem jelenti az összes ROS-szál megszüntetését. OMP/BLAS
korlátok és nice prioritás a [ROS környezet](../tools/slam_toolbox.py) részei;
CPU-affinity a [runtime policyt](CONFIGURATION.md) követi.

A live domain alapja 74, a [motormentes szimulátor](LOCAL_NAVIGATION_SIMULATOR.md)
külön domaint használ. A megépített prefix és a feloldott geometry/config együtt
határozza meg a konkrét viselkedést. Az aktív controller natív RPP; a saját MPPI
plugin továbbra is rendelkezésre álló artifact. A régi planner-only adapter külön elérhető út,
aktívan nincs kiválasztva.
