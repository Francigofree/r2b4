# SLAM Toolbox integráció

[Dokumentációs térkép](README.md) · [ROS-komponensek](ROS2_COMPONENTS.md)

Az [aktív konfiguráció](../conf/vezerles.json) globális LiDAR-backendje
`slam_toolbox`. A kiválasztás és a numerikus budgetek implementációs adatok;
a layer/state authority a [V3 contractban](../STRUKTURALIS_RETEGEK_V3.md) marad.

## Adatút és ownership

```text
LiDAR process owner → közvetlen safety + lokális perception/relatív mérés
             └→ scan datagram → ROS bridge → SLAM Toolbox → /map
completed L3 local odom ────────────────┘              └→ scan-bound pose
                                                       ↓
                   LiDAR completion → closure → L1/L2 → L3
```

| Határ | Forrás |
| --- | --- |
| Backend/config feloldás | [config](../v3/config.py), [lidar_config](../v3/lidar_config.py) |
| Scan export, completion és generation | [process_lidar_port](../v3/adapters/process_lidar_port.py) |
| Bounded scan/odom/pose protokoll | [slam_toolbox_transport](../v3/adapters/slam_toolbox_transport.py) |
| ROS scan/TF, pose-korreláció, lifecycle és mentés | [slam_toolbox_bridge](../v3/slam_toolbox_bridge.py) |
| Elfogadott globális fix és map–odom viszony | [latest_lidar](../v3/adapters/latest_lidar.py), [L3](../v3/layers/l3_state_estimation.py) |
| Host életciklus | [tools/slam_toolbox.py](../tools/slam_toolbox.py) |

A ROS occupancy mapot Nav2 használja; a teljes map és posegraph nem kerül vissza
a control interpreterbe. Teljes Nav2 módban a natív L4 mapping ki van kapcsolva.
SLAM-kiesés és fizikai LiDAR/safety-kiesés külön hiba; globális fix hiányából
nem következik sem friss global navigation, sem automatikus natív fallback.

## Idő és mérés

A scan mérésideje acquisition-midpoint, eredeti sequence/sessionnel. A ROS epoch
fix monoton–epoch offsetből képződik. A bridge a scan stamphez korrelálja a pose-t;
receipt/callback-idő nem új mérésidő. Odom csak completed L3 `local_pose`, nem a
SLAM által már korrigált globális pose.

A [bridge](../v3/slam_toolbox_bridge.py) lokális odom-historyból interpolál,
extrapoláció nélkül. A rebinelt LaserScan üres binje érvénytelen mérés; nem
kitalált max-range szabad sugár. Egy midpoint-póz és `time_increment=0` nem
per-ray deskew. A kalibrált base–laser extrinsic a producer feloldott geometriájából
származik. Kovariancia-validáció, source-age, generation és a sikeresen exportált
scan identity együtt feltétele a visszaút elfogadásának.

A natív session nem keverhet új SLAM-térképorigót a korábbival. A konkrét bridge/
odom-generation változás elutasítási és restart-viselkedése a transportban és a
LiDAR-ownerben ellenőrizhető; nem a fájlban maradt régi `ACTIVE` státusz az authority.

## Telepítés, státusz, mentés

A [ROS-leltár](ROS2_COMPONENTS.md) tartalmazza a prefixeket, lockokat, solver-overlay
buildet és CPU/thread környezetet. A [SLAM YAML](../conf/slam_toolbox.yaml)
a mapping/solver paraméterezése; a bridge külön véges scan/idő/map-cell budgetet
érvényesít. Ezek beltéri sessionkorlátok, nem bizonyított többnapos üzem.

```bash
./r slam status
./r help slam
```

Konfigurált hoston `./r rt start c full c 5` előkészíti a szükséges runtime/ROS
stacket mozgáskérés nélkül. Még futó SLAM-sessionből:
`./r slam save --output szoba_1`; ezután `./r sd`.
Külön `./r slam start`/stop is elérhető; a runtime csak saját szolgáltatását zárja le.

A mentés PGM/YAML occupancy, posegraph/data és lineage artifactokat készít a
`runtime/slam_toolbox/maps/` alatt. Új boothoz nem történik automatikus map-load/
alignment. A ROS lifecycle ACTIVE nem azonos L3 friss, elfogadott lokalizációjával.

## Ellenőrzési határ

Kapcsolódó tesztek: [bridge](../tests/packs/feature/test_v3_slam_toolbox_bridge.py),
[transport](../tests/packs/feature/test_v3_slam_toolbox_transport.py),
[covariance](../tests/packs/feature/test_v3_slam_pose_covariance.py),
[CLI](../tests/packs/feature/test_slam_toolbox_cli.py). A konkrét régi
[missing-return mérés](analysis/20261108_slam_missing_returns.md) történeti evidencia.
Ebben a dokumentációs refaktorban ROS-t, hardvert, loop closure-t vagy fizikai
lokalizációs pontosságot nem validáltunk újra. Natív [replay](MCAP_EVIDENCE.md)
a rögzített completionökkel fut; a SLAM algoritmust nem indítja újra.
