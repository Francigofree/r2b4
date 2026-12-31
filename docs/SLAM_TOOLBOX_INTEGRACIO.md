# SLAM Toolbox integráció

[Dokumentációs térkép](README.md) · [ROS-komponensek](ROS2_COMPONENTS.md)

Az [aktív konfiguráció](../conf/vezerles.json) globális LiDAR-backendje
`slam_toolbox`. A kiválasztás és a numerikus budgetek implementációs adatok;
az ownership és safety authority a [robotalkotmányban](../ROBOT_ALKOTMANY.md) marad.

2026-12-23-i source/config: a C1 SLAMTEC SDK-driver, a külön raw safety-ág és
az egyszeri SE(2) deskew már be van kötve. A lokális odometriát a külön ROS
`robot_localization` EKF adja; L3 fogadja el, és a natív scan-pózzal komponálja
a map–odom viszonyt. Nem futtat második mozgás-/slip-/yaw-becslést vagy saját
kovariancia-minősítést. Az eredeti source idő, folytonosság és generáció a kapu;
a globális anchor lejárata továbbra is megállítja a map-navigációt.
A korábbi fizikai időminősítési és navigációs hiányok a
[megőrzött állapotban](DECENTRALIZACIO.md) szerepelnek, nem aktív fejlesztési kapuk.
Az [aktív HOME roadmap](HOME_KEPESSEGEK.md) az elfogadott M2/M3 és
[funkcionálisan lezárt GOLDEN-alapból](AGENTIKUS_KEPESSEGEK.md) indul;
a kezdőpózra visszatérést a konkrét otthoni feladatban kell igazolni.
A geometriai owner továbbra is a SLAM Toolbox.
Az elhalt saját supervisor után a lifecycle csak a rögzített device/inode
azonosítójú socketet takaríthatja el, ha a supervisor és minden azonosított
gyermeke kilépett. Élő/azonosítatlan gyermek vagy lecserélt endpoint mellett
nincs automatikus törlés. Régi, endpoint-azonosság nélküli session külön
ellenőrzést igényel; a fájlban maradt `RUNNING` nem működő SLAM.
Natív térképmentés/visszatöltés, map-id/gráfverzió és indulási prior
megmarad.

## Adatút és ownership

```text
LiDAR process owner → közvetlen raw safety
             └→ SE(2) deskew → scan datagram → ROS bridge → SLAM Toolbox → /map
kerék/IMU → ROS EKF → önálló odom/TF producer ───┘             └→ scan-bound pose
                          └→ L1/L2 → L3 local odom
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
| Host életciklus, tartós map-id, mentés és következő indulás kiválasztása | [tools/slam_toolbox.py](../tools/slam_toolbox.py) |

A ROS occupancy mapot Nav2 használja; a teljes map és posegraph nem kerül vissza
a control interpreterbe. Teljes Nav2 módban a natív L4 mapping ki van kapcsolva.
SLAM-kiesés és fizikai LiDAR/safety-kiesés külön hiba; globális fix hiányából
nem következik sem friss global navigation, sem automatikus natív fallback.

## Idő és mérés

A scan mérésideje az eredeti becsült midpoint, sequence/sessionnel. A C1
`SDK_HOST_ESTIMATE` sugáridőihez aktívan 20 ms üzemi ráhagyás tartozik;
`physical_time_qualified=false`, ez nem mért fizikai hibahatár. A
[LiDAR-owner](../v3/adapters/process_lidar_port.py) megfelelő odom-historyval
egyszer kompenzálja a pontokat a midpointra. Hiányos idő/pózfedettségnél nincs
SLAM-geometria; a közvetlen raw safety külön marad.

A [bridge](../v3/slam_toolbox_bridge.py) fix monoton–ROS epoch offsetet és
extrapoláció nélküli odom-interpolációt használ. A rebinelt LaserScan üres binje
érvénytelen; `time_increment=0`, mert a pontok már kompenzáltak. Odom/TF az önálló
producer által elfogadott natív `local_odometry` eredeti becslési idejével kerül ki,
nem globális SLAM-pózból vagy L3-minősítésből. Receipt/callback nem új mérésidő.
Extrinsic, kovariancia, source-age,
generation és exportált scan identity együtt feltétele a visszaút elfogadásának.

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

A mentés PGM/YAML occupancy, natív `.posegraph`/`.data` és `.json` lineage
artifactokat készít a `runtime/slam_toolbox/maps/` alatt. A `map_id` a SLAM-futás
kezdetén keletkező UUID, amely minden folytatott mentésben megmarad. A
`map_revision` a mentett natív gráf/data tartalmi hash-e; az occupancy-export
hash-e is ellenőrzött. Ez egyetlen kiválasztott térkép kezelése, nem térképadatbázis.

## Mentett környezet használata új induláskor

Leállított SLAM mellett, a V3/Nav2 fogyasztók leállítása után:

```bash
./r slam load --map szoba_1
./r slam status
```

A `load` ellenőrzi az artifactokat és tartósan kiválasztja a térképet a következő
indulásokhoz (`active_map.json`); nem indít mozgást vagy ROS-t. A szokásos runtime
indítás, illetve `r slam start` ezután a natív lokalizációs node-ot indítja.
Hint nélkül a [véges natív inicializáló](../r2b4_hardware/global_relocalization.py)
AMCL-lel keres az ellenőrzött mentett raszteren, legfeljebb 90 s alatt, pozitív
mozgás és TF-publikálás nélkül. Stabil, friss scanhez tartozó jelöltet ad a
SLAM `/initialpose` interfészének; a jelölt utáni új SLAM-mérések egyezése kell
az L3 és a tartós helyek minősítéséhez. Az inicializáló utána elengedi két
segédprocesszét. A geometriai térkép és a globális póz authorityja a SLAM marad.

Az opcionális `--initial-pose X Y YAW` a korábbi kézi út: map-frame hint
méterben/radiánban, közel az új boot valós helyéhez. A natív owner az inicializálási
prior ownere; L3 érvényes source-hoz és mérési időhöz kötött fixet vár. A hint
önmagában nem állít frissességet, lokalizációs minőséget vagy elfogadott fixet.
Automatikus módban a natív owner által jelzett tartós scan–térkép
inkonzisztenciát a host [recoveryje](../r2b4_orchestration/localization_recovery.py)
kezeli: régi feladat visszavonása, canonical STOP, új runtime/source-session és
új globális keresés. A régi feladat nem folytatódik. Ha a natív helyi lokalizáló
követni tudja a kézi változást, nincs szükség sessioncserére. Elégtelen vagy
kétértelmű mérés nem minősít helyet; keresési timeout után nincs mozgásos keresés.

A térkép továbbépítéséhez kézi hinttel, `--mode mapping` opcióval kell kiválasztani;
a launcher ekkor az async node-ot és a natív `START_AT_GIVEN_POSE` visszatöltést
használja. `r slam new` leállított SLAM mellett törli az indulási kiválasztást;
a következő indulás új térképazonosságot kap. A régi mentések megmaradnak.
Lokalizációs módban a natív node nem támogat gráfmentést: a kiválasztott gráf már
tartós. Mapping módban a `r slam save` új, felül nem írt mentést készít. A mentés
nem cseréli le automatikusan az indulási kiválasztást.

Korábbi, e repo SLAM-mentőjével készített natív mentés első `load`-ja egyszer
map-id-t és hash-eket ad a meglévő `.json` lineage-hez. Az ATLAS exportjai nem
betölthetők. Hiányzó/módosult asset vagy hibás kiválasztás hiba; nincs új üres
mapre történő csendes visszaesés.

A bridge ACTIVE után `DeserializePoseGraph`-ot kér, és az első scan előtt
nemüres `/map`-et vár. A telepített Jazzy interfész válasza üres, ezért a service
sikere önmagában nem betöltési bizonyíték. Friss, scanhez korrelált pose és a V3
L3 elfogadása szükséges a használható lokalizációhoz. A teljes térkép és a
posegraph továbbra sem kerül be a control interpreterbe.

## Szemantikus memória és kivezetés

A [SpatialService](../r2b4_orchestration/spatial_service.py) a felügyelt bridge
státuszát a futás completed odometriájával és az L3 elfogadott fixével kapcsolja
össze. Az élő bridge-státusz a [privát tmpfs-könyvtár](../v3/live_io_paths.py)
`slam_status.json` fájljában van; a host és a capture ugyanazt olvassa.
A régi lemezes snapshot nem live fallback. A tartós fix helyek csak azonos map-id, változatlan mentett gráfverzió,
lokalizációs mód és friss, jó lokális/globális minőség mellett minősíthetők
aktuálisnak. Az eredeti tanítás idejét nem írja át. A személyek és objektumok
mérési lejárata nem változik. Lásd [publikus memória](PUBLIC_ROBOT_SYSTEM.md).

A [teach_place](../robot_skills/teach_place.md) és
[go_to_place](../robot_skills/go_to_place.md) skillek ezt a meglévő memóriát
használják. A teljes Nav2 út Python L4-world nélkül is képez lokalizációs
kontextust az L3-becslésből és a supervised SLAM-státuszból.
A rögzített map-frame Nav2-cél nulla ROS-időbélyeggel a legfrissebb TF-et kéri:
a [Jazzy controller](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_controller/src/controller_server.cpp)
a végső path-póz bélyegét később is felhasználja a cél transzformálásához.
Ez célkoordináta, nem mérési evidence; a személycél eredeti source-ideje megmarad.
Átmeneti `FollowPath.TF_ERROR` esetén a meglévő Nav2-fa legfeljebb három
félmásodperces [Wait](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/bt_plugins/actions/Wait/)
helyreállítást enged. A többi hiba továbbra a saját natív ágát követi;
ez nem hostoldali goal-újraindítás vagy frissességi küszöbemelés.

Az ATLAS parser, viewpoint API, saját occupancy/frontier worker, `atlas2d` és
`mcap50-to-map` kivezetve. A survey skill canonical bejárása megmarad. A ROS
geometria SLAM/Nav2 tulajdon; a frontier-javaslatot továbbra is explore_lite adja.
Az offline mérési forrás az eredeti MCAP; a DIAG, Replay, Simulator és a passzív
ROS-kép/export megmarad. Új SLAM, geometriai framework vagy agent-workflow nincs.

Az upstream Jazzy [lokalizációs node](https://github.com/SteveMacenski/slam_toolbox/blob/jazzy/src/slam_toolbox_localization.cpp)
és [visszatöltési interfész](https://github.com/SteveMacenski/slam_toolbox/blob/jazzy/srv/DeserializePoseGraph.srv)
alapján a meglévő natív képességet adaptáljuk. Az automatikus kezdőhelykeresés
a rögzített Nav2 1.3.13 AMCL és map_server csomagokat használja; ezek a meglévő
Nav2 [környezet és lock](ROS2_COMPONENTS.md#reprodukció-és-üzemeltetés) részei.

## Ellenőrzési határ

Kapcsolódó tesztek: [bridge](../tests/packs/feature/test_v3_slam_toolbox_bridge.py),
[transport](../tests/packs/feature/test_v3_slam_toolbox_transport.py),
[covariance](../tests/packs/feature/test_v3_slam_pose_covariance.py),
[CLI](../tests/packs/feature/test_slam_toolbox_cli.py),
[tartós szemantikus memória](../tests/packs/feature/test_persistent_map_memory.py),
[indulási prior és alignment](../tests/packs/feature/test_v3_single_ekf_map_alignment.py). A konkrét régi
[missing-return mérés](analysis/20261108_slam_missing_returns.md) történeti evidencia.
A motormentes mentés–új processz–visszatöltés szimuláció és a célzott
memória-restart tesztek szoftveres evidence-et adnak. A fizikai lokalizációs
pontosságot, az ismeretlen kezdőhely felismerését és a hosszú üzemet nem bizonyítják. Natív [replay](MCAP_EVIDENCE.md)
a rögzített completionökkel fut; a SLAM algoritmust nem indítja újra.

2026-11-29-i szoftveres elfogadás: `r test` 18 és `r test release` 28 tesztje
sikeres; a célzott SLAM/memória/Brain/SDK/lokalizációs packok is sikeresek.
A valódi, izolált ROS-stackkel végzett négy motormentes futás mind PASS,
canonical replayjük összesen 2100 tickre MATCH:

| Próba | Replay tick | Eredmény |
| --- | ---: | --- |
| Új térkép építése és natív mentése | 458 | PASS / MATCH |
| Új V3/ROS-futás, ugyanazon gráf lokalizációja | 711 | PASS / MATCH |
| Visszatöltés, továbbépítés és újramentés | 419 | PASS / MATCH; map-id megmarad, gráfverzió változik |
| Eltérő kezdőhely: map truth x=1,0 m, hint x=1,15 m | 512 | PASS / MATCH; legnagyobb pozícióhiba kb. 0,020 m |

Mindegyik futás végső STOP-pal és megállt virtuális testtel zárult. Az új prior
előtti konfigurációval rögzített első MCAP az új forrással is MATCH. A
korabeli `tmp/slam_memory_refactor/summary.json` összesítő az eredeti MCAP-okra,
forráshash-ekre és natív térképverziókra mutatott. Ez az ideiglenes összesítő a
2026-12-26-i checkoutban nem elérhető; a fenti számok nem újraellenőrzött eredmények.
A szemantikus host restartot célzott teszt bizonyítja, a ROS-szimulátor a
geometriai és V3-integrációs útvonalat futtatja. Fizikai robotmozgás nem indult.
