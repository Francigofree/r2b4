# LiDAR → EKF/SLAM/Nav2 → Motion Core adatút — 2026-12-27

Az [aktív GOLDEN roadmap](../AGENTIKUS_KEPESSEGEK.md) K03/K11/K12 hibáinak
célzott source-first vizsgálata. Az aktív konfiguráció Pico + BNO055 +
`slamtec_sdk` + `robot_localization` + SLAM Toolbox + FULL Nav2. A controller
**RPP**, nem MPPI ([aktív plugin](../../conf/nav2_planner.yaml)). Az audit nem
ötperces fizikai vagy GOLDEN elfogadás. GOLDEN: **NOT PROVEN**.

## Production bekötés és az összes azonosított fogyasztói ág

```mermaid
flowchart TD
  P[Pico: eredeti MCU wheel mérés] --> O[NativePeripheral owner: 50 Hz]
  I[BNO055 acquisition: 50 Hz] --> O
  O --> E[EKF bridge / robot_localization: 50 Hz]
  E --> O
  E -->|owner által kvalifikált EKF estimate| H[LiDAR pose history]
  L[LiDAR SDK / acquisition owner] --> S[Nyers safety: deskew előtt]
  L --> D[Deskew: eredeti scan midpoint + EKF bracket]
  H --> D
  D --> R[Relatív regisztráció / L3 konzisztencia]
  D --> B[SLAM bridge: nem blokkoló scan / odom IPC]
  B --> T[SLAM Toolbox: globális póz + geometriai térkép]
  T -->|scanhoz kötött eredeti idő / generation| O
  S --> O
  R --> O
  O -->|STATE latest stream| M[Motion Core multirate L0 → L2/L3]
  B --> SC[ROS /r2b4/slam/scan]
  SC --> T
  SC --> A[Globális lokalizáció AMCL]
  SC --> C[Nav2 global / local obstacle layer]
  SC --> N[Nav2 / Following Python bridge]
  B --> OD[ROS /r2b4/odom + odom→base TF]
  OD --> N
  OD --> NC[Nav2 controller / BT / Following / behavior server]
  C --> NC
  T --> TF[map→odom TF / SLAM térkép]
  TF --> N
  TF --> NC
  B --> PO[Atomikus person/object odometry provenance]
  PO --> F[Following / object fúzió]
  SC --> F
  F --> N
  N -->|eredeti TTL / mission / generation| M
  M --> G[L7–L12 / egyetlen végső motorengedélyezés]
  O --> ME[SDK measurements: passzív stream]
  M --> W[World / Spatial / Brain / behavior célminősítés]
  F --> W
  M --> CA[Passzív capture / replay / diagnosztika]
  N --> CA
  W --> CA
```

A periféria-owner és a Motion Core külön folyamat. A kvalifikált EKF-póz
**közvetlenül** kerül a LiDAR előzményébe és SLAM-ingressbe; nem kell megvárnia
egy teljes Motion Core-ticket. A geometriai térkép ownere továbbra is SLAM
Toolbox. Az objektumfúzió és a World nem ad önálló motorjogot.

| Előállító → átadás → fogyasztó | Sor / ütem / eredeti idő / minősítés |
| --- | --- |
| Pico → saját mailbox → `PicoEncoderSource` → periféria-owner, EKF-feed, Motion Core wheel/safety | MCU boot/session/config/sequence/capture ellenőrzés; host clock mapping bizonytalansága ≤2 ms. Cache nem frissíti a mérés idejét. [Pico adapter](../../r2b4_hardware/pico_encoder.py), [process](../../r2b4_hardware/pico_drive_process.py). |
| BNO055 → acquisition process → periféria-owner és EKF-feed | 20 ms ciklus, 16 minta history; csak a poll előtt publikált eredmény látható. Device I/O nem a Core-ban fut. [IMU process](../../r2b4_hardware/process_imu_device.py). |
| Wheel/IMU → UNIX datagram → EKF bridge | Fordulónként ≤8 packet, fajtánként a legutolsó; stale/regresszív input kiesik. Wheel countból számított sebesség időpontja az intervallum közepe. [Bridge](../../r2b4_hardware/robot_localization_bridge.py), [feed](../../r2b4_hardware/robot_localization.py). |
| EKF ROS input/output → `LOCAL_ODOMETRY` | Publisher/subscriber depth 2, EKF input queue 2. 50 Hz, 100 ms sensor timeout, nincs `predict_to_current_time`, saját TF nincs. Wheel vx/vy és gyro wz fúziója. Kimenetben külön wheel/IMU/estimate-idő, `measurement_ns=min(estimate,wheel,imu)`. [Config](../../conf/robot_localization.yaml). |
| EKF → periféria-owner → LiDAR history/SLAM odom | Eredeti oldest-source age ≤250 ms; sample≤estimate≤now, azonos generation. A history az **estimate-time** pózát kapja. [Közvetlen bekötés](../../r2b4_hardware/peripheral_owner.py). |
| LiDAR SDK → acquisition owner → nyers safety | Standard mód, eredeti elsőminta/receipt/mintaköz; geometriai referencia a scan midpoint. Safety a deskew előtt publikálódik. SDK és acquisition várakozás 5 ms; ez nem 200 Hz fizikai scan. [Driver](../../r2b4_hardware/slamtec_lidar.py), [owner](../../r2b4_hardware/process_lidar_port.py). |
| Nyers scan + EKF history → deskew | Egy pending scan; az eredeti midpointtól 250 ms budget. 64 póz, legfeljebb 100 ms bracket, reset/generation között nincs interpoláció. Az immutable history csak új adatnál másolódik. [Owner](../../r2b4_hardware/process_lidar_port.py). |
| Deskew → relatív matcher → L3 | A globális SLAM mellett is szükséges relatív konzisztenciaág; `global_matching_enabled=False`. Latest scan/result queue 1. Nem második globális mapper. [Matcher](../../r2b4_hardware/lidar_matcher_process.py), [elfogadás](../../r2b4_motion/state_acceptance.py). |
| LiDAR → periféria-owner | Egyetlen 128 KiB shared-memory latest-state mailbox, nem növekvő queue; nem vár mutexre. `state_queue_capacity=2` itt drain-limit. [Mailbox](../../r2b4_hardware/process_lidar_port.py). |
| LiDAR/qualified odom → SLAM bridge | Nem blokkoló UNIX datagram; scan source-age ≤250 ms, monoton measurement és session. A bridge egy pending scanhez keresi az EKF-bracketet. [Transport](../../r2b4_hardware/slam_toolbox_transport.py), [bridge](../../r2b4_hardware/slam_toolbox_bridge.py). |
| SLAM bridge → ROS scan → SLAM Toolbox | `/r2b4/slam/scan`, depth 1 publisher. Native minimum scan interval 280 ms; **TF message-filter queue 1 mellett a natív DDS subscriber KEEP_LAST 5**. Ez külön két sor. Az eredeti scan stamp megmarad. [Config](../../conf/slam_toolbox.yaml), [upstream bekötés](https://github.com/SteveMacenski/slam_toolbox/blob/ec8f7635dea317b531c419f798f87d90a336f32e/src/slam_toolbox_common.cpp). |
| SLAM póz → bridge → LiDAR receiver → L2/L3 | Scan-stamphez kötött association, frame/orientation/covariance; eredeti méréskor ≤500 ms. A receiver újra ellenőriz session/scan/sequence/odomgeneration/bridgegeneration/covariance adatot. Bridge-restart nem hot-swap. [Receiver](../../r2b4_hardware/slam_toolbox_transport.py), [admission](../../r2b4_motion/admission.py). |
| SLAM bridge → ROS odom / TF / atomikus person odom | Egy qualified EKF packetből `/r2b4/odom`, odom→base TF és source/session/PID/epoch adatú person odometry készül. Odom mérési ideje az estimate-time; a twist külön két estimate-ből számolt. [Bridge](../../r2b4_hardware/slam_toolbox_bridge.py). |
| ROS scan → globális lokalizáció AMCL | Mentett map/session, eredeti scanhez kötött posterior; alignment/covariance/stabilitás és három SLAM-visszaigazolás a globális READY előtt. Nem pózhinttel megkerült startup. [Owner](../../r2b4_hardware/global_relocalization.py). |
| ROS scan → Nav2 global/local obstacle layer | Global costmap 5 Hz update / 1 Hz publish; local 10 / 5 Hz; 200 ms transform-tolerancia, observation persistence 0. [Aktív YAML](../../conf/nav2_planner.yaml). |
| ROS odom/TF/costmap → RPP controller, BT, Following, behavior server | Controller/Following/behavior 20 Hz. Following külön native completed-pose age ≤200 ms; a Python 600 ms kapu ezt nem helyettesíti. [YAML](../../conf/nav2_planner.yaml), [native patch](../../deploy/nav2-following-completed-pose.patch). |
| ROS scan/odom/TF → Nav2 és Following Python bridge | Nav scan/odom DDS depth 1; Following scan és atomikus person odom depth 8, TF depth 1. Eredeti ROS stamp→monotonic; frame, érték és kor minősítése. Aktuális completed-TF lookup nem vár jövőbeli mérésre. [Bridge](../../r2b4_navigation/navigation_bridge.py). |
| Atomikus odom + scan + vision → person/object tracker | Source/session/PID/generation és bridge-epoch ellenőrzött; 2 s / 128 póz, ≤100 ms interpoláció, extrapoláció nincs. Pending scan 16, image 32, wire 32. Ugyanazon Following bridge-turnben fúzió. [Owner](../../r2b4_perception/object_perception.py), [history](../../r2b4_perception/object_localization.py). |
| Nav2/Following bridge → Core | UNIX datagram, ≤8 packet/read; endpoint/worker/sequence/mission/goal/odomgeneration/sourcecontext ellenőrzés. Heartbeat 350 ms, command TTL 200 ms, ROS sensor-age 600 ms. Core saját scan/odom maximum age és minimum motion horizon újabb kapu. [Transport](../../r2b4_navigation/transport.py), [Core](../../r2b4_motion/navigation.py). |
| Periféria STATE → Core multirate → L0/L2/L3/safety | Owner 50 Hz; wheel/IMU read 20 ms, LiDAR read 5 ms **cache-olvasás**; LOCAL_ODOMETRY auxiliary alapértelmezés 50 ms, tehát 20 Hz. Publication-age ≤250 ms, mérési age külön. L3 global fix ≤500 ms; safety irányonkénti legöregebb lehetséges LiDAR-minta ≤350 ms. [Bekötés](../../v3_hardware_runtime.py), [multirate](../../r2b4_hardware/multirate_inputs.py), [safety](../../r2b4_motion/safety.py). |
| Periféria STATE → nyilvános `measurements` | Külön passzív, `motion=False` streaming consumer; az eredeti device/sample idők megmaradnak. ObjectClient ezzel szemben csak `stream=False` demandot tart. [Measurements](../../r2b4_orchestration/measurements.py), [ObjectClient](../../r2b4_orchestration/person_client.py). |
| Core/status/perception → World/Spatial/Brain/behavior | Pose TTL 500 ms, LiDAR geometry 200 ms, robot-state 1 s; source-idő/sequence megmarad. Spatial context ≤500 ms + élő owner/READY/map/generation/elfogadott fix. A történeti hely nem friss észlelés. Belső read nem indít teljes skill-discoveryt. [Projector](../../r2b4_orchestration/semantic_projector.py), [Spatial](../../r2b4_orchestration/spatial_service.py). |
| Core/bridge/World → capture és diagnosztika | FULL 5 Hz mintavétel; Nav2 producer snapshot 5 Hz, file metadata-poll ≤20 Hz, observer age ≤1 s. Latest pending file-writer külön szálon; original stamp + superseded/drop számlálók. Nem authority. [Sampler](../../r2b4_navigation/diagnostics.py), [sidecar](../../v3/process_sidecars.py), [writer](../../r2b4_orchestration/status_writer.py). |

Az opcionális [térképnéző](../../tools/r2b4_terkep.py) futtatáskor ROS odom,
TF, térkép és costmap fogyasztó; saját scan-subscriber nincs benne. A
[semantic export](../../tools/semantic_map.py) SDK World/Spatial/Nav2 snapshotot
kapcsol az immutable SLAM-sessionhöz. Replay/szimulátor/DIAG az eredeti MCAP-ból
olvas, nem további élő device-owner. A fenti repo-wide topic/adapter keresés
nem bizonyítja egy külső ROS-eszköz pillanatnyi jelenlétét.

## Frissesség és lifecycle: nem felcserélhető kapuk

Az EKF `LOCAL_ODOMETRY` **legöregebb forrásideje** és a ROS odom
**estimate-time** különböző jelentésű. A különbségük nem automatikusan
IPC-késés. A névleges ciklusidők és a LiDAR 20 ms timestamp-allowance sem
mért terhelés alatti felső határok.

SLAM map→odom TF horizon = scan stamp + 500 ms, `restamp_tf=false`.
TF-elérhetőségből nem következik az L3 által frissen elfogadott fizikai globális
fix. A Nav2 lifecycle ACTIVE ugyancsak nem szenzor- vagy pózfrissesség.

A [lifecycle owner](../../r2b4_navigation/lifecycle.py) 500 ms-onként kérdez,
1 s response deadline és 1,5 s response freshness mellett. A direkt readiness
socket handshake ettől külön 150 ms timeout/250 ms érvényesség és kernel-PID
credential. A passzív JSON-fájl nem readiness authority.

A sensor HOLD legfeljebb 3 s, legfeljebb három resume; új heartbeat, új fizikai
adat és befejezett cancel szükséges. A negyedik epizód vagy határidő FAIL.
Native Following TF_ERROR ezért előbb is jöhet a 600 ms Python sensor-kapunál;
a completed TF-abort külön útja ugyanabba a bounded revalidációba vezet.
STOP/fault után nincs automatikus rearm.

## Mit bizonyítanak a mérések?

Az [eredeti live4 mérés](../../tmp/k12_20261226_resume/live4/native_timeline.json)
LIFE_READY utáni 63,45–94,6 s között 136-on maradó accepted-pose számlálót mutat.
Új SLAM-eredmények jöttek, de 0,55–0,98 s eredeti méréskorral; a 500 ms-os kapu
helyesen elutasította őket. Scan publish→native pose send 0,44–0,83 s,
DDS/callback ennél sokkal kisebb. 64,8 s-tól hét TF_ERROR, majd RC BLOCKED,
új natív mérés és minősített lokalizációra várás; 99 s körül új helyre navigálás.
Ez a hosszú megállás bizonyított közvetlen adatlánca.

A SLAM főszál 64–93 s között 10,76 s CPU és 14,55 s futási sorra várás mellett
dolgozott. A szükséges párhuzamos ownerekkel a host ~90%-os volt. A későbbi
~71%-os szakaszban vision/Following kiesett, ezért nem funkciómegőrző javulás.
A teljes 144,17 s 83,69%-os átlaga nem K12-elfogadás. Részletek és SHA-k:
[K12 mérési jegyzet](20261226_hyperactive_k12.md).

| Szakasz | Meglévő mérhető bizonyíték / még nyitott rész |
| --- | --- |
| LiDAR acquisition/deskew → SLAM ingress | Eredeti midpoint, receipt, scan publish idők; mért ingress-kor többnyire ~140–170 ms. A 20 ms hardveres allowance nem önálló USB-latenciabizonyíték. |
| SLAM ingress → native pose → bridge | `measurement_to_ingress`, `ingress_to_scan_publish`, `scan_publish_to_pose_send`, DDS transport, callback queue, acceptance-age; 64 minta p95/max, rejected is benne. Native DDS/TF-várás, matcher/map-lock és ütemezés pontos aránya még nem különül el teljesen. |
| EKF ingress → DDS → filter → egress | Wheel/IMU/estimate eredeti idők megmaradnak, de külön kernel/DDS/filter-stage részidő nincs a packetben. Az 5 Hz MCAP nem teljes 50 Hz natív pálya; ebből nem bizonyítható minden EKF-kiesés oka. |
| Nav2/Following ROS → feldolgozás | `measurement_to_send`, DDS transport, callback queue, measurement age, executor wall/CPU, lifecycle max poll gap. A meglévő `edge_calls` most külön `perception_poll` wall/CPU mérést is kap: bounded batchméret önmagában nem latency-garancia. |
| Passzív status → observer/capture | Writer wall-time/superseded, observer original és receipt idő, journal/drop/sequence gap. Live4-nél a sidecar finalization-timeout miatt canonical MCAP-publikáció és 22 journal-event hiányzott; a rejtett eredeti MCAP strukturálisan COMPLETE maradt. |
| Behavior completion → következő life-döntés | Bizonyított korai COMPLETED a canonical STOP visszatérése előtt. Javítva: snapshot/start/step completion-barrier, revoke elsőbbsége; a már folyamatban lévő párhuzamos step sem szivárogtathat sikert. Ez külön ok a 31 s SLAM-kieséstől. |

## Célzott beavatkozás és bizonyítási határ

A TBB=1 és később TBB=2 kísérlet nem lett elfogadott konfiguráció. A TBB=2
álló próbában az észlelés nem maradt végig teljes, ezért alacsony CPU-ja/pózkora
nem kontrollált allowners bizonyíték. A telepített eredeti solver SHA-256 ismét
`7789e951598dc61a272473b697229db89f609b160a5d1bb0b8a7c5f479f6275d`.

A következő szűk kísérlet a **SLAM saját natív DDS-bemenete depth 1** mellett,
azonos fordítású depth 5 kontrollal. A közös 10 Hz scan, Nav2, AMCL, odom,
algoritmus, térképfelbontás, frissességi küszöb és pozitív motorjog változatlan.
Az upstream QoS-default külön sor; szerepe jelenleg **hipotézis**, nem bizonyított
gyökérok. Az izolált build a `tmp/20261227_slam_qos/` alatt nem telepítés.
Csak végig működő ownerek, megfelelő eredménykor/frekvencia és megszűnő hosszú
accepted-pose-hiány mellett fogadható el. A 300 s fizikai ablak ezután bizonyítandó.

A host-újraindulások utáni monotonic értékek nem vonhatók ki a korábbi boot
értékeiből. Minden méréshez saját boot/clock epoch kell; a megszakadt build vagy
üres tesztnapló nem sikeres ellenőrzés. Előző boot tartós kernelnaplója jelenleg
nincs, ezért újraindulási okot ebből nem állítunk.
