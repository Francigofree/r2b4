# Lokális navigációs szimulátor

[Dokumentációs térkép](README.md) · [konfigurációs kísérletek](ROBOT_MOTION_EXPERIMENTS.md)

A [`r sim`](../tools/navigation_simulator/__main__.py) virtuális device edge-et
és motor-sinket kapcsol a production V3 execution boundaryhoz. Valódi izolált
SLAM Toolbox/Nav2 folyamatokat használ, Gazebo nélkül. Nem komponál fizikai
motor/GPIO/szenzoradaptert. A source/config és a telepített ROS-prefix együtt
szükséges; `doctor` ellenőrzi az előfeltételeket processzindítás nélkül.

A [Pico → LiDAR → AMR refaktorterv](PICO2W_HAJTAS_INTEGRACIOS_TERV.md)
P3/P5/P6 csomagjai ezt az infrastruktúrát használják. Tervezett szűk bővítés
az opcionális Pico servo-sink a firmware közös C-magjával; a plant és truth
ettől független marad. Ez még nincs implementálva: a jelenlegi PWM-sink nem
Pico/USB/watchdog hardvermodell. A közös kapuk a terv 20. fejezetében vannak;
a meglévő map-save/load és eltérő kezdőhelyes próbák megmaradnak.

## Adatút

```text
virtuális kerék/PWM plant → encoder/IMU/raycast LiDAR → TickInputs → V3 L1…L12
             ↑                                                ↓
             └────────────────── virtuális motor-sink ──────────┘
scan + completed L3 odom → production SLAM bridge/SLAM → map/pose
                                                   → Nav2 → guidance → TickInputs
```

A [runtime](../tools/navigation_simulator/runtime.py) a production launchereket,
geometry override-ot, transportokat és bridge-eket használja. A globális
lokalizáció SLAM-ból tér vissza; a plant truth nem ad ingyenes globális fixet.
EXPLORE a production frontier/coverage/recovery ágra jut.

## Parancsok

```bash
./r sim doctor
./r sim simulate --scenario room
./r sim simulate --scenario corridor
./r sim simulate --scenario room --save-map --output tmp/map_build
./r sim simulate --scenario room --restore-map tmp/map_build/run/slam_map --initial-pose 0 0 0 --output tmp/map_restore
./r sim simulate --scenario docs/examples/local_navigation_fault.json
./r sim analyze CAPTURE.mcap
./r sim analyze CAPTURE.mcap --summary-only
./r sim replay CAPTURE.mcap
./r sim scenario CAPTURE.mcap
./r sim autotune --variants 2 --budget-s 600
./r sim regression --baseline REGI/result.json --scenario room
./r sim watch --baseline REGI/result.json --max-runs 20
./r sim stress --scenario explore --repeat 10
```

A `--save-map` virtuális STOP után, az owned ROS stack leállítása előtt menti
a natív gráfot és a hash-ellenőrzött map-id-t. A `--restore-map` külön új ROS/V3
futásban, ugyanazt a production bridge-et használva lokalizál; `--slam-mode mapping`
a továbbépítés. Nincs ingyenes globális fix vagy fizikai motor-output. Eltérő kezdőhelyű
visszatöltésnél a scenario `map_origin: [x, y, yaw]` a virtuális lokális világ
origójának **ground truth** helyét adja a mentett térképen, kizárólag a hibametrikához.
A szoba/falak továbbra is a virtuális lokális világban megadottak; ennek megfelelő
eltolásuk/forgatásuk a scenario készítőjének feladata. A `--initial-pose` külön,
indulási hint, amely eltérhet a valós helyzettől; nem ground truth vagy szenzorfix.

Az `--output` új könyvtár; default egyedi `tmp/nav_sim_*`.
A `simulate` véges futás, `fault` annak aliasa. A pontos opciók:
`./r help sim`. A watch/stress/autotune CPU- és tárhelyigényes; itt nem futtattuk őket.
Egy hiba utáni automatikus mozgásos live próbát egyik parancs sem jelent.

## Modell, hibák és elkülönítés

A [scenario](../tools/navigation_simulator/scenario.py) validálja a véges világot,
seedet, célt, falakat, mozgó akadályokat, plantet, faultokat és expect feltételeket.
Beépített példák: room, corridor, dead_end, moving_obstacle, lidar_dropout, explore.
A geometriát és a kalibrációs görbéket a feloldott robotconfig adja; kerékválasz,
traction és zaj a modell feltételezése. Ütközés lezárja a próbát; nincs
kontaktmechanika vagy bizonyított talajmodell.

A live 74-es ROS domain tiltott, a default simulator domain 75. Külön socketek,
command-mailbox, státusz, log és domain-lock tartozik a futáshoz. A saját
process groupok, RSS/pacing budget és cleanup a runtime részei.
Azonos domain külső eszközzel történő ütközését a helyi lock nem zárja ki.

Faultok: LiDAR drop/delay, IMU/encoder drop, command/nav2/TF loss, process
pause/exit és CPU load. A measurement time nem frissül meg a késéstől.
A process_pause egész processzt állít meg; a TF-drop odometriát is érint.
Ezért nem minden fault izolál egyetlen callbacket vagy tisztán TF-hibát.
Production FAULT esetén a próba FAIL marad; a zero output külön evidence.

## Eredmény, replay és hangolás

Az [evidence](../tools/navigation_simulator/evidence.py) tartja a source/config/
scenario bindingot. `analyze`: natív integrity/idővonal → közvetlen MCAP-olvasás → meglévő
navigation/root-cause/motion DIAG; `--summary-only` a könnyebb idővonalat készíti.
Feldolgozási PASS nem robotikai feladatsiker.

A szimulátor teljes 50 Hz-es capture-t készíthet, canonical replayjel.
Replaykor ROS nem indul újra; a rögzített typed completionökből fut a V3.
Valódi 5 Hz-es capture nem válik teljes replay inputtá; a hiány BLOCKED marad.

A hosszú felvétel ablakos replaye közös strict batch-preflightot használ.
Az összesítő és minden canonical gyermek külön hash-ellenőrzést kap;
a verifier a teljes forrás ticklefedettségét is vizsgálja. A
`continuous_state_comparison=false` scope a feedbackben is megmarad:
független checkpoint-szeletek, nem folyamatos állapotátviteli bizonyítás.

Az [experiments](../tools/navigation_simulator/experiments.py) páros baseline/
változat és holdout összevetést végez. Az override csak a futás eredménykönyvtárába
kerül; nincs automatikus production config telepítés.
`scenario` saját simulation metadata esetén visszaveheti a mentett világot;
live mapből rekonstruált környezet részleges modell, nem fizikai ground truth.

Tesztek: [simulator](../tests/packs/feature/test_local_navigation_simulator.py).
Korábbi részletes eredmények: [2026-11-15](history/20261115_simulator_validation.md),
[analysis](analysis/20261115_navigation_simulator_stability.md).
Ezek nem új live/jitter/nyolcórás stabilitási bizonyítékok.

Explicit, előkészített ARM/ROS runneren futó integrációs smoke:
[navigation-simulator workflow](../.github/workflows/navigation-simulator.yml).
Csak kézi indítás és bekapcsolt `run_ros_smoke` esetén fut, virtuális device-okkal;
nem indít fizikai motor-/szenzoradaptert. Előfeltételek és korlátok:
[validáció](DEVELOPMENT.md#automatizált-és-explicit-integrációs-ellenőrzés).
