# Toolok és fejlesztői belépők

[Dokumentációs térkép](README.md) · [launcher](R_LAUNCHER.md)

Aktuális discovery: `./r tools`, `./r commands --json`,
`./r help PARANCS`. A fájl jelenléte nem live bekötés vagy érvényes elfogadási
kapu. Az alábbi térkép az owning entrypointokat mutatja; az argumentumokhoz a
saját parser/source tartozik. A diagnosztikai név nem garantál motormentességet.
Az aktív [HOME roadmap](HOME_KEPESSEGEK.md) a meglévő eszközökből választ
a konkrét otthoni funkcióhoz. A [GOLDEN funkcionálisan lezárt](AGENTIKUS_KEPESSEGEK.md);
a korábbi K01–K15 teljes validátora nem kész, és nem automatikus HOME-előfeltétel.
A lenti programok nem kész teljes GOLDEN CLI.
Az első [S1 offline értékelő](../tools/golden_life.py) a host-journalból vizsgálja
a döntés/eredmény/új választás láncot és a helyi policy replayjét; nem a teljes
K01–K15 minősítés. Teljes új infrastruktúra vagy általános audit nem előfeltétel.

## Elsődleges eszközök

| Feladat | Forrás | Útmutató |
| --- | --- | --- |
| CLI/catalog/completion | [launcher_cli](../v3/launcher_cli.py), [host_cli](../v3/host_cli.py) | [r launcher](R_LAUNCHER.md) |
| MCAP inspect/query/verify | [mcap](../tools/mcap/cli.py) | [MCAP és replay](MCAP_EVIDENCE.md) |
| Tevékenység, megközelítés és hang áttekintése | [mcap activity](../tools/mcap/activity.py) | `./r mcap activity CAPTURE --output tmp/egyedi-vizsgalat`: szűrhető HTML, JSON, becsült pálya és jelzett hiányok; csak offline olvasás |
| Natív capture/replay | [replay](../v3/replay.py), [mcap_inspect](../v3/mcap_inspect.py) | [MCAP és replay](MCAP_EVIDENCE.md) |
| Mintavett kamera–LiDAR fúzió replay | [replay_object_fusion](../tools/replay_object_fusion.py) | [Határ és korlátok](MCAP_EVIDENCE.md) |
| Tartós tárgymemória replay | [replay_object_memory](../tools/replay_object_memory.py) | Eredeti MCAP és futás előtti szemantikus checkpoint, [határ](MCAP_EVIDENCE.md) |
| Evidence DIAG | [diag CLI](../tools/diag/cli.py), [registry](../tools/diag/registry.py) | [DIAG](DIAG.md) |
| SLAM/Nav2 lifecycle, map save/load | [slam_toolbox](../tools/slam_toolbox.py), [nav2_planner](../tools/nav2_planner.py) | [ROS-leltár](ROS2_COMPONENTS.md) |
| Teljes ROS virtual-device szimulátor | [navigation_simulator](../tools/navigation_simulator/__main__.py) | [r sim](LOCAL_NAVIGATION_SIMULATOR.md) |
| Natív motion/roomcruise/autotuning | [motion](../tools/tuners/r2b4_motion_tuner.py), [roomcruise](../tools/tuners/r2b4_roomcruise_tuner.py), [autotuner](../tools/tuners/r2b4_navigation_autotuner.py) | [kísérletek](ROBOT_MOTION_EXPERIMENTS.md) |
| Skill tanulás/próba | [learning_cli](../r2b4_orchestration/learning_cli.py) | [skillfejlesztés](SKILL_DEVELOPMENT.md) |
| Tesztek | [test_runner](../v3/test_runner.py) | [pytest policy](PYTEST_POLICY.md) |
| Speed Map plan/run/generate | [wheel_speed_calibration](../tools/wheel_speed_calibration.py) | [sebesség/PWM](SPEED_PATH_AND_RP1_PWM.md) |
| Pico X4 config és offline build | [pico_drive_config](../tools/pico_drive_config.py), [CMake](../firmware/pico_drive/CMakeLists.txt), [codec/session](../v3/adapters/pico_drive.py), [teljes CONFIG](../v3/adapters/pico_drive_config.py) | [Korabeli motorletiltott mérőút, PIO és atomi CONFIG/controlmodell](analysis/20261206_pico2w_integration_history.md#23-bináris-pico-mérőút-és-szinkron-gray-monitor); `--drive-revision` csak offline artifactot generál |
| Pico firmware-frissítés | [pico_drive_update](../tools/pico_drive_update.py) | [Korabeli szoftveres BOOTSEL és automatikus load/verify](analysis/20261206_pico2w_integration_history.md#2318-tiltott-hajtás-melletti-szoftveres-bootsel-és-automatikus-feltöltés--2026-12-03); kizárólag tiltott hajtás, STOP-bizonyíték és kizárólagos hardware guard mellett |

## Térkép, evidence és vizuális export

| Eszköz | Scope |
| --- | --- |
| [r2b4_terkep](../tools/r2b4_terkep.py) | SLAM és tényleges Nav2 local costmap csak olvasó kép/export; cache/mentett map provenance külön |
| [semantic_map](../tools/semantic_map.py) | `r map export [--offline]`: natív SLAM + M2/M3 + igazolt robotpóz/Nav2-adat, JPG és újrarajzolható JSON |
| [minimap_live](../tools/r2b4_minimap_live.py) | Passzív L4 ASCII nézet; nem parancsküldő |
| [navigation_live_validation](../tools/navigation_live_validation.py) | A validation skill explicit offline acceptance mérése eredeti artifactokból |
| [navigation_validation_planner](../tools/navigation_validation_planner.py) | Néhány captured pure planner request újraszámítása; nem teljes live session |
| [capture_size_audit](../tools/r2b4_capture_size_audit.py) | Tárolt/projectált MCAP payloadméret-összevetés |
| [capture_ab_gate](../tools/r2b4_capture_ab_gate.py) | Specifikus korábbi capture statikus/A–B ellenőrzés; nem a canonical pytest manifest helyettesítője |

### Szemantikus világtérkép JPG

```bash
./r map export --json                         # már futó Robot SDK hostból
./r map export --offline --json               # mentett PublicWorld + SpatialService
./r map export --offline --map m2_test --json  # konkrét natív SLAM-mentés
./r map export --offline --snapshot runtime/terkep/semantic-<UTC>.json --json
./r help map export
```

Alapértelmezett cél: `runtime/terkep/semantic-<UTC>.jpg`, mellette az eredeti
lekérdezéseket és térképkötést őrző JSON. Másik cél: `--output FILE.jpg`; létező
JPG/JSON nem íródik felül. Másik memóriamentés: `--offline --world-state FILE`.
Függőség a Pillow és a rendszer DejaVu Sans betűkészlete; ROS Python nem kell.

A geometria az aktív választás vagy `--map` hitelesített natív SLAM PGM/YAML
mentése, a [SLAM owner](../tools/slam_toolbox.py) `read_map` integritásellenőrzésével.
Régi, térképazonosító nélküli exportból nem keletkezik új térképazonosság.
Az élő szemantika az [SDK](../r2b4_orchestration/robot_sdk.py) `robot.state` és
`spatial.context` olvasásából, a [SpatialService](../r2b4_orchestration/spatial_service.py)
lekérdezési nézetéből és a [PublicWorld](../r2b4_orchestration/world_model.py)
snapshotjából jön. Offline kizárólag e két modell privát memóriabeli restore/query
útja fut; robotruntime nem példányosul. Az élő mód nem indít hostot, nem esik
csendben offline adatra. Egyik mód sem kér mozgást, kamerát, LLM-et vagy memóriaírást.

Csak egyező `map_id`, natív `map_revision` és frame rajzolódik össze. A helyek
és tárgyak pontjelölők; nincs következtetett tárgyméret vagy alaprajzi geometria.
A régi (>60 s, eltérő boot, stale vagy offline), bizonytalan és mozgó ismeret
jelzése kombinálódik. Az eredeti monotonic mérési/megfigyelési idők és bootepochok
a képen is látszanak; nem konvertálódnak kitalált UTC-mérési idővé. A 60 s csak
megjelenítési küszöb, nem írja át a memória érvényességi szabályát.

A robotpózhoz friss, ugyanarra a natív revízióra lokalizált SpatialService-kontextus
kell. A Nav2-réteg a meglévő owner-ellenőrzött `status()` olvasását használja:
két egyező, friss lokalizációs kontextus között, ugyanazon változatlan natív
SLAM-sessionben született worker/path köthető a térképhez. A Nav2 egész számos
`map_revision` mezője rácsüzenet-számláló, nem a natív revízió. A régi, kötetlen
Nav2-fájlt az offline mód nem illeszti az aktív térképhez. Az export JSON-jából
az eredeti kötésű póz/útvonal/cél korábbi állapotként újrarajzolható. Ritkított
Nav2-útvonalnál csak az eredeti mintapontok látszanak, köztük nincs kitalált pálya.
Hiányzó/kizárt réteg oka a képen, részletei a JSON-ban szerepelnek.

## Timing, I/O és hardverdiagnosztika

A következő programok egy része csak olvas, más része saját véges sensor/runtime
mérést készít. Indítás előtt az adott parser motor/runtime/ownership viselkedését
kell ellenőrizni. Ebben a refaktorban egyik sem indult el.

| Eszköz | Feladat |
| --- | --- |
| [cpu2](../tools/r2b4_cpu2.py) | Passzív host- és alrendszer CPU/scheduler profiler; Motion Core nélkül is használható |
| [phase_timing_report](../tools/v3_phase_timing_report.py) | Meglévő phase timing evidence kiírása |
| [performance_audit](../tools/v3_performance_audit.py) | Affinity és leállítás utáni timing evidence |
| [control_rootcause](../tools/r2b4_control_rootcause_diag.py), [live_control_rootcause](../tools/r2b4_live_control_rootcause_diag.py) | Specifikus teljes-runtime/control-loop diagnosztikák |
| [imu_control_diag](../tools/r2b4_imu_control_diag.py), [periferial_control_diag](../tools/r2b4_periferial_control_diag.py) | IMU/encoder/LiDAR critical-path vizsgálat |
| [lidar_l4_latency_probe](../tools/r2b4_lidar_l4_latency_probe.py) | Live LiDAR→L4 késleltetés; full Nav2 mellett az L4 mapping módját külön ellenőrizni kell |
| [async_input_soak](../tools/r2b4_async_input_soak.py), [p0_async_acceptance](../tools/v3_p0_async_acceptance.py) | Konkrét async input/runtime fejlesztői próba |
| [sensor_measurement](../tools/v3_sensor_measurement.py), [mcap_measurement](../tools/v3_mcap_measurement.py) | Véges zero-output szenzor/state vagy STOP-only capture mérés; a `sensor_measurement --lidar-port ... [--with-imu]` mód csak a C1/IMU-t nyitja, [kézi próba és MCAP](LIDAR_MOTOR_NELKULI_PROBA.md) |
| [encoder_ab_probe](../tools/v3_encoder_ab_probe.py) | Motor-output nélküli raw A/B encoder vizsgálat |
| [nav2_navigation_probe](../tools/nav2_navigation_probe.py) | Motormentes valódi Nav2 integration, külön domain |
| [voice_mic_test](../tools/r2b4_voice_mic_test.py) | Motormentes live mikrofon/HAL mérés |
| [camera_test](../tools/v3_camera_test.py), [camera_calibrate](../tools/v3_camera_calibrate.py), [person_detection_test](../tools/v3_person_detection_test.py) | Maintenance/exclusive kamera-próbák és kalibráció; [owner gate](PERCEPTION_AND_VOICE.md) |

### CPU2 alrendszermérés

`./r cpu2 30 0.5` a már futó folyamatokat figyeli; nem indít alrendszert vagy
mozgást. Ugyanígy mérhető egy önálló validáció és több képesség együttműködése.
A Motion Core hiánya, kilépése vagy újraindulása nem szakítja meg a mérést.
A minták és összegzés alaphelye `runtime/cpu/`; ideiglenes próbához használható
a `--output-dir tmp/SAJAT_EGYEDI_CEL` kapcsoló.

A V2 sample/summary schema a korábbi `v3` folyamatfa helyett egymást kizáró
ownercsoportokat ad: `motion_core`, `peripherals`, `pico_drive`, `encoders`,
`imu`, `lidar`, `localization`, `slam`, `navigation`, `following`, `vision`,
`orchestration`, `skills`, `voice`, `tts`, `capture`, `status`. A közös Python
segédfolyamatok `support`, az azonosítatlan R2B4-workerek `r2b4_unidentified`,
a mérő saját folyamata `diagnostics`, a többi program `other` csoportba kerül.
Az önálló owner megelőzi a szülőfolyamat csoportját. Az azonosítás a tényleges
entrypoint, projektgyökér, folyamatfa, illetve supervisor PID/starttime/argv
ellenőrzésére épül; a worker szerepcímkéje önmagában nem elég.

A spawn-workerek induláskor best-effort `/proc` szerepcímkét kapnak kikapcsolt
affinity mellett is. A korábban indult, címke nélküli példányok azonosítatlanok
maradnak a következő szokásos újraindításukig. Az `observed=false` csoport nem
bizonyítottan üres alrendszer: nem figyeltünk meg hozzá besorolható CPU-deltát.
A folyamaton belül megosztott képességek költsége az ownernél marad;
`pico_drive` a host driverét méri, nem az MCU CPU-ját.

A CPU-adatok továbbra is egy magra és a teljes hostra normalizálva szerepelnek,
PID/starttime-azonossággal, thread/scheduler adatokkal, hőmérséklettel és
throttlinggal. Az átlag a megfigyelt időt súlyozza; a rövid életű vagy nem
olvasható folyamatok, IRQ/kernel és mintavételi eltérés reziduális marad.
A besorolás változásakor egy folyamat/thread több csoportszegmensben is
szerepelhet, korábbi CPU-ját nem soroljuk visszamenőleg az új csoportba.
A megtartott `runtime_*` mezők csak az induláskor opcionálisan kiválasztott
resident identitását követik; hiányzó CPU/scheduler adatuk `null`.
Az új minták `clock_epoch` és `monotonic_ns` mezője az eredeti életablakhoz
igazítja a CPU-mérést; warmup/leállítás/idle nem hígíthatja az aktív átlagot.

## Egyéb fejlesztői eszközök

- [skill_learning_probe](../tools/skill_learning_probe.py) és
  [skill_observer_learning_probe](../tools/skill_observer_learning_probe.py):
  scripted reasoninggel végzett motormentes mérés/javítás/reuse; nem valódi
  modell-routing bizonyítás.
- [validate_er2_p0](../tools/validate_er2_p0.py): célzott offline ER2-vizsgálat,
  nem fizikai elfogadás.
- [save.py](../tools/save.py): hosthoz kötött ZIP-backup segéd;
  [gitre.py](../gitre.py): Git segéd. Nem runtime alrendszer.
- [Agent software toolok](PUBLIC_ROBOT_SYSTEM.md#agent-és-fejlesztői-toolok):
  a közös source/config/evidence/learning ownerek, bounded válaszokkal.
- [Deploy](../deploy/): ROS/C++/solver/frontier build, RP1 telepítés és systemd;
  [telepítési térkép](CONFIGURATION.md).

A régi egyszeri távolságmérő shell-jegyzet
[archív példaként](history/legacy_distance_measurement.txt) maradt meg;
fix emberi referenciája és teljes-file első/utolsó pose összevetése nem általános
kalibrációs eljárás. Friss capture-alapú méréshez a fenti source-bound eszközök
hatókörét kell használni.
