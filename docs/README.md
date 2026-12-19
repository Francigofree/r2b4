# R2B4 dokumentációs térkép

[Magyar áttekintés](../README.hu.md) · [English overview](../README.md) ·
[Agent belépő](../AGENTS.md)

A jelenlegi működést leíró lapok a **2026-11-25-i working tree** production
wiringjából és aktív konfigurációjából készültek. Source/config állapotot írnak
le, nem friss live elfogadást. A konkrét plugin, algoritmus, tuning, processzszám
és modellprovider változhat; a linkelt owning forrás az ellenőrzés kezdőpontja.

## Kérdés szerint

| Kérdés | Első olvasás | Következő source |
| --- | --- | --- |
| Merre tart a decentralizálás, mi az első fázis eredménye? | [Robotalkotmány](../ROBOT_ALKOTMANY.md), [fázisterv és P0 bizonyíték](DECENTRALIZACIO.md) | [Pico owner](../v3/adapters/pico_drive_process.py), [L11 servo](../v3/layers/l11_servo_control.py) |
| Mi ez a robot? | [README](../README.hu.md) | [konfiguráció/hardver](CONFIGURATION.md) |
| Mi a Motion Core határa? | [Motion Core](MOTION_CORE.md) | [core](../r2b4_motion/core.py), [production adapter](../v3/composition/native_control.py) |
| Hogyan fut az L0–L12? | [V3 runtime](V3_RUNTIME.md) | [resident belépő](../v3_process_runtime.py), [composition](../v3/composition/native_control.py) |
| Mit jelentenek a réteghatárok? | [Robotalkotmány](../ROBOT_ALKOTMANY.md) | [typed contracts](../v3/contracts/) |
| Mi kerülhet async/process edge-re? | [Végrehajtási alapelvek](../ROBOT_ALKOTMANY.md#döntés-recovery-és-konfiguráció) | Az érintett adapter és [runtime config](../conf/vezerles.json) |
| Mi az aktív config és hogyan települ? | [Konfiguráció](CONFIGURATION.md) | [ConfigResolver](../r2b4_orchestration/config.py), [deploy](../deploy/) |
| Mely ROS-komponensek futtathatók? | [ROS 2 leltár](ROS2_COMPONENTS.md) | [Nav2 launcher](../tools/nav2_planner.py), [SLAM launcher](../tools/slam_toolbox.py) |
| Hogyan térképez/lokalizál? | [SLAM Toolbox](SLAM_TOOLBOX_INTEGRACIO.md) | [SLAM bridge](../r2b4_hardware/slam_toolbox_bridge.py) |
| Hogyan navigál/cirkál/recoverel? | [Nav2 / Room Cruise](NAV2_PLANNER.md) | [bridge](../v3/nav2_navigation_bridge.py), [L6 acceptance](../v3/layers/_l6_nav2.py) |
| Mi történik a kért sebességgel? | [Sebesség/PWM](SPEED_PATH_AND_RP1_PWM.md), [hangolás](MOTION_TUNING.md) | [wheel limits](../v3/wheel_motion.py), [L9](../v3/layers/l9_operational_constraints.py) |
| Mi a fizikai vezérlés következő fejlesztési sorrendje? | [Egységes Pico → LiDAR → AMR refaktorterv](PICO2W_HAJTAS_INTEGRACIOS_TERV.md) | [P0–P6 sorrend](PICO2W_HAJTAS_INTEGRACIOS_TERV.md#12-egységes-prioritás-függőségek-és-kilépési-feltételek), [mérhető kapuk](PICO2W_HAJTAS_INTEGRACIOS_TERV.md#20-közös-mérhető-elfogadás-és-offline-végrehajtás) |
| Ki kezeli a célokat és a memóriát? | [Publikus rendszer / LCE / agent](PUBLIC_ROBOT_SYSTEM.md) | [public runtime](../r2b4_orchestration/robot_runtime.py), [Brain](../r2b4_orchestration/brain_core.py) |
| Hogyan írok/futtatok skillt? | [SDK és worker](ROBOT_SDK_AND_SKILLS.md), [skillkönyvtár](../robot_skills/README.md) | [SDK](../r2b4_orchestration/robot_sdk.py), [library](../r2b4_orchestration/skill_library.py) |
| Hogyan mérhető/javítható egy skill? | [Skillfejlesztés](SKILL_DEVELOPMENT.md) | [learning tools](../r2b4_orchestration/learning_tools.py) |
| Kamera, média, követés, hang? | [Perception és voice](PERCEPTION_AND_VOICE.md) | [vision owner](../r2b4_perception/vision_owner.py), [conversation](../r2b4_voice/conversation_interface.py) |
| ER2 és metrikus mozgások? | [ER2 / finite action](ER2_NAVIGATION.md) | [finite executor](../v3/finite_navigation.py), [ER2 bridge](../r2b4_er2/tool_bridge.py) |
| Milyen parancs/tool létezik? | [r launcher](R_LAUNCHER.md), [tooltérkép](TOOLS.md) | `./r commands --json`, `./r tools`, `./r caps --json` |
| Mit tartalmaz a capture? | [Flight recorder](FLIGHT_RECORDER_P0.md) | [capture sidecar](../v3/process_sidecars.py) |
| Hogyan dolgozom fel / replayelem? | [MCAP és replay](MCAP_EVIDENCE.md) | [olvasó](../tools/mcap/reader.py), [Replayer](../v3/replay.py) |
| Miért állt meg / hol az első hiba? | [DIAG](DIAG.md), [experience út](EXPERIENCE_DEVELOPMENT.md) | [analyzerek](../tools/diag/analyzers/) |
| Hogyan szimulálok/hangolok? | [ROS simulator](LOCAL_NAVIGATION_SIMULATOR.md), [natív kísérletek](ROBOT_MOTION_EXPERIMENTS.md) | [sim runtime](../tools/navigation_simulator/runtime.py), [tunerek](../tools/tuners/) |
| Melyik teszt kell, mi bizonyított? | [pytest policy](PYTEST_POLICY.md), [validáció/korlátok](../ROBOT_ALKOTMANY.md#validáció-és-bizonyítási-határok), [tesztfa](../tests/README.md) | [test runner](../v3/test_runner.py), manifestek |
| Mi történt korábban? | [Dátumozott elemzések](analysis/README.md), [korábbi fejlesztési eredmények](history/README.md) | A jelentéshez kötött eredeti artifact, ha rendelkezésre áll |

Konkrét feladathoz a megfelelő sort és az owning forrást érdemes megnyitni,
nem a teljes dokumentációt. A bounded `docs.read/source.read` és szűk `rg`
keresés a nagy dump helyett használható. Az agent docs-kereső a történeti
Markdownot is megtalálhatja: a lap eleji státuszt mindig együtt kell olvasni a találattal.

## Működés, szabály, bizonyíték, terv

- **Egész-robot authority:** a [robotalkotmány](../ROBOT_ALKOTMANY.md).
  Ez rögzíti a végrehajtás, idő, lifecycle és bizonyítás tartós garanciáit is.
- **Jelenlegi implementáció:** a fenti célzott lapok, forrás/config hivatkozásokkal.
- **Bizonyítási korlát:** a mérés/replay/test scope-ja; összefoglaló a
  [validációs lapon](../ROBOT_ALKOTMANY.md#validáció-és-bizonyítási-határok). A beállított érték nem mért teljesítménygarancia.
- **Történeti eredmény/korabeli terv:** `analysis/` és `history/`, saját dátummal.
  Az ottani command, config, tesztszám és „következő lépés” nem aktuális utasítás.

A régi PLAN/korszerűsítés/javítás fájlnevek többnyire rövid átvezetők, hogy a
korábbi hivatkozások célhoz érjenek. Az aktuális rendszerleírás nincs bennük
megismételve. A 2026-11-29-i [fizikai refaktorterv](PICO2W_HAJTAS_INTEGRACIOS_TERV.md)
egyetlen Pico 2 W → LiDAR-adatút → közös AMR-elfogadás sorrendet tervez;
RP1-fejlesztési ág nincs. A tervben külön szerepelnek az elkészült offline
mérföldkövek és a nyitott fizikai/idő/fedettség kapuk. A P3 szoftveres integráció
és a P4 SDK-driver eredménye a terv 23.8–23.9. pontjában van. A typed servo-határ
aktuális authorityja a robotalkotmány; offline működése nem fizikai elfogadás.
