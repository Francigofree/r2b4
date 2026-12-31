# R2B4 dokumentációs térkép

[Magyar áttekintés](../README.hu.md) · [English overview](../README.md) ·
[Agent belépő](../AGENTS.md)

**Következő irány, 2026-12-28:** [HOME / `home_life`](HOME_KEPESSEGEK.md).
Ez az egyetlen aktív terv és új session-belépő, konkrét otthoni feladatokkal.
A [GOLDEN funkcionálisan lezárt, humán elfogadású alap](AGENTIKUS_KEPESSEGEK.md);
a korábbi teljes K01–K15 mérési verdict NOT PROVEN marad. Az RC/FP és M1–M3
eredményei is megmaradnak saját bizonyítási korlátaikkal. A régi programok
nem külön feladatok; változást konkrét HOME-funkció vagy bizonyított hiba indokol.

A működést leíró lapok saját dátumú production source/config állapotot írnak
le, nem új live elfogadást. A konkrét plugin, algoritmus, tuning, processzszám
és modellprovider változhat; a linkelt owning forrás az ellenőrzés kezdőpontja.

## Kérdés szerint

| Kérdés | Első olvasás | Következő source |
| --- | --- | --- |
| Mi a következő fejlesztés, honnan induljon az új session? | [HOME roadmap, H0–H5 és session-belépő](HOME_KEPESSEGEK.md), [agent belépő](../AGENTS.md) | [Skillek](../robot_skills/README.md), [SDK](../r2b4_orchestration/robot_sdk.py) |
| Mi lett a GOLDEN eredménye? | [Funkcionális lezárás, humán elfogadás és mérési határ](AGENTIKUS_KEPESSEGEK.md) | [Archivált követelmények](history/20261228_golden_roadmap.md) |
| Mi maradt meg a decentralizálásból? | [Megőrzött állapot és felfüggesztett lezárási lista](DECENTRALIZACIO.md) | [Motion Core](../r2b4_motion/core.py), [producer](../r2b4_hardware/peripheral_owner.py) |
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
| Hol a korábbi Pico → LiDAR → AMR terv? | [Történeti terv belépője](PICO2W_HAJTAS_INTEGRACIOS_TERV.md) | [Korabeli eredmények](analysis/20261206_pico2w_integration_history.md), [jelenlegi konfiguráció](CONFIGURATION.md) |
| Ki kezeli a célokat és a memóriát? | [Publikus rendszer / LCE / agent](PUBLIC_ROBOT_SYSTEM.md) | [public runtime](../r2b4_orchestration/robot_runtime.py), [Brain](../r2b4_orchestration/brain_core.py) |
| Hogyan írok/futtatok skillt? | [SDK és worker](ROBOT_SDK_AND_SKILLS.md), [LVL0/LVL1 képességleltár](LVL0_BASIC_SKILLS.md), [skillkönyvtár](../robot_skills/README.md) | [SDK](../r2b4_orchestration/robot_sdk.py), [library](../r2b4_orchestration/skill_library.py) |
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
- **Egyetlen következő fejlesztési terv:** a [HOME roadmap](HOME_KEPESSEGEK.md).
  A [GOLDEN lezárása](AGENTIKUS_KEPESSEGEK.md) és archivált mérési szerződése
  megőrzött háttéranyag, nem új feladatlista.
- **Jelenlegi implementáció:** a fenti célzott lapok, forrás/config hivatkozásokkal.
- **Bizonyítási korlát:** a mérés/replay/test scope-ja; összefoglaló a
  [validációs lapon](../ROBOT_ALKOTMANY.md#validáció-és-bizonyítási-határok). A beállított érték nem mért teljesítménygarancia.
- **Történeti eredmény/korabeli terv:** `analysis/` és `history/`, saját dátummal.
  Az ottani command, config, tesztszám és „következő lépés” nem aktuális utasítás.

A régi PLAN/korszerűsítés/javítás fájlnevek többnyire rövid átvezetők, hogy a
korábbi hivatkozások célhoz érjenek. Az aktuális rendszerleírás nincs bennük
megismételve. A korábbi fizikai refaktorterv és a decentralizáció eredményei
megmaradnak, nyitott kapuik nem automatikus GOLDEN-előfeltételek. A typed servo-határ aktuális
authorityja a robotalkotmány; offline működése nem fizikai elfogadás.
