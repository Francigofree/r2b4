# Mért skillfejlesztés és tanulási próbák

[Dokumentációs térkép](README.md) · [SDK](ROBOT_SDK_AND_SKILLS.md) ·
[evidence-eszközök](TOOLS.md)

Az [egyetlen következő roadmap a HOME](HOME_KEPESSEGEK.md), a
[funkcionálisan elfogadott GOLDEN-alapra](AGENTIKUS_KEPESSEGEK.md) építve.
A konkrét otthoni feladatok vezetik a fejlesztést. A learning loop nem a főskill
független validátora; a robot saját sikerközlése nem minősítés.
Source-first, robot/functionality-first és replay/simulator-first alapján a
fejlesztő önállóan választja a célt igazoló legolcsóbb megfelelő utat.
Az alábbi learning loop meglévő lehetőség, nem kötelező módszertan vagy
előfeltétel; a működő képesség és annak minősége vezessen.

A [SkillLearningLoop](../r2b4_orchestration/skill_learning.py) hostoldali bounded
fejlesztési ciklus. A meglévő skill baseline-ját méri, szükség esetén AgentCore/
LLM segítségével módosít és újramér. Nincs live-run fallback. A skill saját
sikerflagje és a provider válasza nem független cél-oracle.

## Belépés és adapterek

```bash
./r help learn
./r learn "A scenario célfeltételének teljesítése" --skill SKILL_NEVE --scenario docs/examples/skill_learning_threshold.json --json
```

A példában a skill és a scenario összetartozását a fejlesztőnek kell megadnia.
A parancs motormentes, de modellt hívhat, skillforrást menthet és artifactokat
készíthet. A [learning CLI](../r2b4_orchestration/learning_cli.py) a közös
provider/auth/failover és prompt utat használja; egy megfelelő baseline után
modellhívás nélkül is befejeződhet.

| Próba | Implementáció | Mit bizonyít? |
| --- | --- | --- |
| Szemantikus/API fixture | [skill_simulation](../r2b4_orchestration/skill_simulation.py) | A megadott skill feltételeinek teljesítése a megadott szintetikus inputon |
| Recorded observer trace | [példa](examples/skill_learning_recorded_observer.json), [adapter](../r2b4_orchestration/skill_simulation.py) | Source measurement/sequence/coverage megőrzése a rögzített intervallumban; nem live freshness |
| Differenciális PWM plant | [motion_simulation](../r2b4_orchestration/motion_simulation.py), [példa](examples/skill_learning_motion.json) | Canonical V3 + virtuális fizika; modellhez kötött ground truth/oracle |
| Több környezet / páros összevetés | [learning_tools](../r2b4_orchestration/learning_tools.py), [suite példa](examples/skill_learning_motion_suite.json) | Azonos scenario/seed/plant mellett mért delta és regresszió |
| Teljes ROS navigation szimuláció | [külön `r sim` út](LOCAL_NAVIGATION_SIMULATOR.md) | Valódi SLAM/Nav2 folyamattal és virtuális device edge-dzsel végzett próba |

A skill plant és a teljes ROS-szimulátor külön fejlesztői eszköz; az egyik
eredménye nem automatikusan a másik vagy a fizikai robot eredménye.

## Feedback és live határ

A [learning toolok](../r2b4_orchestration/learning_tools.py) adják a trial,
read, compare, live_plan és live_feedback felületet. A teljes measured artifact
a válasz `feedback_path`/SHA256 mezőjével olvasható; nagy LLM-válaszban explicit
omission/pointer marad. A `learning.read` lapozva olvas JSON-pointer szerint.

A capture-integrity, replay, Python-return, független check, és fizikai outcome
külön eredmény. Hiányos observer coverage mellett sikeres Python-return is
INCOMPLETE lehet. A modellezett mozgássiker külön élő validációs igényt jelent.
A `learning.live_plan` csak tervet és engedélykérdést készít, nem indít mozgást;
a live_feedback konkrét eredeti capture/skill source identityt követel.

A [konfigurációs kísérletek](ROBOT_MOTION_EXPERIMENTS.md) és az
[experience út](EXPERIENCE_DEVELOPMENT.md) a meglévő evidence-et fogyasztják.
Tesztek: [learning CLI](../tests/packs/feature/test_learning_cli.py),
[recorded observer](../tests/packs/feature/test_skill_recorded_observer.py),
[experiments](../tests/packs/feature/test_learning_experiments.py).
A [2026-10-11/12-i bizonyítás](history/20261011_12_lce_skill_evidence.md) történeti,
nem a mai összes provider/skill általános elfogadása.
