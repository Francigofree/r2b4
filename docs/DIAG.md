# DIAG — evidence-alapú diagnosztika

[Dokumentációs térkép](README.md) · [MCAP](MCAP_EVIDENCE.md) ·
[fejlesztési evidence](EXPERIENCE_DEVELOPMENT.md)

## Bemenet és kimenet

A [DIAG context](../tools/diag/context.py) az eredeti MCAP-ot olvassa a
[közös olvasón](../tools/mcap/reader.py) keresztül, teljes strukturális scan után.
A scan teljessége, a production capture integritása, az analyzer alkalmazhatósága
és a robot fizikai eredménye külön tény.

A [kimeneti típusok](../tools/diag/contracts.py) fact, derived measurement,
relationship és data quality megfigyelést, numerikus metrikát, epizódot,
coverage-et és source-reference-et tartalmaznak. Nincs production parancs vagy
javítási javaslat. A [registry](../tools/diag/registry.py) a preskriptív kimeneti
kulcsokat is elutasítja.

A `navigation_root_cause` recorded döntési mechanizmust, hipotézist és evidence
hiányát külön kezeli. A `root_cause_inferred` nem bizonyossági vagy replay-verdict.
Egy L6-elutasítás ténye önmagában nem bizonyítja a fizikai akadály vagy a hiányzó
adat keletkezésének okát.

## Használat

```bash
./r diag list --json
./r diag admission navigation RUN.mcap --json --no-save
./r diag navigation_root_cause RUN.mcap --json
./r diag motion_performance RUN.mcap --json
./r diag full RUN.mcap --json
```

Argumentum nélkül: `full latest`; a `runtime/captures/*.mcap` legfrissebb
lezárt fájlját választja. Sérült forrás explicit úttal vizsgálható.
Alapból a [persistence](../tools/diag/persistence.py) atomi artifactot ment a
`runtime/diag/` alá; `--no-save` ideiglenes futást kér.

A launcher és az agent `diag.run` útja a
[hardware_guard](../v3/host_cli.py) kaput használja, aktív resident runtime mellett
nem indít nehéz offline elemzést. Élő státusz: `./r d` vagy `./r rt diag`.
A [tools.diag](../tools/diag/cli.py) package offboard is használható.

## Analyzerek

Az aktuális sémák/required/optional view-k és sorrend:
[build_default_registry](../tools/diag/registry.py), `./r diag list`.
A következő táblázat tájékozódási térkép, nem külön kiválasztási szabály.

| Analyzer | Scope |
| --- | --- |
| evidence_health | Coverage, integritás, hiányzó forrás |
| execution_chain | Command–mission–navigation–motion–actuation kapcsolat |
| safety | Rögzített safety/health/latch |
| recovery | Recovery epizód és mért folytatás |
| navigation | Cél/terv/döntés, bounded alternatívák, coverage-változás |
| navigation_root_cause | Megállás/hibás progress első bizonyított mechanizmusa és hipotézisek |
| localization | Pose/quality/frame/generation és mérési kapcsolat |
| drive | Kerék/actuator és feedback evidence |
| motion_performance | Korábbi L9 referencia és következő L3 becslés, tracking/progress/megállás |
| world_model | Operational world/cell/revision evidence |
| lineage | Sequence/revision/source kapcsolatok |
| lifecycle | Runtime/mission/behavior élettartam |

Megvalósítások: [analyzers](../tools/diag/analyzers/).
Admission: APPLICABLE, NOT_APPLICABLE, INSUFFICIENT_EVIDENCE vagy ERROR.
Hiányzó required evidence nem nulla mérés és nem automatikus siker.
Az admission/analyzer eredménytől függően a CLI exit 2 is lehet;
ez nem automatikusan olvasási hiba.

## Agent és bizonyítás

A [közös evidence toolok](../r2b4_orchestration/agent_evidence_tools.py)
`diag.list/run`, MCAP-query, replay és bounded feedback felületet publikálnak.
Az agent `diag.run` teljes riportját a meglévő atomi persistence a `runtime/diag/`
alá menti; a válasz legfeljebb 32 000 kompakt JSON-karakter. Az admission és
root-cause jelzés nem válik sikerré a projekciótól. Nagy részletnél omission,
eredeti subtree-hash és JSON pointer szerepel; az `artifact` a teljes fájl útját,
bájthashét és a teljes eredmény kanonikus JSON-hashét adja. Az opcionális
`select_fields` listával pontos riportmezők kérhetők, a hiányzó részlet nem nulla mérés.
A CLI teljes JSON-kimenete változatlan.

A registry egy analyzer, illetve `full` esetén a teljes analyzercsoport köré
ellenőrzött `Capture.read_session()`-t tesz. A lezáró prefix-hash megelőzi a
verified riport visszaadását/publikálását; a több nézet nem jelent külön teljes
hash-olvasást minden layerhez. A teljes MCAP nem kerül payloadlistába.

A teljes artifact a hivatkozáson marad; a méretkorlátos összefoglaló omissiont,
pointert és hash-t őriz. A source `message_id/source_pointer/tick_id` az első
hibás boundaryhoz való visszakeresést teszi lehetővé.

Mintavételi rés, mission/frame/generation váltás és érvénytelen pose között nincs
feltételezett folyamatos mozgás. Az L3-ból számolt út és sebesség nem független
fizikai ground truth. Analyzerhiba és evidence gap a jelentés része,
nem ajánlás automatikus motoros újrapróbára.

Tesztek: [DIAG evidence](../tests/packs/feature/test_tools_diag_evidence.py),
[root cause](../tests/packs/feature/test_tools_diag_navigation_root_cause.py),
[persistence](../tests/packs/feature/test_tools_diag_persistence.py),
[quality](../tests/packs/feature/test_tools_diag_p0_p1_quality.py).

