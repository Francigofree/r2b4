# Agentikus infrastruktúra — F1–F6 refaktor

**Dátum:** 2026-11-29. Előzmény: [forrásalapú audit](20261129_agent_infrastructure_audit.md).
Kiinduló commit: `01153835d8060d56b79c771c94c10c323e462dbc`.
A munka közben külső commit készült (`96fb52aa492d7b4f061bdead73915988b949c106`),
amely a forrásmódosításokat is tartalmazza; ezeket megőriztem. Az agent nem
indított commitot/pusht. A korábbi audit és az index meglévő változásai megmaradtak.

## Megvalósítás

| Tétel | Elkészült változás | Owning forrás |
| --- | --- | --- |
| F1 | A normatív contract megengedi a már létező, explicit hostoldali evidence-facade-ot. Az offline guard, a production-input tilalma, az eredeti MCAP és a projekció határa explicit. | [rétegcontract 11.3](../../STRUKTURALIS_RETEGEK_V3.md#113-explicit-offline-mcap-olvasás) |
| F2 | Az agent query külön mezőprojekciót, 32 000 karakteres válaszkeretet, omission/hash/lineage-t és forrássorrendű folytatást kapott. Base64 csak külön nyers byte-lapkérésre, legfeljebb 4096 bájtonként. A DIAG teljes atomi artifactot ment, kompakt választ és célzott mezőlekérést ad. | [agent adapter](../../r2b4_orchestration/agent_evidence_tools.py), [query](../../tools/mcap/query.py), [CLI](../../tools/mcap/cli.py) |
| F3 | Rendezett locatorlista, közös chunk-cache és korlátos dekódolt working set; a nézetek nem állítanak elő Base64-t. Az elemzési read-session megosztja a hash-ellenőrzést, teljes nyitó/záró hash mellett. Mutable nézet nem módosíthatja a cache-t. | [Capture](../../tools/mcap/reader.py), [DIAG registry](../../tools/diag/registry.py), [simulator analyze](../../tools/navigation_simulator/evidence.py) |
| F4 | C/C++/header/YAML/XML/CMake olvasás; determinisztikus, bejáráskor metszett keresés; opcionális path-scope; történeti docs csak opt-innel kereshető és jelölt. Streamelt 240 sor / 16 000 karakteres olvasás, folytatható hosszú sorokkal. | [source tools](../../r2b4_orchestration/agent_source_tools.py) |
| F5 | A bounded replay-ablakok közös strict preflightot használnak, ablakonként stat/identity-, záráskor teljes hash-ellenőrzéssel. Az összesítő checksumot kap; a verifier és feedback ellenőrzi minden canonical gyermek integritását, forrását és a teljes ticklefedettséget. | [ReplayBatch](../../v3/mcap_replay_bridge.py), [aggregate verifier](../../v3/replay_windows.py), [verifier belépő](../../v3/replay.py), [simulator](../../tools/navigation_simulator/evidence.py) |
| F6 | Opcionális upstream MCAP interop pack; hardvermentes gate+interop CI; explicit, dedikált ARM/ROS runnerre szánt virtuális smoke workflow. Egy tényleges helyi production SLAM/Nav2 virtuális smoke is lefutott. | [interop tesztek](../../tests/packs/interop/test_mcap_interop.py), [gate CI](../../.github/workflows/robot-contract.yml), [ROS smoke CI](../../.github/workflows/navigation-simulator.yml) |

Az algoritmusok, mozgási tuning, aktív robotconfig, L0–L12 authority, motorút és
permanent pytest-manifestek nem változtak. Az `AGENTS.md` rövid belépő maradt;
a részletes, aktuális használat a [tooltérképről](../TOOLS.md) elérhető lapokon van.
Új production dependency, EVI/SQLite előfeltétel, általános cache-szolgáltatás vagy
job scheduler nem került be.

## Megtartott és pontosított határok

- A canonical query `field` továbbra is szűr; a `select_fields` / CLI
  `--select-field` külön outputprojekció. A canonical CLI/library teljes byte-hű
  válasza alapértelmezésben megmarad; az agent válaszformája szándékosan kompaktabb.
- A 32 000-es keret kompakt JSON **karakter**, nem provider-token vagy díjgarancia.
  A teljes evidence a forráson/artifacton marad; az omission nem nulla mérés.
- A `read_session()` sikeres zárása előfeltétele a verified eredmény publikálásának.
  A teszt azonos stat-adatok mellett történő prefix-átírást is elutasít. Egy puszta
  stat-cache nem lett volna elég a filesystem időbélyeg-felbontása miatt.
- A decoded working set legfeljebb nyolc üzenet, összesen legfeljebb 1 MiB eredeti
  JSON-bájtmérettel; ez nem a Python objektumgráf RSS-korlátja. Nincs teljes futásnyi payloadlista.
- A 4096 tick / 128 MiB canonical replay-korlát változatlan. Az ablakos összesítő
  `continuous_state_comparison=false`: független checkpoint-szeletek, nem az
  ablakhatárokon át folyamatos állapotátvitel bizonyítása. A feedback ezt nem rejti el.
- Az upstream MCAP-csomag kizárólag izolált tesztkörnyezetbe került.
  A production strict reader támogatott tömörítetlen subsetjét nem bővítettük
  általános upstream-kompatibilitásra.

## Összehasonlító offline mérés

A korábbi audit kis, 720 302 bájtos szintetikus capture-jén a kiinduló reader és
az új reader ugyanazt a három analyzert futtatta: navigation, navigation_root_cause,
motion_performance. A baseline kód az eredeti Git-forrásból, memóriába betöltve
futott; forrásfájlokat nem kellett visszaírni. Az új út közös read-sessiont használt.

| Mért adat | Előtte | Utána |
| --- | ---: | ---: |
| Teljes snapshot-hash hívás | 28 | 3 |
| Snapshot-hash bemeneti bájt | 20 168 456 | 2 160 906 |
| JSON decode hívás, a kezdeti scannel együtt | 843 | 330 |
| Offline wall-time, egy mérésben | 1,1692 s | 0,6542 s |
| Ugyanazon egymezős agentquery kompakt JSON-válasza | 43 414 karakter | 719 karakter |

A három DIAG-riport producer-proveniencia nélküli JSON-ja **byte-azonos**;
közös SHA-256: `67d32720a9667695ca9822f7dc43af05a251581fc02ee45cb64ed217985921a3`.
A query a `/points/999/2` eredeti 234 scalarját és source-lineage-ét őrzi.

Mérési artifact: `tmp/infra_refactor_20261129_benchmark.json`.
A bemeneti fixture-ek a korábbi audit egyedi `tmp/` könyvtárában maradtak.
A hash-bájt nem fizikai lemezforgalom; a wall-time egyszeri kis offline mérés,
nem többórás capture-benchmark, live control-jitter vagy számlázott kvótamérés.

## Szoftveres validáció

| Ellenőrzés | Eredmény |
| --- | --- |
| Normál `./r test` | **18 passed, 1,61 s** |
| `./r test release` | **28 passed, 9,35 s** |
| Célzott source/adapter/DIAG/CLI/discovery készlet | **101 passed, 2,40 s** |
| A végső evidence/replay módosítások célzott készlete | **61 passed, 23,29 s** |
| Upstream MCAP interop, külön test environment | **3 passed, 0,06 s** |
| A CI minimális dependencykészlete tiszta, system-site-packages nélküli venvben | **18 gate + 3 interop passed**, pytest 9.2.0 mellett is |
| Két GitHub workflow YAML-ja | Helyi parserrel érvényes; távoli CI-futás nem történt |
| Dokumentáció / whitespace | 219 helyi hivatkozás érvényes; a teljes változás `git diff --check` szerint tiszta |

A tesztszámok külön futásokhoz tartoznak és átfedhetnek; nem összeadott egyedi
tesztszám. A releváns új peremesetek: nagy együzenetes válasz, raw lapok byte/hash
egyezése, query-kurzor, teljes DIAG-artifact megőrzése, hiányos evidence admission,
útvonal/symlink/kizárt fa, hosszú sor folytatása, módosított snapshot, hiányzó/sérült/
újrakötött/duplikált replay-gyermek és kihagyott tail. Az interop a chunk-adat
sérülésének független CRC-elutasítását is ellenőrzi.

Az új tesztek optional packokban vannak; gate/scenario budget nem nőtt.
Az izolált environmentek és pytest-artifactok `tmp/infra_refactor_20261129_*`
alatt maradtak. A már sikeres, érintetlen vizsgálatokat nem futtattuk teljes
packokkal újra; az új módosítások és hibajavítások releváns célzott ellenőrzést kaptak.

## Production SLAM/Nav2 virtuális smoke

Egyetlen, változatlan built-in `room` scenario futott a canonical simulator CLI-n,
75-ös izolált domainben. A meglévő `hardware_guard` az egész helyi próba alatt
kizárta a fizikai resident runtime egyidejű indítását. Nem indult fizikai motor-,
GPIO- vagy szenzoradapter; a motorsink és a plant virtuális volt.

| Tény | Eredmény |
| --- | --- |
| `sim doctor` | PASS |
| Simulator backend | `production_v3_slam_nav2` |
| Scenario / termination | `room` / `GOAL_COMPLETE` |
| Run státusz / hibák | PASS / üres hibalista |
| Fizikai output | `false` |
| Final STOP / virtuális test nyugalma | mindkettő igaz |
| Canonical replay | MATCH, **528 tick**, első divergence nincs |
| Replay-result verifier | PASS |
| Folyamat-utóellenőrzés | 0 megmaradt, e futási útvonalat használó processz |

Evidence könyvtár: `tmp/infra_refactor_20261129_ros_smoke/`.
Kompakt eredmény: `summary.json`; eredeti capture: `simulation/run/capture.mcap`;
teljes replay és run: ugyanott `replay.json`, `result.json`.

Capture SHA-256: `856cb1fd07586764b362d4ef7b1594d8dbf78c347c3ce061af3be9445207bfd6`.
Replay-result SHA-256: `d7cbba31466e0a856ecd0e24b8ba7fb4759488935fabf356cc3843646e496353`.

Ez valódi ROS-folyamatokkal végzett, teljes virtuális zárt hurkú próba.
Nem fizikai robotelfogadás, új szenzor-/hajtáskalibráció, endurance vagy jittermérés.
A többablakos batch/aggregate út célzott szintetikus tesztekkel bizonyított;
ez az 528 tickes ROS-capture egyetlen canonical replay-ablakba belefért.

## Fennmaradó korlátok

A távoli GitHub Actions bekötés, branch check-policy és a dedikált ARM/ROS runner
rendelkezésre állása nincs bizonyítva: a workflow-k elkészültek, a megfelelő
parancsok helyben sikeresek. Az F7–F9 általános dependency-reprodukciós,
tracked-runtime takarítási és egységes offline-policy/deadline javaslatai továbbra
is külön tételek. Nagy, valódi mérési MCAP-on mért teljes RSS/idő és szolgáltatói
kvótafogyás nincs igazolva. Fizikai robotmozgás nem történt.
