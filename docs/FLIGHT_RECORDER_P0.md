# MCAP flight recorder és observation

[Dokumentációs térkép](README.md) · [MCAP/replay](MCAP_EVIDENCE.md) · [DIAG](DIAG.md)

A fájlnév egy korábbi fejlesztési fázisból maradt; ez a mai felvételi út leírása.
A capture passzív fogyasztó, nem control/safety/mission authority.
A szabályokat a [robotalkotmány](../ROBOT_ALKOTMANY.md)
tartalmazza.

A [GOLDEN K13](AGENTIKUS_KEPESSEGEK.md) a meglévő 5 Hz FULL útra épül,
eseményalapú teljes feladatnyommal és a gyors mozgáshoz szükséges natív adattal.
Ez cél, nem a jelenlegi capture általános teljességi állítása. Zstandard
archiválás és automatikus összegzés még fejlesztendő; capture-hiba továbbra sem
blokkolhat működést vagy hardver-release-t. A lossless archívum külön garancia
a felvétel hiánytalanságától; mérési definíció és kilépés csak a roadmapben van.

## Production felvétel

```text
completed V3 record → scope szerinti handoff → capture process → MCAP
host/HRI/ROS journal és telemetry ─┘
```

A [ProcessMcapCaptureSession](../v3/process_sidecars.py) bounded publicationt
használ: mintavett módban kompakt behavior summary, lezárt Motion Core
döntésminta és kérés szerint packed map,
50 Hz sensor-debug módban teljes typed execution record lép át. A sidecar
[capture IPC formátumait](../v3/capture_ipc.py) nem szabad a control összes
publicationjének egységes protokolljaként értelmezni.
Encoding/chunkolás/fájl-I/O a [McapCaptureConsumer](../v3/mcap_capture.py) feladata.
Nagy raw LiDAR nem tér vissza a control interpreterbe csak a rögzítés kedvéért.
A [NavigationDecisionRecorder](../v3/capture_navigation.py) completed döntések
változását figyeli; nem ad új döntési inputot.

| Scope | Mire való? |
| --- | --- |
| `c full`, alap 5 Hz | Kompakt behavior, eredeti események és a Motion Core mintavett döntéseinek önálló replayje |
| `c full c 50` | Lezárt input/state/checkpoint a natív V3-replayhez; teljes raw szenzorstream nélkül |
| `c alap` | Bounded előzménygyűrű, trigger körüli ablak |
| `c nincs` | Capture kikapcsolva |

A [capture_rate](../v3/capture_rate.py) támogatott mintavételi értékei
1/5/10/50 Hz; az operátori default 5 Hz. A low-level `McapCaptureConfig`
defaultja külön fejlesztői API, nem az operátori default.
A `full` nem korlátlan diszket vagy minden raw szenzor teljes adatfolyamát jelenti.

## Rögzített evidence

| Adat | Forrás / értelmezés |
| --- | --- |
| Tick/input/state/checkpoint, runtime | [execution](../v3/execution.py), [capture_encoding](../v3/capture_encoding.py); scope szerint |
| Navigációs döntésváltozás | [capture_navigation](../v3/capture_navigation.py): cél/plan/objective/constraint/safety, bounded alternatívák és truncation |
| ROS scan/map/costmap/path | Meglévő [Nav2/SLAM observation](../v3/nav2_diagnostics.py), eredeti forrásidő és bounded geometria/összegzés; nem teljes ROS bag |
| Nav2 log/controller/recovery/lifecycle | [nav2_diagnostics](../v3/nav2_diagnostics.py); nem teljes ROS bag |
| Brain/behavior/world/skill/interface | [public_runtime_evidence](../v3/public_runtime_evidence.py), host journal follower |
| Agent/voice/ER2 | [hri_evidence](../v3/hri_evidence.py); saját bounded előzmény és identity |
| Host CPU/RSS/load/hő és runtime timing | [host_telemetry](../v3/host_telemetry.py), [runtime_performance](../v3/runtime_performance.py) |

Az 5 Hz-es capture is tartalmazhat külön map-observationt; ez nem minden raw
LiDAR-scan vagy teljes 50 Hz-es input. A public journal follower nem készít
visszamenőleg teljes kognitív checkpointot. Teljes feladatlánc felvételét a
feladat kezdete előtt kell megnyitni.

A Motion Core minden kért mintához a döntés **előtti** saját checkpointját,
az eredeti lezárt inputot és az eredeti eredményt adja át. A control oldalon
csak ezek immutable referenciái kerülnek a mintába; a teljes gráf bejárása,
pickle és JSON-encoding a feeder/sidecar feladata. A checkpoint csak a kért
minták előtt készül; a canonical shutdown külön zárómintát kap. Ez nem raw
szenzorrögzítés, és a régi, ilyen mező nélküli 5 Hz-es MCAP nem válik utólag
replayelhetővé.

A meglévő `python -m v3.replay replay ...` belépő a
[mintavett replayerrel](../v3/sampled_replay.py) minden megőrzött döntést kétszer,
**a saját eredeti előállapotából** számol újra. Az eredeti eredmény kizárólag
összehasonlítás. Nincs hiányzó tick interpolációja, időbélyeg-frissítés vagy
előző kimenetből pótolt input. `sample_replay_complete` az összes tárolt
döntésminta határainak meglétét jelzi; a `MATCH` csak e minták döntéseire
vonatkozik. A result `continuous_state_comparison=false`: a köztes 50 Hz-es
futás és a külső ROS/perception algoritmusok nincsenek újrafuttatva. Egy nem
ütemezett fault körüli diagnosztikai sorhoz hiányozhat az előállapot; ilyenkor
teljes mintavett replay-teljességet sem állítunk.

## Integrity, lezárás és költség

A buffer/session record/byte kvóták a [McapCaptureConfig](../v3/mcap_capture.py)
és a [process CLI](../v3_process_runtime.py) részei. Required transport loss,
writer/disk hiba és kvótakimerülés explicit integrity eredmény; nincs automatikus
capture-törlő rotáció. A `.partial` nem final capture. Sikeres lezárásnál jelenik
meg a végleges `.mcap`; a runtime kilépése nem indít automatikus MCAP/DIAG/replayt.

A LiDAR-owner nem ismeri a recordert; nincs raw queue vagy end-marker, amely recoveryjét megakadályozná. Az encoder és IMU a lezárt tick mérési snapshotján látható. Capture- vagy status-hiba nem runtime STOP-input. A lezárás rövid, bounded; timeout esetén hiányos artifact maradhat. Használt gyűrű vagy eltérő capture-igény nem indítja újra a működő robotot.

A sample rate, queue-loss, capture-integrity és a control 50 Hz időzítése külön
mérés. A wall–thread-CPU különbség önmagában nem azonosít GIL-várást, I/O-t
vagy scheduler-preemptiont. Ha a timing összegzés kimaradt a megszakított futásból,
nem rekonstruálható egyszerűen az 5 Hz-es mintákból.

```bash
./r help capture
./r rt start c full c 5
# Ez mozgáskérés nélkül készíti elő a stacket.
./r sd
```

Fizikai feladathoz külön canonical mozgás és aktuális engedély kell.
A lezárt, explicit capture további útja: [MCAP/replay](MCAP_EVIDENCE.md).
Tesztek: [flight recorder](../tests/packs/deep/test_flight_recorder.py),
[mintavett Core replay](../tests/packs/deep/test_sampled_core_replay.py),
[navigation recorder](../tests/packs/deep/test_navigation_flight_recorder.py),
[capture bounds](../tests/packs/deep/test_navigation_capture_bounds.py).
