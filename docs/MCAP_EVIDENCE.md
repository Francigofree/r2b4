# MCAP-alapú offline evidence és replay

[Dokumentációs térkép](README.md) · [Flight recorder](FLIGHT_RECORDER_P0.md) · [DIAG](DIAG.md)

Az egyetlen tárolt forrás az eredeti MCAP. A [közös olvasó](../tools/mcap/reader.py)
közvetlenül ebből szolgáltat üzeneteket, diagnosztikai nézeteket és keresést.
Nincs EVI compiler, külön `.evidence` könyvtár, NDJSON-export vagy SQLite-előfeltétel.
A production shutdown elengedi a device-ownereket; a capture külön bounded lezárást kap. Diagnosztikai backlog vagy hiányos artifact nem akadályozhat recoveryt. Automatikus offline elemzés nincs.

A [GOLDEN roadmap](AGENTIKUS_KEPESSEGEK.md) K13 célja a veszteségmentes
Zstandard-archívum, replay és automatikus összegzés. A jelenlegi
[writer](../v3/mcap_writer.py) tömörítetlen chunkot készít; az olvasó opcionális
zstd-dekódere nem kész archiválási workflow. Lezárt eredeti MCAP archiválása és
byte-azonos visszaállítása elegendő megoldás lehet; az eredeti/hash megőrzendő,
round-trip/verify és a deklarált határ replayje szükséges. A független GOLDEN
validátor szintén fejlesztési cél; a meglévő MATCH csak saját határát bizonyítja.

A processzes capture control-oldali tapja csak a lezárt, immutable rekord
referenciáját teszi egy korlátos helyi C `SimpleQueue`-ba. A passzív CPU-kra
indított relay thread végzi a projectiont, döntésváltozás-felismerést,
map-packinget, processzliveness/Event ellenőrzést és a meglévő multiprocessing
IPC publikálását; a control-oldali `failed` csak cache-t olvas. Telített helyi
vagy IPC queue esetén jelölt capture-adatvesztés történik. Lezáráskor, a canonical
STOP után, bounded relay-drain előzi meg a sidecar számlálóhoz kötött finishét.
Az eszközök és a supervisor saját compute-igényeinek igazolt elengedése után a
capture sidecar legfeljebb 15 másodpercet kap a drainre és a tartós
fájlvéglegesítésre. A végső `fsync` után történik a no-clobber publikálás;
időtúllépésnél a `.partial` megmarad, és a hiány jelzett. Ez a külön
véglegesítés nem tartja fel a STOP-ot, az erőforrás-release-t vagy az új feladatot.
Ez eltávolítja a tapból a Condition/Event várakozás lehetőségét; a tényleges
control jittert külön futás méri, a queue típusa önmagában nem időzítési bizonyíték.

```bash
./r mcap                           # inspect latest
./r mcap inspect CAPTURE.mcap
./r mcap verify CAPTURE.mcap
./r mcap query CAPTURE.mcap --tick-id 1505 --layer L11
./r mcap query CAPTURE.mcap --field 'expected.layers.L11.*' --limit 10
./r mcap query CAPTURE.mcap --field 'expected.layers.L11.*' --select-field 'expected.layers.L11.*' --no-raw --limit 10
./r mcap source-message CAPTURE.mcap msg-000000000001
./r mcap records CAPTURE.mcap --kind metadata
./r diag full CAPTURE.mcap --json
./r diag motion_performance CAPTURE.mcap --json --no-save
python3 -m tools.mcap --help
python3 -m tools.replay_object_fusion CAPTURE.mcap --output tmp/egyedi-fusion-replay.json
python3 -m tools.replay_object_memory CAPTURE.mcap --initial-state tmp/kezdo-vilag.json --output tmp/egyedi-memory-replay.json
./r mcap activity CAPTURE.mcap --output tmp/egyedi-tevekenyseg
./r mcap activity CAPTURE.mcap --run-id SDK_RUN_ID --output tmp/masik-tevekenyseg
```

A tárgymemória-replay a lezárt, befogadott észleléstől a landmarkig és az
explicit társítási bizonytalanságig fut. Megőrzi a forrás mérési UTC-idejét,
csak a származtatott publikáció monotonic/UTC-idejét nem hasonlítja. Új producer
és boot eldobja a trackkötést, az előző térképi tudás megmarad. Ez nem fizikai
tárgyazonosság-, tracker- vagy SLAM-replay.

A `mcap activity` a meglévő Scannerrel közvetlenül az eredeti MCAP-ból készít
`activity.html` és `activity.json` vizsgálati nézetet. Nincs új rögzítő vagy
runtime-folyamat. A HOME teljes capture-je megőrzi a Brain/behavior/SDK/hang
eseményeket és a mintavett natív állapotokat; a passzív rögzítés telítődése
jelzett adatvesztés, nem blokkolhatja a robotot.

A HTML-ben kereshető mozzanatsor, activity-nként szándék/cél/eredmény,
megközelítési távolság/irány, beszédkérés és külön PLAYED-visszaigazolás,
valamint natív navigációs/safety állapotváltások láthatók. A becsült lokális
és globális pálya külön rajz; hiány, frame- vagy generációváltás megszakítja.
Kért Nav2-cél és becsült robotpálya külön jelölés, tervezett útvonal nem lesz
kikövetkeztetve. A natív minták capture-szintűek; activityhez csak explicit
mission-id köti őket. Nem társított események szűrt runnál is láthatók.

Minden mozzanat eredeti MCAP message-idhez, időhöz és payloadhash-hez kötött.
A forráshash, eredeti monotonic/epoch, sequence-hiányok, kumulatív dropjelzések,
hiányzó kezdés/lezárás és a nézet méretkorlátja is a jelentés része.
Az SDK-goal indulása megelőzheti a capture indulását; a későbbi Brain-snapshot
deklarált kezdőideje megjelenhet, de nem pótolja a hiányzó kezdőeseményt.
A terminális SDK-cleanup is kilóghat a saját runtime capture-ablakából.
Hiányból nem keletkezik siker vagy teljes felvétel. Az odometriai pálya és a
detektor címkéje nem független fizikai igazolás; a humán megfigyelés külön marad.
A célkönyvtárnak újnak kell lennie; az eredeti MCAP és a korábbi export nem íródik felül.

A kamera–LiDAR replay a `v3.following_observation` eseményekben megőrzött
`R2B4_CAMERA_LIDAR_FUSION_SAMPLE_V1` bemeneteken a production fúziót futtatja.
ROI-geometriát és kizárólagos scanpont-hozzárendelést ellenőriz, eredeti
kép-/scan-pózzal és configgal. Nem rekonstruál képi identitást, range-előéletet,
natív szabályozót vagy nem rögzített képeket. Hiányzó boundary esetén
INCONCLUSIVE. A geometriai float-összevetés 1e-12 toleranciája a Python
3.11/3.12 összegzési eltérését kezeli; a pont-hozzárendelés pontos egyezést vár.

A szemantikus tárgymemória replay a futás előtti eredeti `public_world/state.json`
checkpointból és az MCAP elfogadott `object_position` megfigyeléseiből futtatja
az `ObjectMemory`-t. A tartós landmarkok értéke, eredeti mérési ideje, scope-ja,
confidence-e és lineage-e pontosan egyezzen; a származtatott írás későbbi
`observation_time_ns` ideje kimarad az összehasonlításból. A két forrás hash-e
az eredmény része. Ez a lezárt szemantikus határt ellenőrzi, nem a kamerát,
a SLAM-ot, fizikai objektumazonosságot vagy a nem rögzített megfigyeléseket.

A forrás elhagyásakor vagy `latest` esetén a CLI és a DIAG a
`runtime/captures/*.mcap` legutóbb módosított valódi, nem symlink fájlját választja;
azonos mtime esetén a fájlnév dönt. Aktív `.partial` fájl nincs az automatikus
választásban. Sérült vagy növekvő fájl explicit úttal, az induláskor rögzített EOF-ig vizsgálható.

Az agent/host felület: `mcap.summary/query/source_message`, `diag.list/run`,
`replay.run`, `evidence.feedback`. Az `evidence` paraméter MCAP-fájlt jelent.
A korábbi `evi.compile` és `r evi` megszűnt: a fordítási lépést el kell hagyni,
a korábbi bundle-path helyett az eredeti MCAP útját kell megadni. A navigációs
validáció és a tanulási live feedback egyetlen `capture`-ből is elvégezhető;
az opcionális `evidence` másik MCAP esetén is hash-egyezést követel. Korábbi lokális
artifactot a refaktor nem töröl és nem ír át. A megosztható önálló artifact maga az MCAP.

A canonical query `field` argumentuma üzenetszűrő, **nem kimeneti projekció**.
A külön `select_fields` API / ismételhető `--select-field` választ kimeneti
mezőket; az eredmény `selected_fields` mapjének kulcsai eredeti JSON pointerek.
A library/CLI alapból továbbra is teljes, byte-hű üzenetet ad. `--no-raw` /
`include_raw=False` elhagyja a Base64 előállítását. `after_message_id` /
`--after-message-id` kizáró forrássorrendű folytatási kurzor.

Az **agent** `mcap.query` alapból Base64 nélkül, legfeljebb 32 000 kompakt JSON-
karakterben válaszol, és `field` esetén arra a mezőre projektál. Külön
`select_fields` felülírhatja ezt a projekciót; a szűrés jelentése változatlan.
`truncated`, `next_message_id`, omission/pointer/hash jelzi a kihagyást.
Folytatáshoz az utolsó visszaadott sor `message_id` értékét add meg
`after_message_id`-ként. Az agent `mcap.source_message` is méretkorlátos;
`include_raw=true`, `raw_offset`, `raw_limit_bytes=1..4096` kéri az eredeti bájtok
egy lapját. A `raw_range.next_offset_bytes` a következő lap; a teljes payload hash-e
és mérete minden lapon megmarad. Hiányjelzés nem adatvesztés vagy új evidence.

## Megőrzött funkciók és adatjelentés

| Korábbi feladat | Közvetlen MCAP-megoldás |
| --- | --- |
| Coverage, integrity és készlet | `Capture.inspect()`, `mcap inspect/verify`, DIAG `evidence_health` |
| Topic, tick, layer, sensor, field és időszűrés | [query](../tools/mcap/query.py); minden array-elem kereshető |
| Normalizált ticks/events/runtime/checkpoints/layers/sensors/LiDAR nézet | `Capture.iter_view()`; eredeti JSON és JSON pointer |
| Eredeti üzenet és lineage | `source_message(message_id)`, byte offset, chunk/nested offset, channel, sequence, log/publish ns, payload size/hash/base64 |
| Schema/channel/metadata, ismeretlen rekord, sérülési tartomány | `mcap records`; az eredeti bájtok az MCAP-ban maradnak |
| DIAG, validáció, tanulás és simulator analyze | Közös `Capture` olvasó; nincs előzetes export |
| Determinisztikus újrafuttatás | Változatlan canonical Replayer, közvetlen MCAP-forrás |

A [scanner](../tools/mcap/scanner.py) egyszer, fix `fstat` EOF-ig olvas,
CRC/framing/footer ellenőrzéssel. Csak bizonyított rekordhatáron ment adatot;
nincs byte-pattern alapú resync. A teljes üzenetek egy félbevágott uncompressed
chunkból is olvashatók. Binary, invalid UTF-8, hibás vagy duplicate-key JSON
nem lesz nézet, de eredeti bájtjai továbbra is lekérhetők. Unknown rekordok
nem tűnnek el. Zstd/lz4 esetén a megfelelő opcionális decoder szükséges;
ismeretlen vagy hiányzó decoder explicit hiba.

Az index memóriában csak üzenetlokátorokat, név- és mezőszámlálókat tart;
payloadok az MCAP-ban maradnak. A memóriaigény az üzenetszámmal és a különböző
mezőutak számával nő. Egy közös chunk és legfeljebb nyolc, összesen legfeljebb
1 MiB eredeti JSON-bájtméretű dekódolt üzenet maradhat a working setben;
ez nem RSS-garancia és nem teljes futásnyi payloadlista. A nézetek rendezett
locatorlistát használnak újra, Base64 nélkül; a visszaadott mutable projekciók
függetlenek a belső cache-től. Az első megnyitás teljes scan.

A `Capture.read_session()` egy elemzési futáson belül megosztja a prefix-ellenőrzést.
Nyitáskor és záráskor teljes snapshot-hash készül, közben stat- és payload-hash
ellenőrzés marad. **Verified eredmény csak sikeres context-zárás után publikálható.**
Ez az azonos stat-adatokkal járó gyors átírást is elutasítja. Az önálló olvasás
továbbra is teljes prefix-ellenőrzést kér. A DIAG registry, a feedback és a
simulator analyze ezen a meglévő offline határon használja a sessiont.
A scan és az elemzés nem kerül a control islandre.

A query forrássorrendű. A nézetek sorrendje `(log_time_ns, message_id, source_pointer)`;
a fizikai mérési idő és a publish/log idő külön marad. A forrás file identityje,
snapshot-prefix hash-e és az olvasott payload hash-e védi a lokátorokat. Hozzáfűzés
megengedett, ha az eredeti prefix változatlan: a későbbi bájtok kimaradnak, a
`source_changed_since_snapshot` és `source_size_now` jelzi a változást. Prefix
módosítása, rövidülés vagy filecsere hibát ad; új teljes scope-hoz új megnyitás kell.

A `scan_status=COMPLETE/PARTIAL` a strukturális feldolgozás állapota.
A `verification.status=PASS` a rögzített MCAP snapshot és a biztonságosan olvasható
üzenetek ellenőrzését jelenti; PARTIAL forrásnál sem állít capture-teljességet.
A production `capture_integrity`, az analyzer admission és a replay eredménye
külön kapu. Hiányzó input nem válik nullává, üres eredménnyé vagy sikeres replayvé.
A DIAG producer forráslenyomata a közös MCAP-olvasó teljes csomagját is lefedi.

## Natív replay és bizonyítási határ

Az L2 `mcu_feedback` a friss MCU latest-state külön nézete. Nem következik az
`accepted_sample_indices` listából, mert friss duplicate is szerepelhet benne;
capture külön rögzíti, checkpoint az azonosságellenőrzés szükséges mintáját őrzi.
Az aktív ROS EKF eredménye lezárt `local_odometry`; L3 elfogadja, nem integrálja
újra. Régi hibás capture új kód mellett eltérhet; ezt nem írjuk át MATCH-re.

A typed kerékszervó m/s célja, eredeti `MotionValidity`-je és lease-e a
canonical capture codec része. A duty/servo payload egysége nem cserélhető fel.
Régi duty capture-ben a hiányzó új L9/L10 validity-mező kizárólag az ugyanott
rögzített L8 `motion_validity` értékéből bővül ki; aktuális futásból vagy
faliórából nem pótolható. A korábbi default duty alak változatlan, az eredeti
MCAP/count/skála nem íródik át. Servo capture hiányzó authority-mezője nem
használhatja ezt a duty-kompatibilitást. MATCH a lezárt hostdöntést bizonyítja,
nem a teljes MCU-hurok vagy a fizikai hajtás reprodukcióját.

A Pico-provider `DeviceSample`/`Observation` opcionális `mcu_wheel` mezője az
eredeti MCU-mérést és lezárt időillesztést tárolja; a natív EKF count-anchorja
az MCU-időt és count-identitást is őrzi. Az ARM-cél `arm_zero` jelzője és
`mcu_permit` értéke a recorded feedbackből származik; replay nem pótolhatja
aktuális processzállapotból. A régi capture default/hiányzó mezői elhagyhatók,
de a ténylegesen rögzített MCU-lineage nem. A hostdöntés MATCH-je továbbra
sem PWM-visszajátszás vagy fizikai application-ACK.

A production capture nem csatlakozik közvetlenül a LiDAR-owner raw adatútjára.
Az 50 Hz-es scope a lezárt tick inputot és state-checkpointot tárolja; a natív
V3-replayhez nem szükséges teljes raw scan. `raw_evidence_requested=false`
nem raw-teljességi állítás. A ROS scan/map/costmap és forráskésés a meglévő
Nav2/SLAM observationben látható. A korábbi explicit raw capture-ek codecje
és integrity-ellenőrzése megmarad; receipt nem helyettesít mérési időt.

```bash
python -m v3.replay inspect CAPTURE.mcap
python -m v3.replay replay CAPTURE.mcap --project-root . --output tmp/EGYEDI_REPLAY.json
python -m v3.replay verify-result tmp/EGYEDI_REPLAY.json
```

A [Replayer](../v3/replay.py) a rögzített lezárt input/state/config alapján
futtatja újra a döntést; ROS EKF/SLAM/Nav2/vision nem indul. A legacy V3
folyamatos replayéhez az 50 Hz-es teljes
sensor-debug scope, szükséges checkpoint és integritás előfeltétel. Az 5 Hz-es
régi behavior capture hiányzó inputját az offline olvasó nem pótolja. A kompakt,
lezárt Nav2 velocity-input és annak eredeti személy/mérés/lejárat lineage-e
az 5 Hz-es behavior rekordban is megmarad; ez nem teszi teljes tick-replayvé
a ritkított szenzor nélküli megfigyelést. MATCH nem
független fizikai cél- vagy lokalizációs pontosságbizonyíték.

Az új Motion Core 5 Hz-es flight recorder sora ezen felül
`sample_replay={inputs,state_before,expected}` lezárt határt őriz, és a runtime
az egzakt `CoreConfig` értékét menti. A `state_before.engine_last_context`
közvetlenül az adott eredeti tick előtti kontextus; tick-zero esetén explicit
`null`. A minták közötti rés nem helyettesítő input. A meglévő replayer-belépő
ezeket streamelve, mintánként saját checkpointból és kizárólag memóriabeli
final sinkkel kétszer futtatja. A `R2B4_MOTION_CORE_SAMPLED_REPLAY_V1` eredmény
`continuous_state_comparison=false` scope-ja önálló mintavett döntésekre
vonatkozik; az 5 Hz-es capture `replay_complete` mezője továbbra sem állít
folyamatos legacy tick-replayt. A külön `sample_replay_complete` állítást a
strict reader a tényleges sorokkal, kontextusokkal és számlálókkal veti össze.
A `verify-result` a forrás MCAP hashét/integritását is ellenőrzi, és ugyanazt
a mintavett scope-ot újrafuttatja: pusztán újraaláírt result-checksum nem
igazol kitalált lefedettséget vagy trace-hasht.

Hosszú simulator-capture esetén a meglévő bounded replay ablakokra bont.
A [ReplayBatch](../v3/mcap_replay_bridge.py) egyszer végez strict preflightot,
ablakonként identity/stat-ellenőrzést, záráskor ismét teljes authority-hasht.
A 4096 tick / 128 MiB canonical materializációs korlát változatlan.
A `R2B4_NATIVE_REPLAY_WINDOWS_V1` összesítő checksumot és relatív gyermekhivatkozásokat
tartalmaz. A `verify-result` és `evidence.feedback` ellenőrzi az összes canonical
gyermeket, a capture-hash egyezését és a tényleges teljes ticklefedettséget;
sérült/hiányzó/duplikált gyermek, rés vagy source-eltérés nem verified MATCH.
**`continuous_state_comparison=false`: független checkpoint-szeletek bizonyítéka,
nem ablakhatárokon át folyamatos állapotátviteli bizonyítás.** Ez a scope a
feedbackben is megmarad; nem azonos az egyetlen folyamatos natív replayjel.

A migráció sorrendje: source/caller leltár → közös direct reader és salvage →
fogyasztók/CLI/agent átvezetése → EVI export/index/compiler törlése → bájt-,
nézet-, query-, integritás- és replay-regresszió. A régi bundle-implementációra
írt exporttesztek helyett a közvetlen forrás funkcionális szerződései futnak:
[MCAP tesztek](../tests/packs/deep/test_mcap_evidence.py),
[CLI/DIAG](../tests/packs/feature/test_mcap_evidence_cli.py),
[agent feedback](../tests/packs/feature/test_agent_evidence_feedback.py).
