# MCAP-alapú offline evidence és replay

[Dokumentációs térkép](README.md) · [Flight recorder](FLIGHT_RECORDER_P0.md) · [DIAG](DIAG.md)

Az egyetlen tárolt forrás az eredeti MCAP. A [közös olvasó](../tools/mcap/reader.py)
közvetlenül ebből szolgáltat üzeneteket, diagnosztikai nézeteket és keresést.
Nincs EVI compiler, külön `.evidence` könyvtár, NDJSON-export vagy SQLite-előfeltétel.
Runtime shutdown → capture finalize → sidecar exit → runtime exit; automatikus
offline elemzés továbbra sincs.

```bash
./r mcap                           # inspect latest
./r mcap inspect CAPTURE.mcap
./r mcap verify CAPTURE.mcap
./r mcap query CAPTURE.mcap --tick-id 1505 --layer L11
./r mcap query CAPTURE.mcap --field 'expected.layers.L11.*' --limit 10
./r mcap source-message CAPTURE.mcap msg-000000000001
./r mcap records CAPTURE.mcap --kind metadata
./r diag full CAPTURE.mcap --json
./r diag motion_performance CAPTURE.mcap --json --no-save
python3 -m tools.mcap --help
```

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

## Megőrzött funkciók és adatjelentés

| Korábbi feladat | Közvetlen MCAP-megoldás |
| --- | --- |
| Coverage, integrity és készlet | `Capture.inspect()`, `mcap inspect/verify`, DIAG `evidence_health` |
| Topic, tick, layer, sensor, field és időszűrés | [query](../tools/mcap/query.py); minden array-elem kereshető |
| Normalizált ticks/events/runtime/checkpoints/layers/sensors/LiDAR nézet | `Capture.iter_view()`; eredeti JSON és JSON pointer |
| Eredeti üzenet és lineage | `source_message(message_id)`, byte offset, chunk/nested offset, channel, sequence, log/publish ns, payload size/hash/base64 |
| Schema/channel/metadata, ismeretlen rekord, sérülési tartomány | `mcap records`; az eredeti bájtok az MCAP-ban maradnak |
| DIAG, Atlasz, validáció, tanulás és simulator analyze | Közös `Capture` olvasó; nincs előzetes export |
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
mezőutak számával nő; olvasáskor legfeljebb egy chunk van cache-elve, nincs teljes
futásnyi payloadlista. Az első megnyitás teljes scan; a nézetek később a lokátorok
alapján olvasnak. A scan és az elemzés offline feladat, nem kerül a control islandre.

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

```bash
python -m v3.replay inspect CAPTURE.mcap
python -m v3.replay replay CAPTURE.mcap --project-root . --output tmp/EGYEDI_REPLAY.json
python -m v3.replay verify-result tmp/EGYEDI_REPLAY.json
```

A [Replayer](../v3/replay.py) a rögzített lezárt input/state/config alapján
futtatja újra a V3-at; külső SLAM/Nav2/vision worker nem indul. Az 50 Hz-es teljes
sensor-debug scope, szükséges checkpoint és integritás előfeltétel. Az 5 Hz-es
behavior capture hiányzó inputját az offline olvasó nem pótolja. MATCH nem
független fizikai cél- vagy lokalizációs pontosságbizonyíték.

A migráció sorrendje: source/caller leltár → közös direct reader és salvage →
fogyasztók/CLI/agent átvezetése → EVI export/index/compiler törlése → bájt-,
nézet-, query-, integritás- és replay-regresszió. A régi bundle-implementációra
írt exporttesztek helyett a közvetlen forrás funkcionális szerződései futnak:
[MCAP tesztek](../tests/packs/deep/test_mcap_evidence.py),
[CLI/DIAG](../tests/packs/feature/test_mcap_evidence_cli.py),
[agent feedback](../tests/packs/feature/test_agent_evidence_feedback.py).
