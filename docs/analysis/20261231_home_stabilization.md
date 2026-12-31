# HOME stabilizálás — motormentes szeletlezárás, 2026-12-31

[HOME roadmap](../HOME_KEPESSEGEK.md) · [Előző fejlesztés](20261230_home_hri.md)

Két célzott javítás és a hozzájuk tartozó regresszió rendezve. Új refaktor,
runtime-/voice-indítás vagy fizikai mozgás nem történt. A felhasználó december
31-i utasítása szerint az eredetileg kért élő sorozatot nem futtattuk le.
A szoftveres szelet lezárt; a javítások utáni fizikai stabilitás és H1
**NOT PROVEN**. A korábbi GOLDEN funkcionális elfogadás és mérési verdict változatlan.

## Eredeti futások és bizonyítási határ

| Eredeti MCAP, 2026-12-30 | Rögzített eredmény | Capture complete |
| --- | --- | --- |
| [19:45](../../runtime/captures/v3_20261230_194519_2118_capture.mcap) | `home_life` FAILED / `LIFE_OBJECT_INSPECTION_UNPROVEN`; két RC-feladatváltás és befejezett cirkálás is látszik | false |
| [19:50](../../runtime/captures/v3_20261230_195008_2118_capture.mcap) | RC-feladatváltás, utána tárgymegközelítés kiválasztása; ebben az artifactban nincs skill-terminális rekord | true |
| [19:56](../../runtime/captures/v3_20261230_195613_2118_capture.mcap) | Két `navigate_object` COMPLETED / `arrival_verified=true`, majd `PLACE_LOCALIZATION_INVALIDATED:PLACE_MAP_SCOPE_UNAVAILABLE`; skill-terminális rekord nincs | false |
| [20:21](../../runtime/captures/v3_20261230_202156_3077_capture.mcap) | RC `REQUESTED_EXECUTION_UNPROVEN`, majd tárgymozgási map-scope-vesztés; HOME FAILED / `LIFE_BLOCKED_OUTCOME_UNPROVEN` | false |
| [20:24](../../runtime/captures/v3_20261230_202410_3077_capture.mcap) | Két RC-feladatváltás, majd tárgymozgási map-scope-vesztés; HOME FAILED / `LIFE_BLOCKED_OUTCOME_UNPROVEN` | true |
| [20:26](../../runtime/captures/v3_20261230_202623_3077_capture.mcap) | RC-indítás ACK nélkül, HOME FAILED / `LIFE_BLOCKED_OUTCOME_UNPROVEN` | true |

Mind a hat MCAP strukturálisan COMPLETE. A három `complete=false` oka public
runtime eseményvesztés (`PUBLIC_RUNTIME_EVENT_SEQUENCE_GAP`,
`PUBLIC_RUNTIME_PRODUCER_LOSS`), nem sérült MCAP. Hiányzó terminális rekordból
nem következik teljes futássiker. A két igazolt odaérés sem teljes H1-látogatás:
az újraészlelés, tartós megjegyzés és az opcionális hang külön eredmény.

SHA-256, a táblázat sorrendjében:

```text
ee7f67da9985ec8e49f32305028ba8fad625e57352550292bf85c0f2e807a1d2
8eb95c8cd669c55a48cb804c1305db0c3c4bcf44f13639072aedb2f07863feec
83bf0a195f8e6a9aa2c19e658c68439ca695ec5eddfc0db1f76ae34eb3e4c501
daa6ae6901136313bb784468173c7496c5172da0279bac3154c13a35944723d6
a017a605f53c7daf01a927b9c68f8f068e4e7105fc7679b7ee22b277d8e91fee
0d8b2bedfde8ac9eda9f43580d90dfc9f3443b16347b22c19dfa5e79d33968dc
```

## Forrásban azonosított hibák és javítás

**Eltérő megfigyelési és lezárási feltétel.** Az
[observe_objects](../../robot_skills/observe_objects.py) korábban az `after_ns`
utáni képet a tényleges kora nélkül visszaadhatta. A
[BrainCore.life_environment](../../r2b4_orchestration/brain_core.py) eközben
csak friss képből vagy friss range-ből fogadott vizsgálati evidence-t, a
`complete_life_activity` pedig a későbbi lezáráskor újra 500 ms-on belüli
receiptet követelt. A [life_execution.activity](../../r2b4_orchestration/life_execution.py)
a saját részskill és a párhuzamos közlés végét is bevárja.

A 19:45-ös futás utolsó általános vizsgálatának kiválasztása
`1612549961119 ns` (`msg-000000015527`). Az elfogadott kép eredeti ideje
`1616427951000 ns`, a snapshoté `1616891007009 ns`: elfogadáskor a kép
463 ms-os. A worker `1620114557789 ns`-nál hibával fejeződött be
(`msg-000000016019`); az addig megőrzött vizsgálati snapshot már 3,224 s-os.
Ez a már megtörtént vizsgálat tényét nem teszi semmissé.

A részskill most a forrásidő szerinti kép-/range-frissességet is ellenőrzi.
A Brain friss képi evidence-t fogad el, az elfogadott eredményt `activity_id`-hoz
köti, és az adott activity befejezéséig történeti eredményként tartja meg.
Régi kép vagy másik activity evidence-e nem ad sikeres lezárást. A HOME eredeti
céljának újraészlelési és memóriafeltételei, illetve minden új mozgás saját friss
admissionje megmarad.

**Lemezes élő státuszcsatorna.** A
[Nav2StatusWriter](../../r2b4_orchestration/status_writer.py) írási faliórája a
19:45-ös capture-ben legfeljebb 12,073 s, a 20:26-osban 8,143 s volt. Utóbbi
`msg-000000001457` rekordja 127 submitból 62 írást és 65 felülírt pending
snapshotot őriz. A ROS lifecycle poll ugyanitt legfeljebb 60,2 ms-os szünetet
jelzett: a státuszfájlkimenet és a ROS readiness eltérő út.

A korábbi producer- és fogyasztói út a `runtime/*/bridge_status.json` fájlokat
használta, miközben a [SpatialService](../../r2b4_orchestration/spatial_service.py)
500 ms-on belüli kontextust és felügyelt SLAM-státuszt követel. A 20:24-es
`msg-000000002934` tárgyhelye `MAP_LOCALIZATION_REQUIRED / STALE`, majd a
[behavior owner](../../r2b4_orchestration/behavior_system.py) helyesen lezárta a
mozgást map-scope-hiánnyal (`msg-000000002942`).

A [Nav2 launcher](../../tools/nav2_planner.py), [SLAM launcher](../../tools/slam_toolbox.py),
[capture sampler](../../r2b4_navigation/diagnostics.py) és
[térképnézet](../../tools/r2b4_terkep.py) most a
[meglévő privát tmpfs](../../v3/live_io_paths.py) közös, 0600-as státuszfájljait
használja. A production bridge-ek továbbra is ugyanazt a writer-ownert használják;
az aktív konfiguráció a `conf/vezerles.json` `runtime.nav2_navigation` és SLAM
provider útja. A régi lemezes snapshotok nem válnak live fallbackké.

Az írási falióra nem választja szét a device-I/O-t és az ütemezési várakozást;
SD-hardverhibát nem bizonyít. A konkrét RC ACK-hiány és a korábbi
`NO_LIVE_RUNTIME_STATUS` minden belső késleltetési oka sem ismert. A javítás a
bizonyított lemezes státuszfüggést szünteti meg; teljes fizikai gyökéroklezárást
és mért stabilitásjavulást nem állít.

## Motormentes ellenőrzés és lezárás

- A HOME/SDK/worker, célmegközelítési, voice-függetlenségi és ROS-státusz kör
  korábbi futásában 79 eset PASS, négy státuszútvonal-fixture hiba volt.
  Ezek javítva: a friss célzott státusz-/capture-/megfigyelési kör **35/35 PASS**.
- A vizsgálati regresszió kibővítve: régi kép visszautasítása, frissen
  elfogadott eredmény megőrzése és activitycsere utáni elutasítás: **4/4 PASS**.
- A 19:45-ös utolsó általános vizsgálat **69 eredeti snapshotján** végzett szűk
  újraszámítás megőrzi az eredeti elfogadott kép- és snapshotidőt, és sikeresen
  lezárja ugyanazt a vizsgálatot a worker eredeti terminális idejénél.
  Ez a megváltozott admission/eredményhatár újraszámítása, nem MATCH a régi
  hibával, nem teljes eseménycoverage, és nem cél-, ROS-, hang- vagy fizikai replay.
- `./r test`: **24/24 PASS**; `./r test release`: **34/34 PASS**.

A szelethez új általános audit vagy refaktor nem szükséges. A következő fizikai
elfogadási pont a külön engedélyezett RC 60 s HRI nélkül, HOME 300 s HRI nélkül,
majd HOME 300 s HRI-vel sorozat, az eredeti MCAP-okból értékelve. Ezek most
**NOT PROVEN**. A slice lezárása nem minősíti át a korábbi sikertelen futásokat.
