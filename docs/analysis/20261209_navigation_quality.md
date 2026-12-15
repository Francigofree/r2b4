# Navigációs minőség a decentralizált rendszeren — 2026-12-09

## Megőrzött referencia

A felhasználó által szépnek, az elvárt minőséghez közelinek ítélt RPP-futás:
`./r rc 60 c full c 10 --json`.
Eredeti capture: `runtime/captures/v3_20261209_211115_6795_capture.mcap`.
SHA-256: `de13f5d4b8129d3a64daa19eb70a99ae340b33c6ccb37a647a129661322e9b08`.
Forrás/config: `710b4c1`. A teljes tracked forrásarchívum, natív controller-hash,
metrikák és az eredeti MCAP hardlinkje a
[referenciakönyvtárban](../../runtime/captures/references/20261209_rpp60/manifest.json)
marad. Nincs új commit/tag vagy második mérési adatmásolat.

A későbbi contextual BT-recovery és 104-es opcionális célcsere **nem** része
ennek a referenciaállapotnak. A végrehajtási ablak
`[1440055779744,1500055779744]` ns. COMPLETED / REQUESTED_DURATION_REACHED,
integrity PASS, teljes a kért 10 Hz-en; nem exact tick-replay input.

| Élő 60 s | MPPI előtte | RPP referencia |
| --- | ---: | ---: |
| Kvalifikált lokális pózpálya | 5,230 m | 16,753 m |
| Pálya / kért idő | 0,0872 m/s | 0,2792 m/s |
| Állás, `abs(v)<0,02`, `abs(w)<0,1` | 14,374 s | 2,704 s |
| Forgás, `abs(v)<0,03`, `abs(w)>=0,15` | 22,666 s | 12,401 s |
| Elért / lezárt coverage-cél | 2 / 5 | 4 / 5 |
| Kiválasztott, még aktív céllal együtt | 6 | 6 |
| MCU missing-edge epoch | 19 | 0 |
| Natív body raster, 0,1 m cella | 2,13 m² | 3,52 m² |
| Lokális centerline, 0,25 m cella | 26 | 51 |

Az MPPI capture: `runtime/captures/v3_20261209_210002_4382_capture.mcap`,
SHA-256 `e9666a4161d52cb565fdbf9888ef3ae9408d8a20132ec40ea1070a93e92fc181`.
A kezdőhely és az útvonal eltért: ez két élő futás összevetése, nem kontrollált
azonos pályás A/B. A távolság eredeti, folytonos, azonos generationű L3
GOOD/DEGRADED pózpárok húrösszege, legfeljebb 0,5 s mintaközzel; nem független
chassis-ground-truth. A két lefedési mérce külön frame-ben és felbontáson mér.

## Felhasználó által elfogadott 120 s-os golden futás

`./r rc 120 c full c 10 --json`,
`runtime/captures/v3_20261209_212906_9283_capture.mcap`.
SHA-256: `c8b3fbf6f0d2be932dedcdefcf78d5df5f78e2ba627efc2143410553b4ffd96c`.
Végrehajtási ablak: `[2509210956482,2629210956482]` ns.
COMPLETED / REQUESTED_DURATION_REACHED; capture integrity PASS és sample complete;
runtime STOPPED. Felhasználó: „gyönyörű mozgás és viselkedés. zárd le golden futásként.”
Ezután nem indult további fizikai próba vagy navigációs kódváltoztatás.

Megőrzés: [golden manifest](../../runtime/captures/references/20261209_rpp120_golden/manifest.json).
Eredeti MCAP hardlink, a `710b4c1` forrásarchívum és az **indítás előtt** mentett
patch együtt adja a mért forrásállapotot. A YAML, BT, bridge és diagnosztika
hash-e a futás után is egyezik az indítás előttivel. A natív controller artifact
hash-e külön szerepel; nincs új commit/push az agenttől. A felhasználó közben
`6977429`-re frissítette a repositoryt; a korábbi source binding ezért nem a
lezáráskori HEAD-re hivatkozik.

| Metrika | Golden 120 s |
| --- | ---: |
| Kvalifikált L3 lokális pálya | 25,256 m |
| Pálya / kért idő | 0,21047 m/s |
| Kvalifikált minták közti lefedett idő | 119,879 s |
| Állás, a fenti egységes küszöbökkel | 15,800 s / 13,17% |
| Leghosszabb álló epizód | 6,300 s |
| Forgás | 34,429 s / 28,69% |
| Lokális centerline, 0,25 m | 72 cella |
| Natív globális body raster, 0,1 m | 4,50 m² / 450 cella |
| Coverage-célok | 5 elért, 7 sikertelen/cserélt, 1 aktív |
| MCU missing-edge | 12 külön epoch, automatikusan helyreálltak |
| Lokális quality | 1185/1200 minta mindhárom tengelyen GOOD |
| Minimális mintavett LiDAR body clearance | 0,142 m |
| Nav2 scan-age maximum | 390,8 ms; 600 ms felett 0 |

A hosszabb golden futás átlagsebessége és állásaránya gyengébb a 60 s-os
referenciánál. A felhasználói fizikai elfogadás mindkettőt értékes referenciává
teszi; nem állítunk minden metrikára monoton javulást vagy teljes szobai lefedést.

A 104-es hibák mögött 143 külön, eredeti timestampes RPP collision WARN látszik.
Hat opcionális cél végül 104-gyel zárult; a következő kiválasztott cél első
megfigyelése 0,219 / 0,152 / 0,212 / 0,341 / 0,247 / 0,350 s múlva jött.
Ez a natív eredmény → 5 Hz-es célmegfigyelés késleltetése, nem fizikai
mozgásindulási mérés. Ezek a hibák nem indítottak újabb custom spin/reverse
sorozatot ugyanarra a célra. Egy `207 / TIMEOUT` viszont a meglévő bounded
recoveryt használta: egy spin, majd 0,256 m transzláció és 0,290 m csökkenő
path-remaining igazolta a helyreállást; később 208-ra ez a cél is lecserélődött.
Az ütközés-előrejelzés igazolt; a fizikai akadály, lokális/globális costmap
eltérés és RPP-saroklevágás közötti első geometriai hibahatár nincs bizonyítva.

A golden HOLD-jai a döntési eseményekből:

| Kezdés / folytatás | Idő | Közvetlen ok |
| --- | ---: | --- |
| 72,680 → 73,720 s | 1,040 s | Relatív intervallum 1,505 s-os, heading DEGRADED; új sequence 811 → 834 |
| 78,380 → 78,640 s | 0,260 s | Relatív intervallum 1,514 s-os, heading DEGRADED; új sequence 868 → 884 |
| 108,280 → 108,320 s | 0,040 s | IMU-forráskor 125,7 ms, a heading 125 ms-os GOOD-határa felett |

Összesen 1,340 s, globális quality GOOD és folytonos, generation 0-s lokális
póz mellett. A mission folytatódott. A relatív eredmények hiányának producer /
consumer eredete továbbra sem különíthető el ebből a behavior capture-ből.
Az első missing-edge előtt az új célra fordulás kis, irányt váltó kerékcéljai
látszanak (például ±0,0126 és ±0,0169 m/s); ez előzmény, nem teljes fizikai
gyökérok-bizonyítás. Nem változott a hajtás, a fault-küszöb vagy a recovery lease.

A canonical STOP és runtime shutdown sikeres. A mintavett végső nulla a
behavior deadline után 0,981 s-nál látszik, utána 10 nulla minta / 0,822 s.
Ez nem egzakt határidős fékezés- vagy fizikai kifutás-minősítés. Az összesítő
`tmp/nav_quality_20261209/live_rpp120_{analysis,quality,supplement,decisions}.json`
adatai a golden könyvtárban is megmaradnak.

## Source-first változás

Az MPPI kis parancsai ismételten közel nulla kerékcélokat kértek. Az első
missing-edge előtt például `omega=-0,00633` rad/s → körülbelül ±0,001125 m/s.
Az aktív Pico kerékminimum nulla, így az egyedi MPPI wheel critic korai
visszatérése mellett ez az optimizer számára nem költség. Az alsó hajtás
átírása helyett a telepített, karbantartott natív RPP követi a Smac2D útját.

Production: `tools/nav2_planner.py` → `conf/nav2_planner.yaml` → natív
`RegulatedPurePursuitController`; `v3/nav2_navigation_bridge.py` az atomi
goal checker / sebességparamétereket adja át. Az RPP görbén `omega=v*curvature`
parancsot képez, ezért a ROS-edge szükség esetén közös szorzóval csökkenti a
két komponenst a mission/platform limitekig. Az ellenőrzött ív megmarad;
nincs erősítés, új timestamp vagy saját path tracker.

Az L9–L12, a Pico firmware, a motor- és encoderconfig változatlan.
Hivatalos források: [RPP konfiguráció](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/controller_plugins/configuring_regulated_pp/),
[RPP 1.3.13 forrás](https://github.com/ros-navigation/navigation2/blob/1.3.13/nav2_regulated_pure_pursuit_controller/src/regulated_pure_pursuit_controller.cpp).

## Sikertelen megközelítés és ismételt recovery

A referencia 2. coverage-célja natív `208 / NO_VALID_PATH` eredménnyel lezárult;
a meglévő opcionális célcsere új szektort választott. A 6. cél viszont három
`104 / PATIENCE_EXCEEDED` után ugyanarra a célra tért vissza. Spin, majd 0,25 m
reverse natív success történt; ez nem vált navigációs sikerré, a translation /
path-progress ellenőrzés helyesen külön maradt. A mérés végén detour futott.

Első 104: `1489254796657` ns. Cél és robot **azonos globális frame-ben**:
`[5,231058;1,856007;-0,666827]`, illetve
`[4,707993;2,393579;-0,468902]`; távolság 0,750 m, relatív bearing −0,330 rad.
A lokális `[4,7314;1,8934;−0,6419]` póz nem vonható ki a globális célból.
A reverse/spin footprint érvényessége nem bizonyítja az RPP követési ívét.
A capture csak a végső patience ERROR-t őrizte; az eredeti NoValidControl
okának WARN-szintjét a passzív diagnosztika eddig eldobta.

A meglévő, legfeljebb 16 elemű controller-ring most az ütközés/TF/NoValidControl
WARN-okat is megőrzi; a rutin rate warning kimarad. Nincs új megfigyelési
authority vagy blokkoló log. A natív BT egy contextual costmap clear/retryt
enged a planner/controller hibákra, az upstream maintained tree mintájára.
Az opcionális COVERAGE a retry után 104/105/208 esetén 60 s-ra sikertelennek
jelöli a cél környezetét, és másikat választ. A kihagyás nem érkezési siker.
A kötelező NAVIGATE és más recovery ágak megmaradnak.

Forrás: [ControllerServer NoValidControl és patience kezelés](https://github.com/ros-navigation/navigation2/blob/1.3.13/nav2_controller/src/controller_server.cpp),
[natív contextual recovery tree](https://github.com/ros-navigation/navigation2/blob/1.3.13/nav2_bt_navigator/behavior_trees/navigate_to_pose_w_replanning_and_recovery.xml).

## Egyszeri lokalizációs HOLD

A `v3.navigation_decision` események szerint tick 2018, 28,079995 s:
`NAV2_LOCALIZATION_HOLD`; tick 2055, 28,819989 s: ismét `NAV2_ACTIVE`.
A mért döntési szünet 0,740 s. A kerék/IMU/LiDAR friss, a globális quality GOOD,
a póz folytonos, generation 0; nincs slip vagy pose-jump. A lokális relatív
intervallum utolsó elfogadott sequence-e 376 maradt, majd 397-re ugrott.
Az intervallum életkora átlépte az 1,5 s-os határt, így heading DEGRADED és
lokális translation DEGRADED lett. A navigációs acceptance ezért nullát kért.
Új elfogadott intervallummal ugyanaz a mission önállóan folytatódott.

Ez bizonyítja a közvetlen HOLD-okot. A mintavett behavior capture nem tartja
meg az összes nyers regisztrációs eredményt, ezért a producer elutasítás és
a consumer pose-history bracket hiánya ebből nem választható szét bizonyosan.
Nincs freshness-/quality-küszöblazítás vagy safety-bypass.

## Szimulátor és szoftveres validáció

A meglévő simulator három forrás-hibája javult: a wall-time ROS-predikció csak
a saját idejét elért plant tickbe jut; a natív SLAM session/generation bekerül
a posteriorba; a relatív intervallum megvárja a lokális history végpontját.
A capture a virtuális STOP után 30 s-ig ürülhet; productionban 3 s marad.

`tmp/nav_quality_20261209/baseline_bracket`: MPPI, 60 s, PASS, 11,295 m,
51 truth centerline cella; teljes 3169 tick checkpoint-ablakos replay MATCH.
`rpp_final`: RPP és contextual BT, 60 s, PASS, 14,722 m, 67 truth cella,
minimum modellezett body clearance 0,232 m. Ez a capture teljes 50 Hz-es,
exact replayje ezen a forrásállapoton még nincs meg.

A korábbi `rpp_candidate` 15,276 m / 65 cella eredménye mellett a SLAM bridge
shutdown timeoutja miatt FAIL maradt; nem elfogadott siker. Egyes korai sim
futásokban az infrastruktúra-hiba megakadályozta a mozgást vagy a capture
lezárását; ezek sem navigációs negatív/pozitív összehasonlítások.

Gate: 24 PASS. RPP/source és simulator célzott release: 113 PASS;
contextual recovery célzott release: 83 PASS. A WARN-diagnosztika után gate
24 PASS, diagnostics release 48 PASS. A valódi, motormentes natív Nav2 probe
PASS: fixed goal, dinamikus akadálykerülés, EXPLORE, heartbeat STOP; minimum
akadálytávolság 0,326 m, 0 irrealis kerékparancs. Artifact:
`tmp/nav_quality_20261209/rpp_native_probe/summary.json`.

## Történeti összehasonlítás és határok

A [Pico előtti szimulált referencia](20261115_amr_room_cruise.md) 20,289 m és
82 centerline cella / 60 s volt, korai célpreemptálással. A mai 14,722 m / 67
cella ezt nem múlja felül abszolút szimulált lefedésben. A régi élő MCAP-ok
nincsenek helyben; a történeti jelentések eltérő ablakot, időt és metrikát
használnak. A minden dimenzióban azonos vagy jobb történeti AMR-minőség
szigorú állítása ezért nem bizonyított. A friss élő javulás és a felhasználói
fizikai megfigyelés külön, közvetlen evidence.

A hosszú távú drift, független fizikai sebesség/pálya, dinamikus akadály-STOP
és kifutás, valamint egyező indulóállapotú CPU/RSS A/B nem ebből következik.
