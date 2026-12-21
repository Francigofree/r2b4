# M1 — fizikai próbák és célzott javítás, 2026-12-21

**M1 teljesült a harmadik próbán:** a teljes feltételes bejárás → megközelítés →
hallható üdvözlés → hátralévő bejárás → STOP fizikailag végigment.
A felhasználó hallotta a beszédet, sokkal jobbnak látta a mozgást, a szüneteket
főleg a fázisváltásoknál észlelte. Az alábbi korábbi hibák megmaradnak a
javítások mérési előzményeként; az elfogadás scope-ja a harmadik próba.

A `patrol_greet` első, külön engedélyezett fizikai próbája nem teljesítette az
M1-et. A felhasználó végig rossz, szaggatott mozgásminőséget tapasztalt;
üdvözlés nem történt. A robot és a runtime a végén leállt. Újabb fizikai
végrehajtásra ez az eredmény nem jelent engedélyt.

Run: `de52a2eb596b4f0abfb7f118a271d206`, skill source:
`3b099b0bf8c7831f2cb1d21a0969e68f037dee2816b17cc1b09221faa4781ea5`.
Paraméterek: 60 s RC-idő, 10 s ellenőrzés, legfeljebb 30 s megközelítés,
0,20 m/s és 0,70 rad/s felső korlát. Az eredeti mérés:
`runtime/captures/.v3_20261221_192637_9646_capture.mcap.9731.4385318034498.partial`.
A fájlnév partial maradt, de a natív olvasó teljes MCAP-struktúrát és
`sample_replay_complete=true`, 593 mintás végmetaadatot talált. A fájlt nem
írtuk át és nem neveztük át. A helyi részletek: `tmp/m1_live_analysis/`.
Az 593 eredeti lezárt Core-minta canonical replaye **MATCH**, első eltérés
nélkül. Ez mintavett Core-döntéseket ellenőriz, nem a skillt, a ROS-t vagy a
mozgásminőséget; a fizikai próba sikertelen minősítését nem változtatja meg.

Az RC mintegy 30,2 s végrehajtás után friss személyt választott és saját
cancellel FP-re váltott. Az FP mintegy 22 s után TARGET_LOST ágon lezárult;
a maradék 29,8 s RC új missionként elindult. A worker végül
`ROOM_CRUISE_FAILED:REQUESTED_EXECUTION_UNPROVEN` hibával állt le.

| Fizikai fázis | Megőrzött Core-minta | NAV2_STALE | Engedélyezett kimenet | Engedélyváltás |
| --- | ---: | ---: | ---: | ---: |
| Első RC | 177 | 51 | 93 | 29 |
| Kötött FP | 112 | 13 | 86 | 20 |
| Folytatott RC | 182 | 100 | 31 | 24 |

Ez mintavett adat, nem minden tick vagy teljes mozgásminőségi mérés.
A folytatott RC-ben TF_ERROR események is vannak. A Following megőrizte a
`person-20:ab9557d6ca6f7c2c769508b0` kötést; a megőrzött FP-perception mintákban
39 OBSERVED és 26 PREDICTED állapot szerepel. A skill szigorúbb friss
közelségi ellenőrzése és az owner bounded céltartása külön határ.

Az első implementáció előre elindította és végig igényelte mindkét teljes
ROS-stacket; a host-élettartamú `person.state` igénye a motion-runtime után is
megmaradt. Ez az M1 által hozzáadott erőforrás-átfedés és lehetséges terhelési
ok, de az egyetlen fizikai futás nem bizonyítja a staleness okságát.

A célzott javítás képi jelenlétet figyel RC közben. STOP után a resident saját
navigációs igényét elengedi, előkészíti a Followingot, és observerhez kötött
track-demanddel választ friss célt. A találkozás után a saját track- és
Following-igény elengedhető, más fogyasztó igénye megmarad. Az érkezési időt
eredeti mérések fedik le; ismételt poll/predikció nem növeli a bizonyítékot.
A frissességi, watchdog- és motorengedélyezési küszöbök változatlanok.

A szoftveres és 4 Hz kamerás szimulációs ellenőrzés külön eredmény;
az első javítás után a teljes fizikai demonstráció még nem volt igazolt.

## Második próba: folyamatos RC, kimaradt találkozás

Új, külön engedélyezett próba azonos 60 s / 10 s / 30 s kerettel:
`1ccb2847c655457ebbe70236759a98d4`, source
`fec1b39fa29076dc0a582a10d29a514f51a0c5867ff973d36c83723ee0916d3c`.
Eredeti mérés: `runtime/captures/v3_20261221_194743_14711_capture.mcap`.
Mind a 384 eredeti lezárt Core-minta canonical replaye **MATCH**; ez ismét
csak a mintavett Core-döntésekre vonatkozik.
A worker 60 s RC-idő után sikeresen befejeződött és leállt. Öt ellenőrzés
mind GAP; FP és üdvözlés nem indult. A felhasználó a kamera előtt volt, és
**folyamatosnak** látta a bejárást. Ez a bejárás kedvező fizikai eredménye,
az összetett M1-elfogadást nem teljesíti.

A megőrzött, ténylegesen skillhez kézbesített observer-válaszokban emberészlelési
események vannak, de az új `person_present` és `measurement_max_age_ns` mezők
hiányoznak. A 9658 PID-ű vision owner még az első próba előtt töltötte be a
modult; új host/skillworker mellett is a régi API-t szolgálta ki. Az öt válasz
közül egy FRESH, négy STALE volt. Az üres, nulla fogyasztójú ownert azonosság-
és igényellenőrzés után szabályosan leállítottuk; az új példány álló próbája
már mindkét mezőt és friss képeredményeket adta. Helyi részletek:
`tmp/m1_live2_analysis/`.

A skill most a mozgás előtt ellenőrzi a szükséges observer-API-t; eltéréskor
egyértelmű hibával leáll. A periódus pillanatában elavult kép esetén legfeljebb
0,75 s-ot vár friss eredményre, így az ellenőrzés nem ragad a kamera
ütemezésének két eredmény közötti fázisába. A forráskor küszöbe nem változott.
Az új őr és várakozás célzott tesztjeivel 23 skillteszt, a normál kapuban
24 teszt sikeres. A korábbi közös határ release-kapuja 34 teszttel sikeres;
azóta csak a skill és a dokumentáció változott.
Az utolsó kamerajavítással a teljes 4 Hz-es szimuláció is **PASS**, replaye
**MATCH**: `tmp/m1_patrol_greet_camera_guard/run/`. Az audió szimulált.

## Harmadik próba: teljes fizikai demonstráció

Új, külön engedélyezett próba 30 s RC-idővel, 5 s-os ellenőrzéssel,
legfeljebb 30 s megközelítéssel, azonos 0,20 m/s és 0,70 rad/s korlátokkal.
A rövidítés csökkentette a megismételt próbák költségét; a teljes feltételes
fázissor és a hátralévő feladat folytatása megmaradt.
Run: `113fc419e66a44f2aba411147b901653`, source:
`b4ec1b363a479a459a2bfe93d23d5b65b98978e9ebe09b8dd22b347b00dce5d9`.
Eredeti mérés: `runtime/captures/v3_20261221_195516_14711_capture.mcap`;
véglegesített, sample-complete, 491 mintás capture. A canonical replay
**MATCH** mind a 491 eredeti lezárt Core-mintán, eltérés nélkül. Ez a mintavett
Core-döntésekre vonatkozik. A helyi részletek: `tmp/m1_live3_analysis/`,
workereredmény: `tmp/m1_live3_status.json`.

A worker **SUCCEEDED**, hibamentes eredménnyel:

- PATROL: 5,1027 s, egy friss PERSON ellenőrzés.
- APPROACH: ugyanahhoz az epochhoz kötött `person-1` cél, REACHED; a STOP
  utáni új mérés 1,5586 m és −0,0280 rad, 163 ms-mal újabb a STOP-bizonyítéknál.
- GREET: PLAYED; a felhasználó megerősítette a hallhatóságot.
- RESUME: új RC-mission, hátralévő 24,8973 s; összesen 30 s RC-idő.
- Végül STOP, tiltott motorengedély és két nulla kimenet; a resident lezárult.
  Following/Nav2/SLAM saját fogyasztólistája üres, manual demand nincs;
  a kamera OFF, fogyasztószáma nulla.

| Aktív fázis | Megőrzött Core-minta | Engedélyezett kimenet | Megállási ok a többi mintában |
| --- | ---: | ---: | --- |
| Első RC | 25 | 25 | — |
| Kötött FP | 30 | 28 | 2 LOCALIZATION_HOLD |
| Folytatott RC | 126 | 108 | 17 LOCALIZATION_HOLD, 1 PENDING |

Ez 5 Hz-es mintavétel, nem minden tick vagy teljes mozgásminőségi mérés.
A behavior-időbélyegekből a PATROL vége és az FP execution-kezdete között
12,673 s, az FP vége és a folytatott RC kezdete között 33,505 s telt el.
Ezek a STOP/cleanup, a fázisonkénti ROS-előkészítés és a második váltásban a
beszéd idejét is tartalmazzák. A felhasználó szerint a mozgás sokkal jobb lett
az első futáshoz képest, a szünetek főleg a fázisváltásoknál voltak.

Az M1 elfogadási feltétele a rövidített fizikai próbán teljesült. A váltási
késleltetés és a rövid aktív lokalizációs HOLD-ok megmaradó minőségi korlátok;
a 240 s / 30 s alapérték fizikailag nincs külön bizonyítva. Ebből nem indul
általános mozgásoptimalizálási vagy infrastruktúra-program.
