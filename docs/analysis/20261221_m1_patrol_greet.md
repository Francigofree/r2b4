# M1 — első fizikai próba és célzott javítás, 2026-12-21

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
a javítás utáni fizikai mozgásminőség és hallható üdvözlés még nyitott.
