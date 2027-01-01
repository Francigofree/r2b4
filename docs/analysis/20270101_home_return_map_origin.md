# HOME: visszatérés SLAM-térképi kezdőpózhoz — 2027-01-01

[Aktív roadmap](../HOME_KEPESSEGEK.md) ·
[02:14-es előzmény](20270101_home_runs.md#javítás-utáni-teljes-munkaablak-hang-nélkül)

A felhasználó engedélyezte az élő próbát. A 02:14-es eredeti MCAP és a már
elkészült elemzés szűk visszatérési határát használtuk újra; az eredeti
capture-ök változatlanok. Nem készült új motor-, navigációs vagy térkép-owner.

## Eredeti hiba és új rövid próba

A 02:14-es `3d7f0d2ec6ae4a33a603b244f3dd2609` futás 300 s-os munkát,
egy tartós széklátogatást és hang nélküli helyi riportot adott, majd
`NAV2_FAILED` hibára futott. Az eredeti visszatérési missionhez nincs részletes
action-result. A korábbi cirkálás TF-/collision-/path-hibái nem annak bizonyított
okai. Ez a konkrét régi belső hibakód továbbra is **NOT PROVEN**.

A meglévő Nav2Telemetry most nyolc terminális action-eredményt őriz, saját
idővel, eredeti mission-/goal-/child-azonossággal, action-generációval, nyers
ROS-státusszal, hibakóddal, legfeljebb 192 karakteres üzenettel és külön
cancel-kérés ténnyel. A kötés dispatchkor rögzül: a késői cancel-result nem
veheti át a következő mission identitását. Ez a meglévő passzív státusz-/MCAP-útra
kerül; új retry vagy mozgásjog nem keletkezik. A nem EXPLORE navigáció hibája is
megjelenik a már meglévő `navigation_errors` nézetben.

Az új 60 s-os, hang nélküli próba:

- Run: `8e5f2c1f1c0845d5a01be3151ae15e69`.
- [Eredeti MCAP](../../runtime/captures/v3_20270101_023506_24726_capture.mcap).
- [Forráskivonat](../../tmp/home_return_20270101_followup/live_diagnostic/boundaries.json).
- Három ownerrel igazolt tárgylátogatás; a visszatérési Nav2-action
  `status=4 / code=0`, saját missionnel (`msg-000000008809`).
- A HOME külön végpóz-ellenőrzése `GOAL_ORIGIN_ARRIVAL_TOLERANCE_NOT_MET`
  hibát adott (`msg-000000008832`); saját runtime cleanup után nem futott tovább.

A kezdőpóz helyi x/y értéke nulla. A return dispatchénél a helyi origó
térképi képe `(0,075; 0,245)` m, az érkezésnél a map→odom eltolás már
`(-0,022; 0,537)` m volt. A Nav2 a dispatchkor rögzített térképi célt érte el,
miközben a helyi végpóz `(0,053; -0,328)` m lett, körülbelül 33 cm-re a helyi
origótól. Forrás: `msg-000000006355`, `msg-000000008822`. Ez becsült pózokból
kimutatott referenciakülönbség, nem független fizikai távolságmérés.

## Javított működés

A HOME H0 a meglévő GoalOrigint explicit SLAM-térképi x/y/yaw pózzal rögzíti.
A generikus véges goalok lokális alapértelmezése megmarad. A HOME originje
runtime-, boot-, odometria-generáció-, map-ID-, gráfrevízió- és SLAM-bridge-
generációhoz kötött. Capture és dispatch minősített globális pózt és friss
Spatial-kontextust kíván; hiányzó globális kontextusnál a H0 az eredeti bounded
readiness ablakban vár, munkakezdés nélkül.

A visszatérés közvetlenül a rögzített térképi célt küldi a canonical úton,
és ugyanebben a frame-ben vizsgálja a friss végpózt. A SLAM normál térképbővítése
azonos sessionben megengedett; a null gráfrevízió továbbra sem mentett térkép.
Térkép-/revízió-/sessioncsere hibát ad. Átmeneti globális LOST és natív HOLD
nem törli az azonos scope-ú célt, de dispatch és érkezés újra minősítést kíván.
A tolerancia változatlanul 0,2 m / 15°. Toleranciahibánál a behavior a mért
eltérést is visszaadja `arrival_verified=false` mellett. STOP, fault, cancel,
lejárt lezárási keret és ownerhalál nem indít visszatérést.

## Motormentes ellenőrzés

- 61 PASS: Nav2-telemetria, eredeti MCAP-ba jutó action-result,
  guidance lineage/frissesség és bounded sensor-HOLD regresszió.
- 41 PASS: origin, LVL2/LVL3 SDK/socket/worker és H0-readiness ellenőrzés.
- A végső érkezési ellenőrzés változatán 9 PASS: ugyanazon térképi cél
  odometriai drift mellett, hibás távolság/yaw, átmeneti globális HOLD,
  runtime-/map-/SLAM-session-váltás és fault.
- A H0 státuszrés utáni friss map-kontextus-várás és a readiness regresszió
  végső változata 5 PASS. Az eredeti lokális státuszrés-fixture e bővítés előtt
  kimutatta a túl korai globális capture-t; a production H0 várása javítva.
- `./r test`: 24 PASS. `./r test release`: 34 PASS.

A kontrollált szoftveres eredmények nem fizikai elfogadás. A 02:14-es és az új
rövid futás teljes HOME-eredménye **FAIL** marad. A térképi origin javításának
teljes munkafázisú élő eredménye az alábbi folytatásban szerepel.

## Első teljes munkafázis térképi origóval

Run `a04f37b23abf4513b0dbcbb7d7576800`,
[02:43-as eredeti MCAP](../../runtime/captures/v3_20270101_024322_28453_capture.mcap),
601525516 byte, SHA-256
`eba5bac20b0ce0e06e5bf79b0573d2e4e8f2407afc4242aabf4cf92b4397d7fe`.
[Mozzanatsor](../../tmp/home_return_20270101_followup/live_map_origin_300/activity/activity.html) ·
[forráskivonat](../../tmp/home_return_20270101_followup/live_map_origin_300/review.json).

A munkafázis 300,374 s után lezárult, három ownerrel igazolt látogatással
(`msg-000000027405`). A return már a rögzített globális kezdőpózt küldte:
`(-2,67e-08; -1,74e-05; -0,00304)`; az exponenciális argv-átadás korábbi
javítása működött (`msg-000000027726`). A visszatérés azonban **FAIL**:
négy belső actiont a bridge cancelje zárt le, `status=5`, 102/0/102/0 kóddal.
Ezek a cancel-resultok nem sikeres vagy önálló natív abortok.
A végső behavior `NAV2_FAILED` (`msg-000000029553`), saját runtime leállt.

A [megőrzött terminális Nav2-státusz](../../tmp/home_return_20270101_followup/live_map_origin_300/nav2_status.json)
konkrétan `sensor_hold: episodes=4, resumes=3, exhausted=true` értéket ad.
Ez a változatlan bounded sensor-HOLD negyedik megszakítása; a meglévő budget
nem emelkedett. A mintavett visszatérési natív okokból 85
`NAV2_LOCALIZATION_HOLD`, 12 ACTIVE, 4 PENDING és 7 STALE; ez mintaszám,
nem natív idejű arány. A döntési inputok helyi replayje **MATCH, 30 döntés**;
readiness, ROS, MCU és fizika nem része ennek a replaynek.

A [terminális SLAM-státusz](../../tmp/home_return_20270101_followup/live_map_origin_300/slam_status.json)
779 visszaadott és 235 méréskor miatt elutasított pózt tartalmaz. Az utolsó
64-es ablak mérés→befogadás mediánja 547 ms, p95-e 859 ms; a scan-publikáció→
pózküldés mediánja 396 ms. A késői időzítési probléma megmaradt. A térképi
origó javítása e futásban nem kapott sikeres végpóz-bizonyítékot.

A capture strukturálisan COMPLETE, 1668 tickmintával; 871 kumulatív public
eseményvesztés jelzett. A folytonos, hiánytalan eseménylánc továbbra sem igazolt.

## A késői SLAM/TF-hiány célzott beállítása

A meglévő SLAM Toolbox natív `minimum_time_interval` paramétere 0,28-ról
0,45 s-ra nőtt. Az upstream
[shouldProcessScan](https://github.com/SteveMacenski/slam_toolbox/blob/jazzy/src/slam_toolbox_common.cpp#L704)
a túl sűrű scaneket illesztés előtt kihagyja; ez a terhelés és a gráfnövekedés
csökkentésének kísérlete, nem megmért CPU-gyökérok bizonyítása.
Az upstream [TF-publikáció](https://github.com/SteveMacenski/slam_toolbox/blob/jazzy/src/slam_toolbox_common.cpp#L452)
eredeti scan-időhöz adott horizontja 0,9 s lett, hogy az új scan-időközt,
a forráskort, az illesztést és a publikációs ciklust lefedje.
`restamp_tf=false`, az eredeti globális mérés 500 ms-os befogadási határa,
a natív szenzor-/guidance-lejárat és a három folytatásos HOLD-keret megmaradt.

A HOLD állapota és kimerülésének külön diagnosztikai oka most közvetlenül a
meglévő Nav2 MCAP-observation része is, az action-result mellett.
Az új beállítás célzott SLAM/TF-regressziója 44 PASS; a végső diagnosztikai
ellenőrzés 15 PASS, `./r test` 24 PASS, `./r test release` 34 PASS.

## Teljes próba a natív SLAM/TF-beállítással

Run `3aaa8436a8f2418e9275111b503929e4`,
[02:52-es MCAP](../../runtime/captures/v3_20270101_025203_35326_capture.mcap),
632680299 byte, SHA-256
`181e024c6c02284310a9bf627b6bbf4e5187ddc8fb79e2be9bc779232bb2e123`.
[Mozzanatsor](../../tmp/home_return_20270101_followup/live_slam_schedule_300/activity/activity.html) ·
[forráskivonat](../../tmp/home_return_20270101_followup/live_slam_schedule_300/review.json).

A munkafázis 300,474 s és három tartós látogatás. Az eredeti helyi választási
határ replayje az akkori forrással **MATCH, 26 döntés**. Az új SLAM/TF-paraméter
nem adott teljes H4-sikert: a return első két actionje cancel, a harmadik
`status=6 / code=105`, natív `Failed to make progress`. A HOLD-keret ekkor
nem merült ki (`episodes=2, resumes=2, exhausted=false`). A visszatérés
228 rögzített natív mintájából 205 lokalizációs HOLD, 21 ACTIVE és 2 PENDING.
Ez a forráshoz kötött HOLD/progress-hiba, nem bizonyított fizikai akadály.

Az utolsó visszatérési mintán a térképi origótól mért távolság 0,640 m
(`msg-000000030933`). A felhasználó megerősítette: a robot a kezdőhely felé
mozgott, a pálya szabad volt, és 65–70 cm-rel előtte állt meg. A funkcionális
H4-eredmény ezért **FAIL**; hazaérkezés nincs igazolva. A saját runtime leállt.

A SLAM végső számlálója 620 visszaadott, 121 méréskor miatt elutasított póz;
a záró 64-es ablak mediánja 520 ms, p95-e 743 ms. A késői befogadási probléma
megmaradt. A két különböző fizikai futásból nem következik önálló CPU- vagy
paraméterhatás bizonyítása. A capture strukturálisan COMPLETE, 1826 tickmintával,
2039 kumulatív public eseményvesztéssel; a teljes eseménylánc nem igazolt.

## A munkafázis tárgyfigyelési igényének elengedése

A source szerint a közös worker tárgyfigyelője eddig csak a visszatérés utáni
`finally` ágban állt le. Így a lezárási navigáció alatt is fenntartotta a saját
kamera-/Following-igényét, holott az aktuális H4 csak helyi riportot és
térképi visszatérést használ. Ez konkrét, szükségtelen számítási igény;
a korábbi SLAM-késés kizárólagos CPU-gyökérokát nem bizonyítja.

A közös LIFE-worker most a canonical munkafázis-STOP után, a riport és return
előtt canceli és lezárja a saját observer-sessionjét. A meglévő owner a saját
lease elengedése után aszinkron állíthatja le a már fölösleges szolgáltatást;
a worker nem vár a teljes folyamat-teardownra. Más fogyasztó igénye megmarad.
A későbbi emberhez vitt beszámoló külön személymegfigyelést igényel majd.

A production SDK/worker regresszió külön megfigyelő mellett igazolja, hogy a
return dispatchénél csak az idegen session él, az a skill után is lekérdezhető,
és a HOME nem nyitja újra a sajátját. Ezzel együtt STOP és odometriai drift:
3 PASS; `./r test` 24 PASS, `./r test release` 34 PASS.

A javítás utáni 300 s-ra kért próba (`001b6c6e480a404098d3809bb3b2dd0d`,
[03:02-es MCAP](../../runtime/captures/v3_20270101_030220_42991_capture.mcap))
egy tartós látogatás után, megközelítéskor `LIFE_BLOCKED_OUTCOME_UNPROVEN`
hibával megszakadt. Teljes invokációja 153,925 s, `LIFE_WINDOW_ENDED` és return
nem történt; a runtime leállt. Ez a konkrét futás **FAIL**, az observer korábbi
elengedésének fizikai hatásáról nem ad eredményt. A választási replay az aktuális
forrással **MATCH, 26 döntés**. A BLOCKED bizonyítékhiány pontos belső oka ebből
a szűk kivonatból nem állítható; a kapu változatlanul elutasította az eredményt.

## Sikeres rövid visszatérés a végső változattal

Run `c90a2902508e43b5b0bcb289cc218197`,
[03:05-ös eredeti MCAP](../../runtime/captures/v3_20270101_030535_42991_capture.mcap),
159532257 byte, SHA-256
`05eec6878ab40f30b062c64ae6cd46576771e1e206d7477356a9a02ccf9fbce7`.
[Mozzanatsor](../../tmp/home_return_20270101_followup/live_release_60/activity/activity.html) ·
[forráskivonat](../../tmp/home_return_20270101_followup/live_release_60/review.json) ·
[terminális skilleredmény](../../tmp/home_return_20270101_followup/live_release_60/result.json).

A hang nélküli munkafázis 60,221 s után, két tartós látogatással (`tv`, `chair`
detektorcímke) ért véget (`msg-000000006104`). A visszatérés az eredeti
SLAM-térképi kezdőpózt kapta, ugyanazzal a runtime-/map-/SLAM-/odometriakötéssel
(`msg-000000006194`). Natív action-eredménye `status=4 / code=0`, cancel nélkül
(`msg-000000008450`). A host friss végpóz-ellenőrzése
`arrival_verified=true`, **0,04739 m / 0,01989 rad (1,14°)** eltérést adott
(`msg-000000008489`). Ez becsült térképi póz, nem független centiméteres mérés.

A felhasználó külön megerősítette, hogy a robot ténylegesen visszaért ennek a
futásnak az induló helyére és irányába: **„Igen, visszaért.”** A skill
`SUCCEEDED / CLOSED`, scope-ja `H0_H1_H3_H4_RETURN`; a saját runtime leállt.
**A rövid H4 fizikai próba PASS.** Beszéd ebben a körben nem volt engedélyezve;
emberhez vitt beszámoló és teljes 300 s-os lezárás nem volt a próba része.

A visszatérés előtt a Following státusza STOPPED lett
([kiegészítő státuszpillanatkép](../../tmp/home_return_20270101_followup/live_release_60/following_during_return.json),
`5246885083574 ns`); a navigáció a saját igényével végigfutott. A Nav2 záró
HOLD-számlálói: 0 epizód, 0 folytatás, nincs kimerülés. A SLAM 197 visszaadott
pózt és üres rejection-oklistát adott; az utolsó 64 mérés mérési időtől
elfogadásig tartó késése medián 180 ms, p95 230 ms, maximum 432 ms.
Ez a rövid futás eredménye; a hosszú futás késői SLAM-késésének megszűnését
és az observer elengedésének önálló teljesítményhatását nem bizonyítja.

A rögzített, lezárt helyi választási határ replayje az aktuális forrással
**MATCH, 16 döntés**; ez nem ROS-/MCU-/fizikai replay. Az MCAP strukturálisan
COMPLETE, 487 natív tickmintával, dekódolási hiba nélkül. A public producer
1083 kumulatív elveszett eseményt jelzett, és a mozzanatsor hiányos
intervallumokat is jelöl; teljes, veszteségmentes eseményláncot nem állítunk.
A fenti kezdőpóz-, ablakvég-, return-action- és végpóz-események a forrásban
közvetlenül jelen vannak. A HYPERACTIVE production-worker két konfigurációs
regressziója is PASS maradt.

## Következő konkrét határ

A végső változat teljes, 300 s-os HOME-lezárása **NOT PROVEN**. A 03:02-es
`LIFE_BLOCKED_OUTCOME_UNPROVEN` megközelítési határ eredeti evidence-ét kell
szűken követni; hiányzó eredmény nem minősíthető teljesített látogatássá.
Ezt követi az ugyanazon végső változattal végigfutó hosszú munkafázis és H4
fizikai ellenőrzése. A H1-M teljes kikapcsolás utáni tárgy-visszakeresése,
a H2 emberi találkozás és az emberhez vitt beszámoló külön nyitott HOME-cél.
