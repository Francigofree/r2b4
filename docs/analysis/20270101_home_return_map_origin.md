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
