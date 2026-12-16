# RC futás, golden-összevetés és két szűk javítás — 2026-12-15

## Forrás és bizonyítási határ

Vizsgált eredeti mérés:
`runtime/captures/v3_20261215_232438_10824_capture.mcap`, SHA-256
`ee764d1179c4ea1a207887fa8a8fa4ec6bc6f058fb674b9948e15b1bcbb9a42a`.
Teljes 50 Hz-es capture, 3634 tick, integrity/sample/replay complete.
A canonical replay és a `verify-result` sikeres: **MATCH**. Ez a lezárt
hostdöntések reprodukciója, nem a ROS/Nav2 vagy a fizikai hajtás újrafuttatása.

A golden az elfogadott
`runtime/captures/references/20261209_rpp120_golden/capture.mcap`, SHA-256
`c8b3fbf6f0d2be932dedcdefcf78d5df5f78e2ba627efc2143410553b4ffd96c`.
Mindkét eredeti MCAP-ból ugyanazzal a meglévő `McapReader`-rel, azonos
folytonossági és sebességküszöbökkel újraszámoltuk a mérőszámokat. Az eredeti
MCAP-k változatlanok. Ideiglenes számítások és validáció:
`tmp/rc_quality_20261215/`; ez nem új production infrastruktúra.

Végrehajtási ablak: RC `[1014135050121,1074135050121]` ns, golden
`[2509210956482,2629210956482]` ns. Startup és shutdown nincs a 60/120 s-ban.
Az RC 50 Hz-es, a golden 10 Hz-es mintavétel; az epizódhatárok pontossága eltér.
A távolság folytonos, azonos frame/generationű, GOOD/DEGRADED L3 lokális
pózpárok húrösszege, maximum 0,5 s mintaközzel. Nem független chassis-ground-truth.

## Mérvadó minőségi különbség

| Metrika | Vizsgált RC, 60 s | Golden, 120 s |
| --- | ---: | ---: |
| Kvalifikált L3 lokális út | 14,482 m | 25,256 m |
| Út / kért idő | 0,24136 m/s | 0,21047 m/s |
| Lefedett kvalifikált mintaidő | 59,980 s | 119,879 s |
| Állás: abs(v)<0,02 és abs(w)<0,1 | 2,440 s / 4,07% | 15,800 s / 13,17% |
| Leghosszabb álló epizód | 1,059 s | 6,300 s |
| Forgás: abs(v)<0,03 és abs(w)>=0,15 | 19,767 s / 32,94% | 34,429 s / 28,69% |
| Forgás / út | 1,365 s/m | 1,363 s/m |
| Coverage a végrehajtási ablak utolsó observationjében | 4 elért, 1 sikertelen, 1 aktív | 5 elért, 7 sikertelen, 1 aktív |
| Body raster, 0,1 m | 4,68 m² | 4,50 m² |
| Missing-edge külön epoch | 1 | 12 |
| Mindhárom lokalizációs tengely GOOD | 2987/2991 | 1185/1200 |

Nincs bizonyított általános minőségromlás a goldenhez képest. A haladás
14,68%-kal gyorsabb, kevesebb az állás, a méterre jutó forgás gyakorlatilag
azonos. A forgási időarány 4,25 százalékponttal nagyobb; önmagában nem
regresszió. A külön megőrzött 60 s-os referencia 16,753 m-éhez képest az út
13,56%-kal rövidebb, a forgás 12,401 s helyett 19,767 s. Eltérő kezdőhely,
útvonal és célnehézség miatt egyik összevetés sem kontrollált A/B.
Az eltérő térképen mért body raster nem azonos szobai lefedés vagy pontosság.

Az aktív forrás/config a golden alsó hajtásútját és natív Smac2D/RPP-jét
használja. `controller_goal_parameters()` EXPLORE esetén már pi yaw-toleranciát
ad; a több forgást nem igazolja egy feltételezett kötelező végső célorientáció.
Az upstream [RPP](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/controller_plugins/configuring_regulated_pp/)
megtartandó; a mérés nem indokol új saját path trackert vagy algoritmuscserét.

## Egyértelmű hibák és elhatárolt tünetek

**1. A végrehajtási határidő után új mozgás indulhatott.** A behavior a
60 s letelte után újra `navigation ACTIVE` + `safety ALLOW` állapotot várt,
ha volt a startupot is lefedő 90 s-os session-watchdog. Tick 3596-nál,
a határidő után 0,740 s-mal már a 7. child goal látható, és tick 3596–3599
között négy pozitív L12-engedélyű kerékcél ment ki; az utolsó 0,801 s-mal
a határidő után. Ez időkorlát-kezelési hiba, nem pusztán késői naplózás.

Source-first: `BehaviorSystem.step()` → `PublicRobotRuntime` /
`BrainCore` hostléptetés → `RobotInterface` → canonical command ingress.
`interface_cli._run_timed_motion()` a 60 s-hoz 30 s admission-keretet ad;
ez nem lehet már megkezdett végrehajtás hosszabbítása. L12 és Pico a
kapott parancsot helyesen engedélyezte; a hiba a host lifecycle-ownernél van.

**2. A jobb kerék countja hajtás közben megállt.** 53,300–53,420 s között
a jobb count 392554 maradt, a mintavett tényleges kimenet kb. +9,3–9,7% volt,
miközben a bal count tovább változott. Tick 3232-nél a jobb utolsó él kora
149,008 ms. Tick 3233 / 53,441 s: `R2_MISSING_EDGE`, epoch 131, mindkét
kimenet nulla. A kis cél ±0,005886 m/s-ig csökkent. Egy count 0,143581 mm,
így ennél a célnál az elméleti élköz kb. 24,4 ms; a 150 ms-os védelem
nem magyarázható pusztán countkvantálással. A fault előtti nem nulla
kimenet cáfolja a „csak nulla kimenetet figyelt a watchdog” magyarázatot.
Mechanikai megtorpanás, encoderjel és a nagyon kis sebességű szabályozás
közötti gyökérok ebből nem választható szét. Az USB-owner megmaradt,
automatikus recovery történt. Nincs bizonyíték hibás watchdogra.

**3. Rövid LiDAR-frissességhiány.** Tick 994 / 8,582 s:
`LIDAR_STALE` → `CRITICAL_DEVICE_DEGRADED`, 20 ms STOP. A lezárt scan
kora 266,1 ms lett a 250 ms-os határ felett; a következő tickben új,
892 pontos scan érkezett. A leállás helyes fail-closed reakció. Az elvesző
scan/boundary és a szállítás késése közötti gyökérok nem bizonyított.

**4. Rövid relatív lokalizációs adathiány.** Tick 1719–1722,
23,120–23,200 s: 80 ms `NAV2_LOCALIZATION_HOLD`. Az előző elfogadott
scan–scan intervallum vége 21,604 s, kora 1,516 s. A 310–318-as új
relative sample-ek mind átmentek L2-n és L3-on; utánuk 23,200 s-ig nincs
új relative sample a lezárt inputban. A 332-es azonnal elfogadódott.
Ez a konkrét eset nem consumer history-bracket elutasítás. A producer,
matcher elutasítása és szállítás között további evidence szükséges.

**Nav2:** az egész felvételben 50 collision WARN és két `104 /
PATIENCE_EXCEEDED` esemény látszik; a második 104 már a 60 s-os határ után.
A 60 s ablak utolsó observationjében még 38 collision és egy 104 szerepel.
A natív contextual retry utáni opcionális célcsere működik, custom recovery
nem indult. A collision WARN ütközés-előrejelzés, nem bizonyított fizikai
ütközés vagy hibás akadály. Nem indokolható új recovery-sorozat vagy safety-lazítás.

## Javítási terv és végrehajtás

A [decentralizációs terv](../DECENTRALIZACIO.md) szerint a hiba saját
ownerénél javul, az alsó stabil hajtás és a natív navigáció megmarad.

1. **Elkészült:** a végrehajtási deadline-nál megszűnik a watchdogon belüli
   újabb ALLOW-ra várás. Igazolt aktuális végrehajtásnál COMPLETED, végső
   HOLD-nál FAILED / `REQUESTED_EXECUTION_UNPROVEN`; mindkettő canonical STOP.
   A startup-admission és a korábbi HOLD-ból folytatás megmarad. A javítás
   nem minősíti sikernek a nem igazolt végállapotot.
2. **Célzott regresszió:** végső lokalizációs HOLD, NAV2_PENDING és ACTIVE
   melletti actuation revocation a határidőnél megáll; későbbi friss ALLOW
   nem indítja újra ugyanazt a behavior-t. Idegen mission továbbra is preemptál,
   sikertelen STOP továbbra sem lesz COMPLETED.
3. **Élő iteráció:** engedélyezett `./r rc 60 c full c 50 --json`,
   frissen újratöltött hosttal, offline CPU-terhelés nélkül; utána az eredeti
   MCAP közvetlen elemzése, canonical replay és STOP/határidő-ellenőrzés.
4. **Csak további bizonyíték után:** ismétlődő missing-edge-nél a meglévő
   Pico/encoder eszközök és fizikai megfigyelés válassza szét a jel- és
   mozgáshibát; relative/LiDAR-kimaradásnál a meglévő producer státusz és
   timing az első út. Nincs új broker, központi recovery vagy kitalált
   mechanikai minimum. A safety/freshness/lease küszöbök nem változtak.

## Validáció

- Célzott behavior pack: **47 passed**.
- `./r test`: **24 passed**.
- `./r test release`: **34 passed**; a host command/lifecycle-határ miatt indokolt.
- Eredeti capture: canonical replay **MATCH**, `verify-result` sikeres.
- A teljes DIAG futást az élő próba előtt megszakítottuk, hogy ne terhelje a
  robotot; nem állítunk befejezett full DIAG-ot. Az eredmények a közvetlen,
  eredeti MCAP-elemzésből és a verified replayből származnak.

## Első élő iteráció: határidőjavítás

Parancs: `./r rc 60 c full c 50 --json`. A host a javított kódot frissen
töltötte be; a futás előtt és után ellenőrzött source/config hash-ek azonosak.
Új eredeti capture:
`runtime/captures/v3_20261215_234305_13844_capture.mcap`, SHA-256
`5c11f9481a1ba8d25774e7fd99988e7bc05e2311d8b2e4b509925afc77351663`.
3544 tick, teljes 50 Hz, integrity/sample/replay PASS, ingress drop 0.
Végrehajtási ablak `[2121204312402,2181204312402]` ns.
**COMPLETED / REQUESTED_DURATION_REACHED**, runtime **STOPPED**.
A teljes canonical L1–L12 replay **MATCH**, `verify-result` sikeres,
terminális STOP, nincs fault vagy writer failure.

| Metrika | Eredeti RC 60 s | Javítás utáni RC 60 s |
| --- | ---: | ---: |
| Kvalifikált L3 lokális út | 14,482 m | 16,598 m |
| Út / kért idő | 0,24136 m/s | 0,27663 m/s |
| Állás | 2,440 s | 3,622 s |
| Forgás | 19,767 s | 14,756 s |
| Coverage | 4 elért, 1 sikertelen, 1 aktív | 4 elért, 1 sikertelen, 1 aktív |
| Missing-edge epoch | 1 | 0 |
| Lokalizációs HOLD | 80 ms | 0 |
| Kritikus device-degraded STOP | 20 ms | 0 |
| Mindhárom lokalizációs tengely GOOD | 2987/2991 | 2996/2996 |

Az út +14,61%, a forgásidő −25,35%, az állásidő viszont +1,182 s. Ezek
az új útvonal tényei, nem a host határidőjavításának igazolt kinematikai
hatásai. A body raster 3,42 m²-re csökkent; az út és a terület nem ugyanaz
a minőségi mérce. A külön 60 s-os referencia 16,753 m-ét az új futás
0,93%-on belül megközelíti, de ez továbbra sem azonos pályás A/B.

A behavior befejezési állapotideje a deadline után **63,0 ms**.
Az utolsó pozitív L12 tick +56,7 ms, az első nulla L12 tick +76,4 ms;
utána 39 rögzített nulla minta. A feedbackben az első nulla MCU-kimenet
eredeti capture-ideje +93,7 ms; a host ezt +137,5 ms-nál látta. **Nem
indult új child goal a határidő után.** Ez host/MCU-kimeneti bizonyíték,
nem független fizikai kifutásmérés vagy egzakt 60,000 s-os fékezési garancia.
A sikeres live a normál befejezést gyakorolta; a végső HOLD-ág korrekcióját
a célzott regressziós esetek bizonyítják. Nem állítunk élő HOLD-fault injectiont.

### Új iterációban elkülönített maradék

Tick 1188–1196 / 13,636–13,796 s: kilenc `NAV2_STALE` tick,
kb. **180 ms**. A Nav2-guidance scanideje 586,8–746,9 ms-os volt,
miközben a lezárt fizikai LiDAR-kor 91,4–193,7 ms, health OK maradt.
Az első tickben már csak 13,2 ms maradt az eredeti engedélyből, ami nem
fedi le a következő servo-döntést; később lejárt vagy explicit STALE
guidance jött. L6 helyesen tiltott, nem fiatalította a forrásidőt.

A meglévő ROS-observationben a scan callback timestampje több mint fél
másodpercig ugyanaz maradt, majd újra frissült. A hiány a fizikai latest
scan és a Nav2 által látott `/r2b4/slam/scan` között szűkült; nem globális
lokalizációvesztés vagy MCU-hiba. A mintavett SLAM-státusz nem különíti el
biztosan a deskew/pose-bracket elutasítást, a producer küldését és a ROS
szállítási hiányt. Következő célzott vizsgálat: a meglévő
`NativeLidarPort._poll_once()` → SLAM socket/bridge → ROS scan callback
út idő- és bracket-evidence-e. Nem indult újabb fizikai próba pusztán
e hipotézis alapján; threshold és authority nem változott.

Az új futásban 67 natív collision WARN és egy 104-es opcionális célhiba
látszik. A célcsere működik; a collision-geometria gyökéroka továbbra sem
bizonyított. Az eredeti missing-edge és LiDAR/relative kimaradások nem
ismétlődtek, de ettől még nem tekinthetők gyökérok szerint kijavítottnak.
Nincs új firmware, encoderkalibráció, saját controller vagy recovery-owner.
Az `UNPROVEN` a meglévő TaskGraphban nem újrapróbálható CONTRACT_FAILURE,
így a végső HOLD miatti FAILED nem teremt automatikus mozgás-retryt.

## Második iteráció: relatív scan éhezésének javítása

A további source-first vizsgálat külön hibalehetőséget reprodukált.
`NativeLidarPort._poll_once()` minden próbához a driver pillanatnyi latest
scanjét választotta. Ha egy scan végpontjához későn érkezett a heading,
az új scan érkezése eltüntette az előző, még friss és addigra már bracketelt
jelöltet. Ismétlődő ilyen időrend mellett a relatív matcher nem kapott
bemenetet. Ez a production pumpot futtató determinisztikus regresszióban
a módosítás előtt **queue.Empty** hibával reprodukálódott. Nem bizonyítja,
hogy az eredeti MCAP minden relative-kimaradásának ez volt a gyökérok.

A meglévő SLAM geometry út `pending_geometry` megoldásával azonos szűk
mintát kapott a relatív matcher: egy immutable fizikai scan várhat a
headingre az eredeti midpointból mért, változatlan input/result-budgetig.
A raw safety közben mindig az új latest scanből frissül. Az átadott
scanazonosító és mérési idő változatlan; régi és új eredmény időrendje nem
fordulhat meg. Lejárat/elfogyasztás/új driver-generation vagy stop/restart
eldobja a pendinget. Nincs új sor, broker, algoritmus, extrapoláció vagy
control oldali raw payload.

Production wiring: hardware runtime → process LiDAR owner → meglévő
`NativeLidarPort` pump → bounded relative matcher → lezárt input → L3.
A `process_lidar_port` külön SLAM geometry-pending útja változatlan;
ez a javítás nem minősíti megoldottnak az első live ROS scan-kimaradását.

A célzott kiválasztás régi SE(2) fixture-ek elavult raw-capture queue
argumentumát is feltárta: hat eset rossz paramétereltolással futott a már
capture-független production owneren. A fixture a jelenlegi signature-t
használja, és az eredeti immutable raw/safety értéket ellenőrzi a megszűnt
megfigyelési queue helyett. Production capture-függőség nem került vissza.

Validáció: **68 célzott LiDAR-teszt passed**, `./r test` **24 passed**,
`./r test release` **34 passed**. A második élő ellenőrzés ugyanazt a
`./r rc 60 c full c 50 --json` canonical utat használja a végső source-szal.

A második élő capture:
`runtime/captures/v3_20261215_235146_15097_capture.mcap`, SHA-256
`da6fb351f6c51c49234b7fdc8dc57d17db3a337eb997daeadeee96f249c20fd8`.
COMPLETED, runtime STOPPED, integrity PASS, teljes canonical replay és
`verify-result` **MATCH/PASS**. Hatvan másodpercben 12,623 m, 0,21039 m/s,
öt elért coverage-cél, nulla sikertelen/cserélt cél és egy aktív cél;
6,800 s állás, 20,200 s pivot, minden lokalizációs minta GOOD.
Nincs MCU-fault vagy lokalizációs HOLD. Két NAV2_STALE tick és egy
20 ms-os LIDAR_STALE maradt. Ez az új útvonal nem bizonyít általános
sebességnövekedést vagy a szenzorhibák megszűnését.

A behavior befejezési állapotideje itt a deadline után **1,443 s** volt.
A kijavított ALLOW-váró ág mellett tehát további host-léptetési késés
is lehetséges. A production `PublicRobotRuntime.poll()` szinkron
állapotmentést/fsync-et és evidence-flush-t is végez a következő behavior
léptetés előtt; a konkrét live késés és az egyes I/O-k oksági szétválasztása
nincs megmérve. Ezt nem minősítjük szigorú határidős leállításnak.
Új storage framework vagy spekulatív I/O-refaktor nem készült.

A felhasználó 2026-12-16-i pontosítása alapján a folytatás elsődleges célja
a harmonikus mozgás: több ív, egyenletesebb sebesség, kevesebb megtorpanás
és csak geometriailag indokolt pivot, megtartott navigációs eredményességgel.
Ennek RPP/RC-paraméteres kísérletei külön dátumozott elemzésbe kerülnek.
