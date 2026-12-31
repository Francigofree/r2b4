# LVL0–LVL3 / HOME — 2026-12-31

A hierarchia és a következő fejlesztések egyetlen terve a
[HOME-roadmap](../HOME_KEPESSEGEK.md#lvl0lvl3-skillhierarchia-és-felelősségi-szerződés).
Ez a lap a konkrét ellenőrzés és élő próbák evidence-e; nem új roadmap.

## Megvalósított működés és szoftveres ellenőrzés

A védett katalógus 23 LVL0 műveletet, 12 LVL1 eljárást, 2 LVL2 feladatot
(`visit_object`, a megőrzött `patrol_greet`) és 2 LVL3 LIFE-skillt publikál.
A `uses` közvetlen, lefelé vezető kapcsolat, nem grant vagy scheduler.
A HOME és a direkt/nested SDK-s `visit_object` ugyanazt a Brain-goalt,
planner-receptet és közös végrehajtót használja. Az execution-/activity-identity
megakadályozza, hogy régi eredmény az új objective-ot zárja vagy indítsa.

Normál HOME-ablakvég után helyi World-riport és bounded teljes-pózos visszatérés
van. A host ellenőrzi a lezárási határidőt, a natív behavior/watchdog csak a
maradék keretet kapja. Az origin a Brainé; a worker nem küldhet koordinátát.
Új runtime/frame/generáció, hibás friss végpóz és STOP nem válik sikeres hazatéréssé.
H2 és az emberhez vitt H4-beszámoló nincs implementálva.

Célzott SDK/socket/worker ellenőrzés: direkt és nested tárgylátogatás, pontos
példányválasztás, sikertelen objective utáni explicit új kérés, késői régi
abort/complete elutasítása, hibás távolság/irány/scope, ablakvégi STOP és host
lezárási határidő. A HYPERACTIVE-regresszió egy valódi frissességi versenyt
jelzett: az új képhez még az inspect előtti range tartozhatott. A célzott
`observe_objects(target_id=...)` ezt kivárja; a host bizonyítási kapuja nem lazult.

Alapkapu: **24/24 PASS**. Release: **34/34 PASS**, a live-fix után is.
A részletes fejlesztői logok a `tmp/skill_hierarchy_20261231/` alatt vannak;
az egyes futások eltérő source-állapotot és részben átfedő eseteket fednek,
tesztszámuk nem összegezhető új fizikai bizonyítékká.

## Élő RC — 60 s

- Run: `891fbd4544294110a69350951b460084`.
- Eredeti capture: [18:19:27](../../runtime/captures/v3_20261231_181927_11432_capture.mcap).
- Owner-eredmény: `SUCCEEDED / REQUESTED_DURATION_REACHED`; a két owneri idő
  között 60,160 s. Saját mozgási runtime leállt.
- A mintavett L12-ben 274 enabled, 99 disabled állapot; 23
  `CRITICAL_DEVICE_DEGRADED`, 22 `ACTUATION_REVOKED`, 54 `NOT_ACTIVE`.
  A megvizsgált végszakaszbeli Pico-feedback `STOP_LATCHED / MISSING_EDGE`,
  nulla kimenettel. Az 5 Hz minták nem natív gyorsdinamikai bizonyítékok.
- Humán visszajelzés: szépen, folyamatosan cirkált és haladt.
  A program véges végrehajtása igazolt, hibamentes teljes fizikai RC-minősítés
  ebből nem következik.

## Élő HOME — hang nélkül

- Run: `d7824549429841aeb35c8f88e0ba6795`.
- Eredeti capture: [18:22:02](../../runtime/captures/v3_20261231_182202_11432_capture.mcap).
- H0/readiness/origin után cirkálás, majd egy `toilet` címkéjű tárgy térképi
  megközelítése. A detektor címkéje nem humán tárgyazonosítás.
- 78 s teljes idő után `FAILED / LIFE_BLOCKED_OUTCOME_UNPROVEN`.
  Az eredeti behavior: `navigate_object / OBJECT_ARRIVAL_TOLERANCE_NOT_MET`.
  Látogatás és hazatérés nem teljesült; saját runtime leállt. **H1: FAIL.**
- Humán visszajelzés: a cirkálás után valahová navigált, majd megállt.
- Konkrét source-hiba: a BLOCKED-ellenőrzés a behavior térképi célazonosítóját
  az eredeti kameratrackkel hasonlította össze; helyesen a dispatch-elt
  `activity.parameters.entity_id` az ellenőrzési alap. A minősített toleranciahiba
  most név szerint engedett BLOCKED kísérlet, friss canonical STOP/generáció és
  új mérés mellett; nem teljesített látogatás. Az ismeretlen/stale póz továbbra
  is végleges hiba. A hibás irány/távolság SDK/worker esetei ezt ellenőrzik.
- A capture egy natív COMPLETE mintájában a rögzített célpóz és a globális póz
  közti eltérés kb. 7 cm / 4,6°. Ez a natív célpózra érkezés, nem az aktuális
  tárgytávolság és tárgyirány független igazolása. A tárgyhely időközben változott;
  ebből nem állítható a behavior pontos ellenőrzési pillanatának eltérése.

## Élő HOME — első hangos kör

- Run: `b93f1b70ce3245ec814e7f6499c8d319`.
- Eredeti capture: [18:27:47](../../runtime/captures/v3_20261231_182747_14863_capture.mcap).
- 192 s után `FAILED / LIFE_SAFETY_STOP:ACTUATION_REVOKED`.
  Az eredeti behavior `NAV2_FAILED`; nincs igazolt látogatás vagy hazatérés.
  Saját runtime leállt. **H1: FAIL.**
- Source-ok: a behavior a FAILED állapotot már a saját canonical STOP-jának
  befejezése előtt publikálta. A következő Brain-readiness még a régi navigáció
  HOLD/revocation állapotát olvashatta. A terminális eredmény publikálása most
  COMPLETED és FAILED esetben is megvárja a saját STOP-ot. Cancel továbbra is
  felülírja a késői eredményt; STOP-hiba nem változhat sikerre.

## Életszerű megközelítés — módosított működési feltétel

A névleges cél 1 m / tárgy felé néző yaw; a funkcionális nézőpont friss natív
pózból 0,7–1,6 m és legfeljebb 35° irányeltérés. Meglévő jó nézőpontnál nem
indul új pozitív navigáció; menet közben canonical STOP-pal korábban végezhet.
A már bekövetkezett natív navigációs hibát nem írja felül a közelség.
A geometriai/safety/freshness kapuk változatlanok. Stale vagy érvénytelen póz
nem bizonyít nézőpontot.

Az inspect legalább 1,2 s megfigyelést ad. A Brain csak az inspect kezdete
utáni kép- és rangemérésből fogad el újraészlelést. A meglévő ObjectMemory
egyértelmű landmark-asszociációja új tracket is köthet a célhoz, legfeljebb
0,6 m landmark-változás és azonos forrásgenerációk/odometriaepoch mellett.
Hiányzó újraészlelés UNCONFIRMED kísérlet, megnevezés és sikeres látogatási
megjegyzés nélkül; a munkafázis folytatódhat.

A célzott új esetek: már megfelelő nézőpontból nulla navigációs parancs;
azonos landmarkhoz kötött új trackből sikeres látogatás; rossz nézőpontból
BLOCKED, hiányzó észlelésből UNCONFIRMED, érvénytelen pózból hiba; siker és
NO_PATH terminális publikálása csak canonical STOP után, cancel elsőbbséggel.
Ezek szoftveres eredmények; a következő fizikai kör külön értékelendő.

## Élő HOME — életszerű nézőpont, hanggal

- Run: `84699a8d2b41499f863831ea9efc0883`.
- Eredeti capture: [18:43:54](../../runtime/captures/v3_20261231_184354_20605_capture.mcap).
- Az owner 3 teljesített és 3 PLAYED-del megnevezett látogatást rögzített:
  2 szék, 1 tévé detektorcímkével; egy korábbi tévé-kísérlet UNCONFIRMED maradt.
  A különböző trackek fizikai tárgypéldányainak azonosságát ez önmagában nem bizonyítja.
- Mért sikeres megközelítések: kb. 1,59 m / 0,85°, 1,24 m / −25,08°
  (már megfelelő nézőpont, új navigáció nélkül), 1,57 m / −3,47°.
  Egy kb. 1,58 m-es megközelítés után nem sikerült az újraészlelés, ezért
  abból nem lett látogatás. Az értékek ownermérések, nem független geodézia.
- Humán visszajelzés: szépen megy, felismer és navigál, mondja a tárgyneveket,
  sikeres célba érés is történt, eddig messze a legszebb futás, a végén beszámolt.
  A megközelítési logika minősége a felhasználó szerint még nem elég jó.
- A munkafázis 300 s; a teljes kérés 345 s után FAILED:
  `GOAL_ORIGIN_INVALIDATED:GOAL_ORIGIN_SAFETY_STOP:ACTUATION_REVOKED`.
  A visszatérés elindult, de nem igazolt. Saját runtime leállt.
  **H1 funkcionális szelet: sikeres látogatások és humán megerősítés;
  teljes HOME/visszatérés: FAIL.**
- A menet közbeni origin-ellenőrzés most kizárólag a friss, minősített
  runtime/frame/generáció/epoch és pose-folytonosság azonosságát ellenőrzi;
  a mozgás indítása továbbra is az eredeti readiness-kaput használja.
  Natív HOLD alatt nincs új pozitív kérés; a meglévő kimeneti kapu és az
  abszolút behavior-határidő él. A célzott SDK-esetekben a rövid NAV2_PENDING
  HOLD után visszatérhet; valódi fault/scope-váltás/hibás végpóz nem siker.
- Public evidence állapot: 1662 jelzett drop, INCOMPLETE. A capture-ben
  megmaradt események vizsgálhatók; teljes mozzanatsor nem állítható.

## Vizsgálható viselkedés

Az új `r mcap activity` a meglévő MCAP Scannerrel, offline készít HTML+JSON
nézetet; a robot vezérlését és a nyers forrást nem módosítja. Választás,
szándék, cél, behavior/mission-kötés, terminális ok, inspektrészlet és beszéd
külön látszik. Minden esemény eredeti message-id/idő/hash alapján visszakereshető.
Mintavett pálya és natív HOLD/safety-váltások segítik a megközelítés vizsgálatát;
ez nem független fizikai minősítés. A hiányzó kezdés/lezárás, event-loss,
kapcsolhatatlan esemény, frame-váltás és exportkorlát jelzett.

A futás nézete 49 activityt tartalmaz; ez a sok cirkálás/újratervezés is
vizsgálhatóvá válik, nem csak a három sikeres látogatás. A változatlan
behavior-id ismételt Brain-kötése megszűnt; a kötés felelőssége és a valódi
átmenetek megmaradtak. A rögzítés passzív, telítődéskor továbbra is adatot veszít.

## Élő HOME — rövid visszatérési próba, eszköz-HOLD

- Run: `1ee7be3f67654855a9d09cb9109c1f9e`, 90 s munkakeret / 90 s visszatérési keret.
- Eredeti capture: [19:00:00](../../runtime/captures/v3_20261231_190000_30891_capture.mcap).
- Humán észlelés: a skill látszólag a legelején megállt. Az owner valóban nem
  igazolt érdemi cirkálást: `REQUESTED_EXECUTION_UNPROVEN`, majd
  `LIFE_SAFETY_STOP:CRITICAL_DEVICE_DEGRADED`; 100 s után FAILED, runtime leállt.
  Nincs tárgylátogatás vagy visszatérés; ez a kör a visszatérési javítást
  fizikailag nem próbálta ki. **Visszatérés: NOT PROVEN.**
- A mintavett L12-ben 320 CRITICAL_DEVICE_DEGRADED, 69 NOT_ACTIVE,
  1 CRITICAL_DEVICE_UNKNOWN, 22 ACTUATION_REVOKED és 6 ALLOW állapot volt.
  Ez nem bizonyít teljesen nulla fizikai elmozdulást, és 5 Hz-es mintázás.
- A tartós hiány fő mintája 300 mintában `WHEEL_ENCODERS /
  PICO_FEEDBACK_UNAVAILABLE` és `LOCAL_ODOMETRY /
  LOCALIZATION_PENDING_OR_STALE`. A MCU-visszajelzés hiánya és a lokalizáció
  romlása forrásadat; a fizikai/driver gyökérok ebből még nem eldöntött.
  A mozgásengedélyezés szabályai nem lazultak, vak újraindítás nem történt.
- A public eseménynapló 0 dropot és OK integritást jelzett. A capture-ben
  a futás kezdete/SDK-véglegesítése így is hiányozhat a saját runtime ablakából;
  ez külön jelzett coverage-határ, nem veszteségmentességi állítás.
- A nézet 3 activityt mutat. A natív eszköz-health és reason is szerepel,
  ezért a látszólagos megállás oka az offline nézetből vizsgálható.

Szoftveres záróellenőrzés: az új offline review és az origin-visszatérés
célzott csomagja 12 PASS; a megőrzött goal-origin szerződés 13 PASS;
az eszköz-health review célzott esetei 2 PASS; az alapkapu 24/24,
a közös határt érintő módosítások után a release 34/34 PASS.
Ezek részben átfedő szoftveres scope-ok, nem összegezhető fizikai elfogadás.
