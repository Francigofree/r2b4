# HOME H1 — élő futások és célzott javítások

**2026-12-28 · Fizikai H1 elfogadás: NOT PROVEN; a javítások bizonyítási határa alább.**
[Aktív HOME roadmap](../HOME_KEPESSEGEK.md)

Eredeti MCAP: `runtime/captures/v3_20261228_215447_7461_capture.mcap`
(a jelenlegi captures könyvtárban már nincs meg).
107 040 492 byte, SHA-256
`d838655b3146ed57b939d7b067aa032daf3ed36050c3f7f367b2c57048d0892a`.
Run-id: `ca5a8452b22e4107b4319102e256db52`.
A felhasználó tapasztalata: amíg mozgott, a robot mozgása rendben volt;
az elvárt viselkedést nem teljesítette, például nem mondta ki a tárgyak nevét.
Ez humán mozgásminőségi tapasztalat, nem független póz-/távolságmérés.

## Eredeti eseményekből lezárt eredmény

| Határ | Eredmény |
| --- | --- |
| H0 indulás | Friss önellenőrzés, `HOME_ORIGIN_CAPTURED`, `LIFE_READY` jelen van. |
| Mozgásfeladat | Két `room_cruise`, eredeti behaviorrel `REQUESTED_DURATION_REACHED`; mindkettő 20 s végrehajtási szakasz. |
| Tárgylátogatás | Nulla `approach_object`, nulla névkimondási csomópont, nulla igazolt teljes látogatás. |
| Hang | Négy külön szöveghez voice-owner `PLAYED`: önellenőrzés, keresési szándék, előző felfedezés eredménye, új nézőpont megfigyelése. Egyik sem tárgynév. |
| Terminális skill | `FAILED`, `TimeoutError:OBJECT_SOURCE_STARTUP_TIMEOUT`, az `environment_survey / observe_objects` lépésben. |

A végső capture-integrity `complete=true`, az adott konfigurált streamre.
A tickek 5 Hz-en mintavettek; ez nem folyamatos natív dinamikai replay.

## A három működési hiba és javítása

1. A World 122 elfogadott tárgymegfigyelést rögzített, 0,457–0,719 közötti
   confidence-szel. Mind `LIKELY`, a `KNOWN` küszöb 0,8. A
   [life_policy](../../r2b4_orchestration/life_policy.py) élő célokra csak `KNOWN`
   állapotot fogadott, miközben az aktív tárgynavigáció `KNOWN/LIKELY` célokat
   minősít. A szűrés most ugyanazt a két állapotot fogadja; a frissesség,
   forráskötés, konfliktusmentesség és ObjectMemory-stabilitás megmaradt.
2. A stabil tárgyak a cirkálás közben voltak láthatók. Az eredeti elfogadott
   tárgymegfigyelésekkel visszaépített ObjectMemory és a lezárt Spatial-inputok
   27 stabil, friss lehetőségablakot adnak a `brain.life.review` pontokon;
   a `next` pontokon nincs stabil cél. A
   [Brain](../../r2b4_orchestration/brain_core.py) HOME-cirkálás közben most
   `HOME_OBJECT_AVAILABLE` miatt kérhet megszakítást. Ugyanaz a pontos
   behavior-cancel, friss azonos generációjú canonical STOP/zero, új natív
   mérés és friss célválasztás szükséges, mint a meglévő megszakítási úton.
3. Mind az 555 kézbesített objektum-snapshotból hiányzott a `processed_image`.
   Az [objektum-wire](../../r2b4_perception/person_protocol.py) elhagyta az
   owner által már közölt mezőt; tárgy nélküli új kép ezért nem teljesíthette
   az `observe_objects(after_ns)` kérést. A wire most az eredeti képmérési
   összegzést is továbbítja. Receipt/poll nem gyárt új kép-időbélyeget.

## Ellenőrzés és bizonyítási határ

A [HOME SDK/worker teszt](../../tests/packs/feature/test_home_life.py) most a
production compact wire-nak megfelelő snapshotot és 0,55 confidence-ű tárgyat
használ. A 10 s-os cirkálás a 5 s-os tesztablakon belül átadja helyét a teljes,
egyszer kimondott és tartósan megjegyzett tárgylátogatásnak. Külön ellenőrzött
az üres új nézőpont befejezése és a
[régi képmérés megújításának elutasítása](../../tests/packs/feature/test_object_observation_sessions.py).

Ezek motormentes végrehajtási és szemantikus határok. Az eredeti MCAP visszajátszása
a rögzített mérési és döntési inputokat vizsgálja, nem állítja elő a módosított
robot pályáját vagy a korábban kimaradt képméréseket. Hallhatóság és valódi
tárgylátogatás még nem igazolt.

## A 22:12-es következő futás

Eredeti MCAP: `runtime/captures/v3_20261228_221252_7461_capture.mcap`
(a jelenlegi captures könyvtárban már nincs meg).
113 090 356 byte, SHA-256
`48bb77b4c6c612d60b546a9eae5b3bf9e8d0afb37dc73a85d60e73c0859638f4`.
Run-id: `1d20c6ef87374c84923ccec33c68bc01`.
H0 önellenőrzés/kezdőpóz/readiness jelen van; `approach_object` és tárgynév
kimondása nincs. Két cirkálás `REQUESTED_EXECUTION_UNPROVEN` miatt BLOCKED,
canonical STOP-igazolással és új natív méréssel; a futás felhasználói
`CANCELLED / STOP` eredménnyel zárult.

A 486 objektum-snapshot közül 446 már tartalmazza a képmérési időt,
ebből 138 üres jelenet: a wire-javítás aktív. Az 51 eredeti elfogadott
tárgymegfigyelésből, időrendben visszaépített ObjectMemory és a 188 eredeti
Spatial-/memóriainput a jelenlegi policyval 18 stabil, friss lehetőségablakot
ad a review pontokon, de az eredeti Brain nem kért `HOME_OBJECT_AVAILABLE`
feladatváltást. Ebből 10 ablakhoz natív `ALLOW`, 8-hoz
`STOP / ACTUATION_REVOKED` tartozik; az utóbbiaknál a review helyesen nem
kérne új mozgást. A párosított review és Spatial-input közötti eltérés
legfeljebb 1,403 ms. Ez a rögzített döntési bemenetek ellenőrzése, nem módosított
fizikai pálya vagy teljes futás visszajátszása.

Mindkét capture ugyanahhoz a 7461-es public hosthoz tartozik, amely 21:52:57-kor,
a korábbi javítás előtt indult. A régi `policy_identity()` minden induláskor
újra a lemezen levő fájlokat hash-elte; ezért a friss policy-hash a capture-ben
nem bizonyítja az új függvények betöltését. A Brain saját verziója hiányzott.
A folyamat újrahasználata és az eltérő döntési eredmény a korábbi Brain/policy
betöltve maradására mutat; a régi capture-ből a tényleges betöltött forrás pontos
hashét utólag nem lehet hitelesen visszaállítani.

A [LIFE forrásazonosítás](../../r2b4_orchestration/life_policy.py) most a Brain,
policy, planner, learning, tárgynevek és worker-végrehajtás saját importkor
rögzített hashét használja (`R2B4_LOCAL_LIFE_S4_V5`). Az
[indítási kapu](../../r2b4_orchestration/robot_runtime.py) az új HOME/HYPERACTIVE
kérésben lemezváltozásnál `LIFE_OWNER_SOURCE_CHANGED` hibát ad, még a régi
feladat lecserélése, új worker és mozgás-előkészítés előtt. Nem tölti újra a
futó ownert, és nem szakít meg sessiont pusztán forrásszerkesztés miatt.
A tétlen 7461-es hostot terminális skill/Brain/behavior és leállított natív
runtime ellenőrzése után SIGINT zárta; egy olvasási kérés új, 17542-es public
hostot indított. Utána `runtime_running=false`, `runtime_pid=null`;
HOME-futás és fizikai mozgás nem indult.

A cirkálások végén natív `STOP / ACTUATION_REVOKED`, a másodikban
`CRITICAL_DEVICE_DEGRADED` és `LIDAR_CLEARANCE_LOW` is szerepel. A feladat
végrehajtási ideje önmagában nem teszi sikeressé a tiltott kimenettel zárult
mozgást; a biztonsági kapuk és a BLOCKED minősítés változatlanok.

Ennél a capture-nél `integrity.complete=false`:
`PUBLIC_RUNTIME_EVENT_SEQUENCE_GAP`, `PUBLIC_RUNTIME_PRODUCER_LOSS`.
A közölt eredmény a ténylegesen rögzített eseményekre és bemenetekre korlátozott;
a 407 tick 5 Hz mintavétel, nem folyamatos natív dinamikai bizonyíték.
A passzív rögzítés hiánya nem indok a működési/safety út bővítésére.

A célzott HOME/HYPERACTIVE SDK-, plan- és memóriatesztek: **55 PASS**;
`./r test`: **24 PASS**; `./r test release`: **34 PASS**.
Az új regresszió külön megőrzi a már futó skillt és a betöltött kód eredeti
azonosítóját a lemez szimulált változásakor; az elutasított kérés nem indít
workert vagy preemptív STOP-ot. Egyező betöltött forrással az indítás ismét elfogadható.
A hostfrissítés utáni fizikai H1 és hallható tárgynév továbbra is **NOT PROVEN**.

## A 22:45-ös futás: kimaradó tárgyválasztás és szakadozás

Eredeti [MCAP](../../runtime/captures/v3_20261228_224557_2597_capture.mcap):
211 294 506 byte, SHA-256
`fdb6361b51267b56f086bbc47b288054dafb397fb90f4ba36a976b51c7cd8c3b`.
Run-id: `b595428b1b4e4aafafe5b3dff372e7f0`. A felhasználó a fejlődést és a
környezeti hiba melletti folytatást pozitívan értékelte, de tárgynév nem
hangzott el, és a tevékenység szakadozott. A felvétel ténylegesen öt általános
közlés `PLAYED` eredményét, négy cirkálást és nulla tárgylátogatást tartalmaz.
A skill terminális hibája `HRI_VOICE_SERVICE_UNAVAILABLE` egy már átvett
beszéd job-lekérdezése közben; ez a technikai eredmény különbözik a humán
működési értékeléstől. A konfigurált capture stream `complete=true`, az 5 Hz
minták mellett 1426 natív navigációs döntési átmenet is rendelkezésre áll.

A betöltött forrás már megfelelő volt: a kilenc lezárt helyi választás replayje
`MATCH`. A 91 eredeti elfogadott tárgymegfigyelésből visszaépített ObjectMemory,
a 375 eredeti Spatial-input és a Brain környezetállapota három stabil, friss
tárgyablakot adott: két székablakot és egy kanapéablakot. Mindháromhoz
`STOP / ACTUATION_REVOKED` tartozott. A review korábbi korai visszatérése még a
kizárólag cancel/STOP-ot kérő feladatváltást is kihagyta.

A [Brain review](../../r2b4_orchestration/brain_core.py) most friss, hibamentes
HOME STOP/HOLD esetén is kérhet feladatváltást. Az eredeti STOP/reason/idő/generáció
megmarad; új mozgás továbbra is az igazolt canonical STOP, új natív mérés és
változatlan pozitív admission után indulhat. Stale/fault állapot nem kap ilyen
feladatváltást. A tényleges Brain review visszajátszása az eredeti három ponton
**3/3 `YIELD / HOME_OBJECT_AVAILABLE`**. Ez döntési bizonyíték, nem a meg nem
történt pálya, STOP-visszaigazolás vagy hang visszajátszása.

A két sikeres 20 s cirkálás után a következő `ALLOW` 8,105 s, illetve 6,387 s
múlva érkezett: STOP, új mérés és új mission/startup állás. A HOME alapértelmezett
keresési szakasza ezért 60 s lett; a folyamatos review tárgy esetén korábban
megszakíthatja. A teljes munkaablak, explicit felülírás és HYPERACTIVE-alap marad.
A natív nullaparancsokat és lejárati holdokat ez nem szünteti meg: a felvételben
a végső szakasz controller `COLLISION` számlálója 7-ről 81-re nőtt. A safety,
TTL és valódi nulla sebességű kimenet nem lazult. A 8,944 s-os legnagyobb runtime
szünet már az aktív mozgás után volt, nem a menet közbeni szakadozás magyarázata.

Az [audio kliens](../../r2b4_orchestration/robot_sdk.py) most külön kezeli a
voice socket időtúllépését: elfogadott jobnál csak az olvasást próbálja újra az
eredeti határidőn belül. Új beszéd-/kérdés-/hallgatási kérést sosem ismétel;
valódi service-hiány vagy sikertelen lejátszás továbbra is hiba. A régi capture
nem különítette el a socket-timeoutot a service-haláltól; annak pontos oka
utólag nem bizonyított, a késői job-olvasás kezelése viszont tesztelt.

Integrált ellenőrzés: HOME/HYPERACTIVE-plan/audio **52 PASS**, `./r test`
**24 PASS**, `./r test release` **34 PASS**. A teljes kimondott/tartósan mentett
SDK-látogatás átmeneti mozgástiltásból is sikeres; stale/fault negatív esetek,
késői voice-válasz és egyszeri audio-submit ellenőrzött.

## Javítás utáni 23:11-es élő próba

Eredeti [MCAP](../../runtime/captures/v3_20261228_231157_11698_capture.mcap):
14 881 009 byte, SHA-256
`578fb93be0df9ae9b18ff9b71c412e0ea6d3dba503248301796fb99a963723a8`.
Run-id: `6a7a7c209d7e4fc0b54df7810b029306`. Friss public host és előtérben
indított HRI-only voice owner, módosítatlan autostart mellett; 90 s-os HOME
munkaablakot kértünk. A H0 önellenőrzés, teljes kezdőpóz és readiness létrejött,
a következő cirkálás `duration_s=60` volt. Az önellenőrzési szöveg `PLAYED`,
a tárgykeresési szándék `QUEUED`; tárgyészlelés/látogatás még nincs.

A hangowner `STOP_REQUESTED / transcript=allj` eseményt rögzített, és az
eredeti 1942682422385 ns ponttól STOP-ot kezdeményezett. A skill
`CANCELLED / STOP`, a kezdeti behavior később indítási ACK nélkül zárult.
Ezért a próba nem bizonyít sem folyamatos 60 s-os mozgást, sem névkimondást.
A konfigurált stream `complete=true`, az ellenőrzött terminális állapotban
`runtime_running=false`, `runtime_pid=null`. Automatikus újrapróbálás nem történt.
A felhasználó megerősítette: a STOP téves felismerés volt. Kérésére a helyi
hangalapú STOP-interrupt kapcsolható és alapértelmezésben OFF lett;
`R2B4_VOICE_STOP_INTERRUPT_ENABLED=1` kapcsolja be, `0` kapcsolja ki.
A szándékos szöveges STOP és a canonical motorbiztonsági út változatlan.
A próba után az általunk indított előtéri HRI-only ownert is lezártuk;
a korábbi inactive/disabled voice-szolgáltatás állapota és az autostart megmaradt.

## 2026-12-29 18:01 — a STOP-interrupt kikapcsolása után

Az új élő run `891968d01c414276bf6566b1f4ff3f51`, 90 s-os HOME-munkaablakkal.
A már futó voice owner `stop_interrupt_enabled=false` állapota ellenőrzött;
a téves hangalapú STOP nem ismétlődött. H0/kezdőpóz/readiness létrejött,
a skill `SUCCEEDED / HOME_WORK_WINDOW_ENDED`, de **0 teljes H1-látogatással**
zárult. A négy beszédkérés mind `PLAYED`; egyik sem tárgynév. A saját natív
runtime a végén leállt. A futó, felhasználó által megtartott voice-szolgáltatást
nem indítottuk át más üzemmódba.

Az eredeti adatok a változatlan
[MCAP-ban](../../runtime/captures/v3_20261229_180139_2052_capture.mcap)
elérhetők: 159 146 526 byte, SHA-256
`a768d9f24c76acd3a9d91a7502271f791bbb08909717f370c35570a710b71827`.
Adat-/summary-CRC, teljes footer és a belső `complete=true` ellenőrzött,
596 mintavett tickkel. A név szerinti publikálás viszont nem történt meg:
`capture sidecar did not stop`, `no finalized MCAP`. A partialt nem neveztük át
és nem írtuk újra. Az ellenőrzés után offline `fsync`, no-clobber hard link és
könyvtár-`fsync` publikálta ugyanazt az inode-ot a kívánt MCAP-néven; az eredeti
partial is megmaradt. Ez az adatmentés nem igazolja az új automatikus lezárást.

A H1-replay 694 megfigyelésből, 291 eredeti Spatial-inputból és az eredeti
elfogadott tárgymérésekből **0 felkereshető jelöltet** ad. A tévé 33 vizuális
snapshotban szerepelt LiDAR-mérés nélkül; a kanapéhoz egyetlen eredeti térbeli
mérés volt. Ebből az ObjectMemory nem állíthat elő legalább 3 mérésből, legalább
1 s-on át igazolt stabil helyet. A confidence-, póz- és stabilitási kapuk
változatlanok. Az utólagos helyi kamerakép főleg közeli asztallábat, asztalaljat
és részben takart bútort mutat; ez külön, későbbi kép, nem a futás visszajátszása.

A rögzítőnek a végső `fsync`/close utáni publikáláshoz korábban csak 3 s
kerete volt. A [passzív sidecar](../../v3/process_sidecars.py) most 15 s bounded
keretet kap, a tényleges STOP és igazolt erőforrás-release után. A késleltetett
`fsync` reprodukcióban a teljes CRC-vel ellenőrizhető fájl publikálódik;
explicit rövid timeoutnál a gyermek megáll és a partial megmarad. Handoff,
release-sorrend és temporal-budget célzott ellenőrzés: **14 PASS**.
Ez nem a hiányos régebbi capture-ek átminősítése.

A kapcsoló végállapotán a HRI/audio ellenőrzés **58 PASS**, az alapkapu
**24 PASS**, a release **34 PASS**. A későbbi vizuális közlés bővítését és az
új teljesméretű capture lezárását ezek az eredmények még nem igazolják.

## 2026-12-29 20:49–21:10 — névkimondás, majd feladatváltási hibák

Négy új HOME-futás eredeti MCAP-ja és a későbbi terminális host-journal alapján:

| MCAP / run-id | Tényleges eredmény |
| --- | --- |
| [20:49](../../runtime/captures/v3_20261229_204900_5037_capture.mcap) / `12ae7358f4fc443ab86443fe2305e199` | „Az imént ezt a tárgyat láttam: szék.” saját jobja `PLAYED`. Stabil tárgyra `HOME_OBJECT_AVAILABLE`, canonical `CANCELLED / LIFE_REPLAN`, majd `LIFE_CHILD_CLEANUP_FAILED`. |
| [20:51](../../runtime/captures/v3_20261229_205122_5037_capture.mcap) / `e72c50b0f336496b8302cc1784f78e2f` | Igazolt cirkálás-megszakítás után kanapé megközelítését választotta; dispatch előtt `PLACE_LOCALIZATION_TIMEOUT`. Teljes látogatás nincs. |
| [21:08](../../runtime/captures/v3_20261229_210819_5037_capture.mcap) / `da2a40b608f447dd96386bedaccdf293` | Stabil tévécél kiválasztva; a végső admissionnél `OBJECT_SOURCE_UNAVAILABLE`, majd `LIFE_BLOCKED_OUTCOME_UNPROVEN`. Pozitív navigációs parancs nincs. |
| [21:09](../../runtime/captures/v3_20261229_210911_5037_capture.mcap) / `b82603e6285546c894675d9cdcc917e5` | Szék-közlés `PLAYED`, stabil cél miatt megszakítás, majd ugyanaz a `LIFE_CHILD_CLEANUP_FAILED`; a journal külön runtime-shutdown timeoutot is rögzít. |

A betöltött Brain/policy/worker/planner hash mind a tényleges új forrással
egyezik. A 20:49 és 21:09 capture `complete=false`, producer-loss és sequence-gap
okkal; a másik kettő konfigurált streamje `complete=true`. A hiányzó terminális
MCAP-eseményeket a journal külön forrásként adja, nem javítja át a capture-t.
A tárgynév-közlés így már voice-ownerrel igazolt. A felhasználó megfelelő
beszédet és hallható TV-/kanapé-/székneveket jelzett, hozzátéve, hogy a robot
csak a megjegyzett tárgyak neveit mondta. Ez nem igazol teljesített látogatást;
a teljes fizikai H1 mind a négy futásban **FAIL**.

A cancel-hibát SDK/socket/worker próbában reprodukáltuk: a host előbb vonja
vissza a behavior-t, mint ahogy a YIELD-válasz megérkezik. A gyermek közben már
`ROOM_CRUISE_CANCELLED:LIFE_REPLAN` eredménnyel zárhat. A közös worker ezt az
adott gyermek normál megszakítási eredményeként kezeli; ezután a Brain változatlanul
ellenőrzi az eredeti behavior-azonosságot, generációt és friss canonical STOP-ot.
Más cleanup-hiba továbbra is megbuktatja a futást. A késleltetett válasszal
korábban két FAIL-t adó teljes látogatás most két PASS; külön negatív SDK-esetek
igazolják, hogy stale STOP és ismeretlen gyermek-cleanup hiba nem indít új mozgást.

A második javítás az előkészítés és célminősítés sorrendjét rendezi: a közös
SpatialNavigation előbb készíti elő a navigációt, utána vár az eredeti friss
célra. A végső admissionnél elveszett cél az ObjectNavigation saját
`OBJECT_TARGET_UNAVAILABLE` eredménye; identity/target/generáció és friss STOP
után ordinary BLOCKED lehet, új mérés követi. Dispatch előtt elveszett célnál
a meglévő Brain review csak ténylegesen megállt natív állapot és változatlan
idle behavior mellett kérhet megszakítást; az utólagos ACK új STOP-ot követel.
Sem worker-timeout, sem késői elutasított kérés nem válik mozgásengedéllyé.
A hibák javítása motormentesen ellenőrzött; javítás utáni fizikai H1 **NOT PROVEN**.

Integrált végállapot: HOME/HYPERACTIVE SDK-, worker-, TaskGraph- és negatív
cleanup-ellenőrzés **62 PASS**; új célvesztési/admission esetek **5 PASS**;
meglévő objektumnavigáció **10 PASS**. `./r test`: **24 PASS**;
`./r test release`: **34 PASS**. A hallható névkimondás elfogadása nem minősíti
át a négy sikertelen fizikai tárgylátogatást.

A lezárt bemeneteken a tényleges Brain review a 20:51-es ponton már
`YIELD / TARGET_KNOWLEDGE_CHANGED / before_dispatch=True` eredményt ad az
eredeti STOP/generáció és üres spatial input mellett. A 21:08-as eredeti
TV-fact 77,6 ms-mal lejárt tartományával a tényleges ObjectNavigation.start
`OBJECT_TARGET_UNAVAILABLE`, 0 pozitív parancs. Az eredeti operator.status
read nincs külön rögzítve; jelenlétét az addig eljutott régi hívás igazolja.
A replay nem állít elő STOP-ACK-et, cleanupot, új admissiont vagy fizikai pályát.

## Javítás utáni 22:54-es indítás

Motormentes SDK-szenzorkérésben az encoder, IMU, LiDAR és lokális odometria
friss/érvényes volt, motor- vagy motion-runtime-kérés nélkül. Az ezt követő
engedélyezett HOME-próba run-idje `c6d7972327ec4fa2b601337a038e3aed`;
[MCAP](../../runtime/captures/v3_20261229_225453_5825_capture.mcap),
20 435 418 byte, a konfigurált stream `complete=true`, 172 mintavett tick.
A HOME még `LIFE_STARTED`/H0 előtt, az első `motion.prepare(navigation=True)`
alatt megállt: `Nav2 readiness timeout (BRIDGE_STARTING)`. Feladatmozgás nem
indult. A natív terminális eredmény `SHUTDOWN_SAFE_LOW`, a runtime leállt;
a csak erre a próbára indított HRI-only voice owner is lezárult.

Az első Nav2-lifecycle query a 30 s-os külső indulási keret végén indult,
az utolsó readiness probe-nál csak 0,477 s-os volt. A cold Python/ROS bootstrap
és inicializáció együtt közel 28 s-ot használt el, miközben a lifecycle saját
25 s-os indulási keretét a külső stopper már előbb megszakította. Ez indulási
fázishatár-probléma; a meglévő friss lifecycle-READY és motoradmission kapuk
eredménye ebből nem következtethető ki. A próba a javított H1 útig nem jutott.

A Nav2 monitor 25 s-os indulási kerete most az első tényleges polltól indul;
a host és supervisor közös, véges 60 s-os teljes keretet használ (30 s cold
bootstrap + 25 s lifecycle + 5 s margó). A READY frissessége, query-timeout és
motorlease nem változott. Lifecycle/readiness/recovery: **39 PASS**;
alap **24 PASS**, release **34 PASS**.

A következő, 23:01-es próba `03724fbe3473413d9caeafab073c7aa2`
([MCAP](../../runtime/captures/v3_20261229_230126_7421_capture.mcap)) már eljutott
a natív önellenőrzésig. A Nav2 egy technikai recovery után RUNNING lett;
a HOME munkaablaka mégsem indult: `LIFE_STATUS_STALE`. A lezárt eseményekből
látszik az olvasási sorrend hibája: a `brain.life.ready` bemenete
1690957566867 ns-os státusz, a kezdőpózhoz kért canonical STOP után viszont
már 1695878055129 ns-os friss mérésből készült origin. A Brain az eredeti,
közel 5 s-mal korábbi státuszt kapta. Ez nem igazol stale adatokkal történő
indulást; új státuszolvasás kell a STOP/origin-rögzítés után. A próba a
munkafázis előtt megszakadt; runtime és ideiglenes HRI-owner lezárult.
