# HOME H1 — a 21:54-es és 22:12-es élő futások célzott javítása

**2026-12-28 · Mindkét futás H1: FAIL; hostfrissítés utáni fizikai eredmény: NOT PROVEN.**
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

Eredeti [MCAP](../../runtime/captures/v3_20261228_221252_7461_capture.mcap):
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
