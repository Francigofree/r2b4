# Robot SDK és Python-skill futtatás

[Dokumentációs térkép](README.md) · [LCE](PUBLIC_ROBOT_SYSTEM.md) ·
[mentett skillek](../robot_skills/README.md)

A [forrásalapú LVL0/LVL1 képességleltár](LVL0_BASIC_SKILLS.md)
az aktív műveleteket egységes, paraméterezhető belépőkkel teszi elérhetővé.
`robot.skill.list(level=0)`, `describe`, `source`, `copy` segíti a választást és
újrafelhasználást; a basic eredetit a library írásvédetten kezeli.

Az M2 tartós térbeli memória és az M3 tárgymemória funkcionálisan elfogadott.
Az [egyetlen következő roadmap a HOME](HOME_KEPESSEGEK.md); a
[GOLDEN / HYPERACTIVE LIFE funkcionálisan lezárt alap](AGENTIKUS_KEPESSEGEK.md).
A `home_life` H0/H1 szelete konkrét tárgylátogatásokhoz használja a meglévő eredmény-,
cancel-, timeout-, preempt- és igény-release utakat, valamint a mozgás melletti
érzékelést/beszédet/memóriát. A jelenlegi egy worker / egy behavior és a soros
`sequence` nem általános párhuzamos skill-gráf. A katalógus 0–3 szintet és nem besorolt user skillt kezel;
a védett LVL3 [hyperactive_life](../robot_skills/hyperactive_life.py) az első
helyi S1–S4-szelet. A [home_life](../robot_skills/home_life.py) ugyanazzal a
[közös életciklussal](../r2b4_orchestration/life_execution.py) működik; a HOME
kezdőpózt, ownerrel igazolt és megjegyzett tárgylátogatást, valamint naplóalapú
helyi beszámolót ad. A HRI opcionális; `announce=false` minden beszédet tilt.
A `visits_completed` robotikai/memóriaeredmény, a külön `visits_announced`
kizárólag saját `PLAYED` eredményt számol. A megjegyzés `announcement` mezője
megőrzi a tiltott/hibás/bizonytalan hangkézbesítést is. A HOME normál ablakvégén bounded `return_to_origin` lépéssel tér vissza az eredeti
x/y/yaw pózra, friss host-behavior utófeltétellel. A HOME az induláskori,
minősített SLAM-térképi pózt használja, runtime-/boot-/odometria- és pontos
map-/gráfrevízió-/SLAM-session kötéssel; dispatch és érkezés ugyanabban a
frame-ben történik. Scope-váltás nem enged visszatérést, a végpóz továbbra is
legfeljebb 0,2 m / 15° eltéréssel igazolandó. A pontos natív céltoleranciák
megmaradnak; natív siker utáni `NAV2_SUCCESS_UNCONFIRMED` esetén is csak az
eredeti mission, változatlan scope és 500 ms-nál frissebb elfogadott globális
fix mellett zárhat a H4 saját végpózfeltétele. `return_to_start=false` ezt
a célzott H1-próbán kikapcsolja. A LIFE a munkafázis STOP-ja után lezárja a saját
tárgyfigyelését, még a riport/return előtt; az idegen fogyasztók és a navigáció
erőforrásigénye megmarad. H2, az emberhez vitt beszámoló és a H5 még nyitott.
`brain.life.start/ready/next/complete/blocked/review/yield/finish/close/abort`
csak aktív skillinvokációból kérhető. A repository-katalógus `autonomy_program`
és `task_recipe` deklarációjából választ ownert; a top-level skill neve ettől eltérhet.
Az önálló LVL2 belépő `robot.skill.task(name, parameters, timeout_s=...)`.
Az opcionális `on_selected(choice)` szinkron, nem blokkoló megfigyelőcallback;
életciklusát és hibakezelését a hívó birtokolja. A `visit_object` ezzel őrzi
meg a háttérfotózást; kamerahiba nem minősíti át a tárgylátogatás eredményét.
A `visit_object` és `meet_person` saját recepttel, HOME-riport/return nélkül,
ugyanazzal a végrehajtóval más skillből is `invoke`-olható,
friss újraészleléshez kötött teljesítést és tartós mentést követelve. Mentett
`object_landmark:*` emléket reboot után, új detekció nélkül is felkereshet;
ehhez azonos gráfrevízió friss lokalizációja kell. Aktív objective fölé
nem indul második; explicit új kérés befejezett/abortált objective után kérhető.
Az `abort` saját execution-idhez kötött, canonical STOP-pal zár; nem indít hazatérést.
A [szintek és ownership egyetlen terve a HOME-roadmap](HOME_KEPESSEGEK.md#lvl0lvl3-skillhierarchia-és-felelősségi-szerződés). A Brain a saját goalján tartja az activityt és célgráfot; a LifePolicy a futáshoz
kötött delegációt kezeli; az LVL2 saját eredményét capability-owner receipthez
köti. A közös futtató az invokációt és cursort felügyeli.
A worker nem szolgáltat sikerflaget.
A motormentes LVL1 `report_home_run(run_id, announce=True)` eljárás egy lezárt
HOME-munkafázis tényszerű riportját adja, akár restart után, az archívumból.
A HOME ezt `invoke`-olja; az önálló tárgylátogatás saját eredményt ad.
Hiányos futás-/ledger-evidence
explicit hiba; az opcionális hangkézbesítés külön `announcement`, nem robotikai
sikerfeltétel. A struktúra és a számlálók a World saját naplójából származnak.
A `measure_sensors(after_ns=...)` új, eredeti monotonic mintára várhat;
timeoutnál visszaadott adat nem lesz igazolt siker. A külön
[értékelő](../tools/golden_life.py) a journalból ellenőriz, és a helyi
policy-bemeneti határt visszajátssza; minden teljes GOLDEN-kritérium NOT PROVEN.
A [patrol_greet](../robot_skills/patrol_greet.md) ugyanazon SDK/invokációban
hívja az RC, pontos trackhez kötött FP és hangos üdvözlés részskilleket.
Az M1 rövidített fizikai elfogadása teljesült; az SDK fejlesztését konkrét képességigény vezesse.

A [teach_place](../robot_skills/teach_place.md) a meglévő helytanító API-val
tartósítja az aktuális `x/y/yaw` pózt. A [go_to_place](../robot_skills/go_to_place.md)
a host `navigate_place` behaviorével éri el a tanított helyet. A feloldás és a
folyamatos minősítés a SpatialService feladata marad; `spatial.context` a lezárt
lokalizáció eredeti runtime-, map- és időazonosságát teszi olvashatóvá.
Újraindítás után azonos mentett gráf és friss lokalizáció szükséges.

A [remember_objects](../robot_skills/remember_objects.md) a közös kamera–LiDAR
tracker stabil nem ember észleléseiből tartós `object_landmark` tényt készít.
LVL0 `query_world` / `await robot.query(kind="memories", entity_id=...,
since_utc="2026-12-31T00:00:00Z", until_utc="2027-01-01T00:00:00Z")` a
World tartós, dátumozott eseményeit olvassa. A dátumtartomány balról zárt,
jobbról nyílt, explicit időzónát kíván; `limit` legfeljebb 64. Következő oldal:
`after_sequence=result["memory_status"]["next_after_sequence"]`. A történeti
kurzor különbözik a rövid `episodes` sorozatától. `memory_view` jelzi az aktuális
észlelés / utolsó ismert állapot / történeti esemény jelentését;
`history_gap`, `truncated` és `memory_status` a hiányokat. A `world.save`
lezárja a snapshot és az archívum tartós írását; a lekérdezés nem flushol.
Az [approach_object](../robot_skills/approach_object.md) ezt az utolsó ismert
helyet vagy egy friss, példányhoz kötött `object_position` észlelést használ a
közös navigációs lifecycle-lal, tárgy előtti megállási céllal. A friss cél saját
megfigyelési igénye a skill végéig él; TTL-/forrás-/odometriaváltás vagy
25 cm-nél nagyobb célváltozás megszünteti a hagyományos megközelítést.
A HOME `verify_arrival=true` módja használható nézőpontot fogad el
(alapból 0,7–1,6 m / 35°), legfeljebb 0,6 m stabil landmark-változás mellett;
az újrafelismerést külön, a meglévő tárgymemória társításával ellenőrzi.
`async with robot.objects()` saját, invokációhoz kötött megfigyelési igényt ad;
`snapshot()` a meglévő közös trackert olvassa. Kilépés/cancel a saját igényt engedi
el. `world.save` a meglévő szemantikus tároló tartós mentését igazolja.

A `hyperactive_life` alapértelmezésben a mozgási tevékenység mellett saját
`objects()` sessiont tart és 100 ms-onként megfigyel. Átmeneti hibánál elengedi
a saját igényét, majd két másodperc után új sessiont kér a meglévő lifecycle
ownertől. A korábbi mozgás nem éled újra. A host az eredeti
trackerállapotot a közös World/Spatial memóriába vetíti; a Brain csak a képesség
állapotát és forráshivatkozásait tartja. Kamerahiba külön degradált állapot,
nem egy egészséges navigációs képesség hibája. Az `observe_environment=False`
paraméter célzott, percepció nélküli ellenőrzésre használható.
Az alacsony szintű `objects.close` válaszában a `CLOSED` a session visszavonása;
a `cleanup` külön `PENDING/CLOSED/FAILED` állapotot adhat. A natív kliens a saját
I/O-/szolgáltatás-release-ét a háttérben fejezi be, más fogyasztó igénye megmarad.
A már lezárt peer válaszának elvesztése nem állíthatja le a Following ownert.

A LVL3 `hyperactive_life.Program` S3-szabálya a friss anonim személytrack, a minősített térbeli memória
és a saját korábbi eredmények alapján választ követést, elveszett személy
keresését, tárgyvizsgálatot/megközelítést, helyre visszatérést vagy RC-t.
A SpatialService a mentett térképhez és friss lokalizációhoz köti a célokat;
a történeti tárgyhely továbbra is utolsó ismert hely. A közös World legfeljebb
16 élet-epizódot őriz, és minősített, megállt helyzetből autonóm helyhorgony
menthető. Nincs külön főskill-memória vagy rögzített bemutatósorrend.
A frissen felismert tárgy elsőbbséget kap a szabad felfedezés előtt: 1,2 m
fölött megközelítés, majd azonos tárgy új vizsgálata; közelebbről megfigyelés.
A közlés a detektor osztálynevét magyarul mondja ki. Friss személyhez kötött
követést köszönés kísér; az epizódmemória korlátozza az ismétlést. Ismételt
felfedező szándék helyett csak új, igazolt eredmény vagy állapotváltozás kap
közlést. A Brain a beszédkérést tartja nyilván; hallhatóságot nem állít belőle.
A szándékbeszéd saját audio-kérésként együtt fut az alsó skillel; cancelkor
mindkét saját kérés lezárul. A teljes fizikai S3 és restart-konzisztencia
minősítését a [roadmap](AGENTIKUS_KEPESSEGEK.md) tartja nyilván.

Az S4 a kiválasztott célhoz szükséges megközelítést/visszatérést és új
megfigyelést a meglévő TaskGraph-on komponálja. Eltűnt cél módosítja a következő
lépést; friss személy prioritásosan megszakíthatja a fizikai activityt.
`brain.life.review(activity_id=...)` a LVL3 policyjától kér prioritást, majd saját behavior-cancel
és canonical STOP történik. A worker lezárja a gyermekmunkát; csak ezután kér
`brain.life.yield(activity_id=...)` visszaigazolást. Friss STOP/zero, azonos
generáció, új natív szenzorminta és új célminősítés kell a folytatáshoz.
A HOME dispatch előtt elveszett tárgycélja `before_dispatch=True` YIELD-et
kaphat: a Brain a ténylegesen nem indított megközelítést, a változatlan idle
behavior-azonosságot és az új canonical STOP-ot igazolja. A gyermek timeoutja
vagy visszavont késői kérése önmagában nem ad folytatási jogot.
A HOME `brain.life.review(..., speech_available=True)` hívása cirkálás közben
friss, forráshoz kötött vizuális tárgynevet is visszaadhat. Távolságmérés nélkül
ezt szóban jelzi; ebből nem keletkezik tárgyhely vagy teljesített látogatás.
A közlés saját audiojob, igazolt eredménye csak `PLAYED`; futásonként egy
osztálynevet egyszer próbál. Bizonytalan submitot nem ismétel, explicit BUSY
elutasítás után később újrapróbálhat. Az opcionális közlés hibája nem buktatja
a mozgási feladatot; a teljes H1-látogatás kötelező névkimondása továbbra is
kézbesítési utófeltétel. `announce=False` ezt az opcionális közlést kikapcsolja.
Legfeljebb egy gráf függeszthető fel; megváltozott cél eldobódik. A főskill
`with robot.activity_scope(activity_id):` alatt hozza létre a gyermek taskokat;
a ContextVar az eredeti activity-idt tartja a kéréseken és cleanupban. Késői
pozitív/cancel kérés nem hat a következő activityre. Az `observe_objects(after_ns=...)`
új eredeti képre/range-mintára várhat; célzott vizsgálatot a Brain csak ugyanazon
tárgy új észlelésével igazol. Az OutcomeLearner a saját közös tárolójában tanul;
a külön értékelő `s4_scope` mezője a forrásokkal alátámasztott gráfhaladást,
környezeti revíziót és friss folytatást jelzi, fizikai K09/GOLDEN elfogadás nélkül.

A `visit_object` inspect node-ja az LVL1 `inspect_object` eljárást futtatja,
azonos goal/cursor mellett az önálló és HOME-belépőből is. Egy 30 s-os keretben
először 1,2 s megfigyelés, majd legfeljebb 3 s célfenntartás és két kis
nézőpont (`+15°`, `−30°`, egyenként legfeljebb 8 s) következhet. A keresés
jelöltje nem látogatási siker. Az opcionális repository `Task.receipt` hook
az eredeti run/activity alatt kapja a host capability `STARTED/RETURNED/FAILED`
határait; nem indít eszközhatást. Befejezett fordulás után a Task új,
azonos host-monotonic időalapú képet és range-mérést vár. Régi nézőpontból
késve érkező adat, szenzorhiba vagy be nem fejezett fordulás nem nyithatja meg
a megnevezést és a siker tartós mentését. Hiányzó tárgy `UNCONFIRMED`, nem
bizonyított területi hiány. STOP/cancel és az abszolút határidő a meglévő
véges mozgás és invokáció cleanupját használja.

A HOME/`visit_object` megközelítési és vizsgálati szakasza háttérben
`take_photo`-t kér a meglévő kamera-ownertől. A `/Pic/home/` dátum-/futásmappáiban
UTC-idő, tárgycímke, fázis és célazonosság szerepel a JPEG nevében; a JSON-sidecar
az eredeti kameramérést és a kérés kontextusát őrzi. A skill `photos` eredménye
külön jelzi a mentett, hibás, cancelált, kihagyott vagy függő mentést.
Fotóhiba nem látogatási hiba; STOP/release és worker-kilépés nem vár a fájlírásra.
Egy SDK-kliens már futó fotó-I/O mellé újabbat `CAMERA_PHOTO_BUSY` hibával utasít el.
A mentési gyökér a `R2B4_HOME_PHOTO_DIRECTORY` környezeti változóval felülírható;
a tesztworker így elkülönített ideiglenes mappába ír, az élő alapérték `/Pic/home`.

A konkrét async API a [robot_sdk.py](../r2b4_orchestration/robot_sdk.py);
a hostprotokoll és limitek a [robot_runtime.py](../r2b4_orchestration/robot_runtime.py)
fájlban vannak. Az SDK hostkliens, nem control worker vagy motor-driver.
Az ismert host-skill műveletek (például `skill.status` és `skill.stop`) és a
behavior belső World/Spatial olvasásai célzott owneri leírót használnak.
A cél folyamatos újraminősítése nem olvassa/parse-olja újra a teljes
skillkönyvtárat és nem kérdez nem kapcsolódó eszközállapotokat. Explicit
discovery továbbra is az aktuális katalógust adja. Az olvasás saját
frissesség-/scope-, a művelet admission/revocation ellenőrzése változatlan.

A [robotalkotmány](../ROBOT_ALKOTMANY.md) szerint a szemantikus SDK a
technológiafüggetlen klienshatár. Az SDK, a skill library/runtime/worker és az
observation kliens V3-import nélkül használható; a [wire contract](../r2b4_orchestration/robot_protocol.py)
nem tölti be a hostot. A production host a jelenlegi V3 providert komponálja.
A [motion adapter](../v3/adapters/motion_interface.py) a szemantikus műveleteket
ugyanarra a canonical command/motor útra fordítja; a régi `v3.command.*` és
`operator.*` API-k kompatibilisek. A providerhez kötött hardverdiagnosztikai
skillek továbbra is használhatják ezeket.

`motion.session` csak az alrendszer futását és a recording-beállítást adja,
szenzorfrissességet vagy mozgásengedélyt nem állít. `motion.prepare` előkészíti
a mozgási sessiont; `navigation=True` kéri külön a Nav2-ownert, `following=True` a külön Following-ownert.
Az SDK ehhez külön, alapból 100 s-os előkészítési RPC-keretet használ
(`AsyncRobotSDK(prepare_timeout_s=...)`), hogy a soros runtime- és ROS-indulás
owneri határideje, hibaválasza és cleanupja beleférjen. A többi kérés 35 s-os
alapkerete és a STOP 5 s-os kerete megmarad. Az előkészítés nem fogyasztja az
időzített skill végrehajtási idejét, és önmagában nem kér pozitív mozgást.
`motion.navigate`, `motion.move_relative`, `motion.turn_by`,
`motion.face_person` és `motion.follow_person` a meglévő provider műveletei.
`motion.release(navigation=True)` / `motion.release(following=True)` kizárólag
visszaigazolt, nulla kimenetű STOP mellett engedi el az aktuális resident saját
ROS-igényét. A runtime, odometria, SLAM és más fogyasztók igénye megmarad;
a következő fázis új `motion.prepare` hívást használhat.
A `behavior.start(name="face_person", ...)` a folyamatos FACE kérést is a közös
behavior-ownerhez köti; időzített befejezés és saját cancel használható.
A STOP elsődleges SDK-belépője `robot.stop()`.

`person.state` az önálló személytracker lezárt, legfeljebb négy személyt
tartalmazó állapota. Az első olvasás a meglévő Following- és csak mérési jogú
perifériaigényt nyitja meg; a publikus host fogyasztói élettartama tartja fenn.
A `robot_pose` és a trackek mellett az eredeti `processed_image` mérési idő
és személyszám is látható, így friss üres kép és adatkimaradás megkülönböztethető.
A `person.teach` és `person.validate_target` ezt használja. A név tartós tudás,
a mozgásban használható kötés viszont az eredeti tracker-/vision-/odometriaepoch
és a még érvényes eredeti személymérés függvénye. V3 PID és capture mód nem
személyazonossági bizonyíték. STOP után a kamera/tracker fennmarad, ha ezt egy
kereső, névtanító vagy egyéb személyfogyasztó még igényli.

`subsystem.mapping.status` / `subsystem.navigation.status` /
`subsystem.following.status` önálló státusz;
a hozzájuk tartozó `.start` / `.stop` műveletek a meglévő ROS-ownereket kezelik.
Kézi megtartás, illetve fogyasztói igény külön él: aktív fogyasztó mellett a
stop nem bontja le az ownert. Az elhalt fogyasztók takarítása a következő
lifecycle-műveletben történik, nincs új felügyelő daemon.

## Önálló mérési megfigyelés

```python
async with robot.measurements() as measurements:
    snapshot = await measurements.snapshot()
```

A [mérési adapter](../r2b4_orchestration/measurements.py) a meglévő native producer
`motion=False` kliense. Nem indít Motion Core-t, és nem ad final/motor capabilityt
vagy raw képet/scanadatot. Saját igényt tart; close, terminális skill vagy workerhiba
elengedi azt. Más mérési/személyfogyasztó és a producer odom-generationje megmarad.
A snapshot külön ad observation/publication/eredeti measurement időt, sequence-t,
producer-generationt, configazonosságot, explicit NO_DATA/FRESH/STALE/DEGRADED/FAILED
állapotot és a producer eredeti lokális odometriáját. Ez nem a Core globális
localization-admission/quality terméke. Az open szenzorownert aktiválhat; a
validációs skill csak az explicit kiválasztott környezet adapterét használja.

## Passzív journal és release

A host journalját külön bounded queue és passzív writer szolgálja ki. A
terminális esemény létrejötte megelőzi a saját runtime-release-t; lemezre írása
nem előfeltétele a cleanupnak, a pollernek vagy a következő skillnek.
`hri.report` visszatérése `QUEUED`, `delivered_to=null`, `event_sequence` értékkel;
ez enqueue-átvétel, nem tartós kézbesítés. Az `evidence.status` adja a queued,
inflight, dropped, written_sequence és integrity/error tényeket. A periodikus és
hostkilépéskori állapotmentés is passzív; elakadt storage nem tartja meg a host
socketjét vagy a következő sessiont. Az automatikus forráscsere külön inaktív
karbantartási határ: ehhez sikeres tartós checkpoint kell, de ezalatt a
prioritásos STOP továbbra is kérhető; sikertelen mentésnél a csere elmarad.

A resident a lezárt hardver/input/command út és a leállított régi status-writer
után külön release-jelet ad. Supervisora saját ROS-demandjeit elengedi, majd
boot/PID/process-start azonosságú release-t igazol. Az operator ekkor továbbhaladhat;
a régi capture külön véglegesedhet. E jel nélkül a process-exit fallback marad,
régi hardverowner mellé nem indul új pozitív owner. Capture állapota külön
`capture.status` olvasással ellenőrizhető.

## Felület

| API | Használat |
| --- | --- |
| `await robot.capabilities()` | Publikált resource/action sémák és readiness |
| `await robot.read(resource)` | Canonical resource állapot |
| `await robot.query(...)`, `spatial_query(...)` | Bounded szemantikus/térbeli lekérdezés |
| `await robot.call(action, **parameters)` | Publikált action; `execute` alias |
| `await robot.stop()` | Host preemption és canonical STOP |
| `await robot.hri.speak(text, timeout_s=30)` | Közös TTS provider/lejátszó; `PLAYED` a lejátszó befejezése |
| `await robot.hri.listen(timeout_s=10)` | Egy Groq-transzkript (`HEARD`) vagy `TIMEOUT`, automatikus végrehajtás nélkül |
| `await robot.hri.ask(question, timeout_s=30)` | Kérdés és egy válasz egyetlen, megszakítható hangkérésben |
| `robot.measurements()` | Owning, nem mozgási szenzor/lokális-pose session |
| `robot.observe(region=..., object_kind="person", ...)` | Owning async observer context manager |
| `await observer.status()` | Eredeti detektor-/frame-sequence, mérési és completion-idő, owner-generáció, geometria és külön FRESH/STALE/NO_DATA/FAILED mérési állapot |
| `await observer.person_state()`, `close_person_state()` | Saját track-demand a már előkészített Followingon; az observer/invokáció lezárása is elengedi. Nincs automatikus service-/device-indítás. |
| `robot.events.wait(source, timeout_s=..., kinds=...)` | Observer- vagy hostesemény-várás |
| `robot.skill.list/describe/source/copy/create/update/run/invoke/sequence/test/status/stop` | Skillkönyvtár, védett LVL0-minták és azonos invokációjú kompozíció |
| `robot.maps.status/save/select/new` | Meglévő natív SLAM-térkép workflow; select/new csak leállított SLAM mellett |
| `robot.media.event_recorder(observer, ...)` | Owning async recorder context manager |
| `await robot.result(run_id)`, `cancel(run_id)` | Skill status/stop kényelmi alias |
| `await robot.close()` | A kliens saját observer/media sessionjeinek lezárása |

Minden request külön bounded Unix-socketet használ. Eseményvárakozás nem foglalja
el a host request slotját; STOP kérhető, miközben más művelet vár. A skillworker
`invocation_id`-t kap; visszavonás után a host elutasítja az új normál kéréseit.
Az SDK `camera.photo`/`camera.video` a meglévő kalibrált vision-ownert közvetlenül,
a kérő folyamatban használja; kódolás/fájl-I/O nem foglalja a host műveleti zárát.
A videó task-cancelje cancellation-jelet ad a véges frame-/encoder-munkának;
workerhalálnál a felügyelt processzcsoport is megszűnik. A `motion.move_relative`,
`motion.turn_by`, `motion.navigate` transzport-várakozása követi a véges művelet
előkészítési és végrehajtási keretét; ez nem növeli a motor lease/watchdogot.
Az SDK közvetlenül nem indítja el a hiányzó publikus hostot:
külső klienshez működő host/socket szükséges.
Az audióhoz futó `voice_service` is kell (`./r voice on`); részletek és
kézbesítési korlátok a [voice-leírásban](PERCEPTION_AND_VOICE.md#skillből-elérhető-hang).
Egy elfogadott audiojob lekérdezésének átmeneti socket-időtúllépése
`HRI_VOICE_SERVICE_TIMEOUT`: az SDK csak ezt az olvasást ismétli, az eredeti
audio-határidőn belül. Új beszéd-/kérdés-/hallgatási kérést nem ismétel;
a valóban hiányzó voice owner `HRI_VOICE_SERVICE_UNAVAILABLE` marad.

A `vision.observe` kivételes nagyadat-útja közvetlen
[VisionClient](../r2b4_orchestration/vision_client.py) → kérő skill. A kép és videó
nem a compact host socketen vagy a control tickben utazik. Az observer/media
állapot, asset-hivatkozás és semantic event a hoston is követhető.
Az üres, friss detektor-eredmény is eredeti mérés; nem generál mesterséges
presence eseményt. Az observer READY életciklusállapota önmagában nem
adatfrissesség. A képforrás előrehaladását az eredeti frame-sequence és mérési
idő mutatja. Az observation capability az adapter tényleges `environment`
értékét is hirdeti; a validáció ezt aktiválás előtt ellenőrzi.

A publikált software capability-k is `call`-lal érhetők el, például MCAP-query,
MCAP-olvasás, DIAG és replay. A nehéz műveletek host guardját a
[közös evidence adapter](../r2b4_orchestration/agent_evidence_tools.py) alkalmazza;
ez nem fizikai mozgásengedély. Paraméterek és hatókör: [tooltérkép](TOOLS.md).

## Egy mentett skill

```python
async def run(robot, *, limit=4):
    caps = await robot.capabilities()
    facts = await robot.query(limit=limit, require_current=True)
    return {"facts": facts, "interface_schema": caps.get("schema")}
```

Mentés: `robot_skills/NAME.py`, opcionális rövid `NAME.md` és
`robot_skills/tests/test_NAME.py`. A [SkillLibrary](../r2b4_orchestration/skill_library.py)
AST-ből fedezi fel a paramétereket; listázáskor nem importálja a modult.
A futás a beolvasott source hash-éhez kötött; szerkesztés a következő futásra hat.
Az opcionális `.md` **runtime által is olvasott skillleírás**, ezért legyen rövid,
aktuális és a konkrét skillhez tartozó. Általános rendszerleírás ide linkelhető.

```bash
./r skill
./r execute skill.source --parameters '{"name":"monitor_region"}' --json
./r execute skill.test --parameters '{"name":"lce_coop_probe_261011"}' --json
```

A `./r skill NAME --parameters '{...}' --json` **végrehajtja** a skillt;
a pontos paramétereket a forrás/descriptor mutatja. Mozgást kérő skillhez aktuális
felhasználói engedély kell. Indítás után `run_id` érkezik; lekérés:
`./r execute skill.status --parameters '{"run_id":"ID"}' --json`.
Leállítás: `skill.stop`, illetve teljes canonical STOP: `./r x`.

## Room Cruise

`./r rc 60` ugyanazt a mentett `room_cruise` skillt indítja, mint a
`robot.skill.run("room_cruise", duration_s=60)`. A skill örökli az aktív
session capture-beállítását, külön készíti elő a navigációt, és a host behavior
eredeti idejű, azonosított execution/completion evidence-ét figyeli.
A CLI csak a worker véglegesített, hibamentes `SUCCEEDED` állapotát és annak
`COMPLETED` eredményét fogadja el. Ctrl+C a saját run-t vonja vissza;
a skill által létrehozott runtime-ot a host takarítja, az idegen session megmarad.
Az argumentum nélküli/0-s RC háttérben fut, 300 s-os végrehajtási korláttal.
Az SDK `duration_s` értéke véges, pozitív és legfeljebb 3600 s.

A natív, motormentes teljes skillút:
`./r sim simulate --scenario explore --drive-model pico --skill room_cruise`.
[Bizonyíték és korlátok](analysis/20261216_sdk_lifecycle_room_cruise.md).

## Worker és megszakítás

A [SkillRuntime](../r2b4_orchestration/skill_runtime.py) egyszerre egy aktív skillt
felügyel. A [worker](../r2b4_orchestration/skill_worker.py) külön CPython-processz,
saját process group és parent-liveness guard mellett futtatja a mentett modult.
A host visszavonása nem a skill együttműködésétől függ: bounded SIGTERM/kill,
gyermekfolyamat-cleanup, output/result korlátok. A STOP és a producer-demand
elengedése a host lifecycle része; a worker kilövése önmagában nem fizikai STOP.

Másik skill közös invocationben történő hívására `robot.skill.invoke` szolgál;
nem új párhuzamos `skill.run`. A pontos nested-run és behavior ownership
elutasításokat a host dispatch határozza meg.

A Python-kód megbízható fejlesztői kódként fut. **A processz nem security sandbox**:
fájl/hálózat/import hozzáférést a környezet szabályozza. A teszt nem bizonyítja
egy tetszőleges generált modul veszélytelenségét.

## Observer és media

```python
async def run(robot, *, timeout_s=2.0):
    async with robot.observe(object_kind="person") as observer:
        event = await observer.wait(timeout_s=timeout_s)
        return {"observed": event is not None}
```

Az observer `source_sequence`, measurement/completion idő, generation és coverage
információt ad. A session lezárása elengedi a saját camera/detector igényt.
A státusz `person_present` értéke csak a külön `measurement_state`, eredeti
mérési idő és `measurement_max_age_ns` mellett értékelhető. Ez képi jelenlét,
nem térbeli cél vagy motorengedély.
A recorder clip-admissionje és a tényleges kész MP4 külön állapot; gap, hiányzó
prebuffer és unfinished clip nem jelenthet sikeres megfigyelést.
Véges intervallumhoz a `finish_events` és recorder `finish` a mérés lezárását
szolgálja; részletes példa a [monitor_region](../robot_skills/monitor_region.py).

A megfigyelt region normalizált képkoordináta, nem automatikusan egy elnevezett
szoba. Person detector nem egér-/ajtóállapot-detektor.
Tesztek: [SDK](../tests/packs/feature/test_robot_skill_sdk.py),
[SDK observation](../tests/packs/feature/test_skill_sdk_observation.py),
[worker lifecycle](../tests/packs/feature/test_skill_runtime_lifecycle.py),
[Python runtime](../tests/packs/feature/test_python_skill_runtime.py).
Motormentes tanulás: [skillfejlesztés](SKILL_DEVELOPMENT.md).
