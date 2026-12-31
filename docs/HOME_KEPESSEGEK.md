# HOME roadmap — otthoni robottevékenységek

**2026-12-28 · Egyetlen következő fejlesztési irány és új session-belépő.**
[AGENTS](../AGENTS.md) · [Robotalkotmány](../ROBOT_ALKOTMANY.md) ·
[GOLDEN lezárás és elfogadott alap](AGENTIKUS_KEPESSEGEK.md) · [Eszközök](TOOLS.md)

A felhasználó a GOLDEN működési alapját elfogadta. A következő session feladata
a **`home_life`** megvalósítása: értelmes otthoni tevékenységek a már működő
robotikai és kognitív képességekkel. A `home_life` H0/H1 első szelete implementált és védett LVL3 katalóguselem;
H3-ból naplóalapú helyi beszámoló is működik; a többi H2–H5 rész még fejlesztendő. Autostart/deploy vagy
bootváltozás nem történt.

## Aktuális implementáció — H0/H1 első szelet

A [home_life](../robot_skills/home_life.py) és a HYPERACTIVE ugyanazt a
[közös worker-életciklust](../r2b4_orchestration/life_execution.py), Brain-goalt és
TaskGraph-ownert használja. A HOME friss natív önellenőrzés és navigációs readiness
után a meglévő GoalOriginben rögzíti a teljes lokális kezdőpózt. A SpatialService
runtime-/odometria-/frame-kötést és az opcionális SLAM-kontextust ad hozzá;
ez futáspóz, nem mentett térképi hely. Csak ezután indul a 300 s-os munkaablak.

A meglévő ObjectMemory stabilitási evidence-ével minősített friss tárgyhoz és
érvényes térképi tárgyhelyéhez a planner
`approach_object → observe_objects → speak` gráfot készít (`home.object_visit` v2).
A megközelítés az észlelés után a tárgy térképi helyéhez kötődik, nem igényli a
folyamatos képi láthatóságot vagy a kamerás range folyamatos megújulását.
Mentett térképnél az eredeti map/revision-kötés él; mapping közben a
`RUN_MAP` tárgyhely az eredeti runtime-, boot-, SLAM-/odometria-session- és
folytonossági scope-ban használható. A null revízió nem mentett térkép.
A SpatialService friss lokalizációt követel; scope-váltás vagy igazolt
elmozdulás érvényteleníti a célt. Restart nem éleszti újra a futástérképi helyet.
A megközelítés
végső yaw-t kér, és friss natív pózból ellenőrzi az 1,0 m ±0,2 m / ±15° végfeltételt.
Az újraészlelésnek az eredeti tracker-/vision-/odometria-kötésű célt kell mutatnia.
A Brain World-futásepizódot és magyar névvel helyhez kötött szemantikus
megjegyzést ír; a sikeres skillvisszatéréshez tartós mentés is kell.
A HRI opcionális: `announce=false` minden beszédet tilt, a voice hiánya vagy
hanghibája sem állítja le a robotikai munkát. A `visits_completed` az igazolt
odaérést/újraészlelést/megjegyzést számolja. A külön `visits_announced` és a
megjegyzés `announcement.status` mezője kizárólag saját `PLAYED` esetén igazol
kimondást; DISABLED/FAILED/UNCONFIRMED nem hallható név bizonyítéka.
A H1 hangos bemutatása továbbra is külön elfogadási pont. A megjegyzés a tényleges megfigyelés keretét
őrzi, mentett térképkötést nem talál ki. STOP/restart nem folytat régi munkát.
A friss, konfliktusmentes `LIKELY` tárgyat is a meglévő tárgyowner minősíti;
a World `KNOWN` bizonyossági küszöbe nem külön navigációs előfeltétel. Új stabil
tárgy a HOME cirkálását a közös, STOP-pal igazolt megszakítási úton lezárhatja;
friss, hibamentes natív STOP/HOLD alatt is kérhető a megszakítás. Ez csak
cancel/STOP-kérés: új natív mérés és változatlan pozitív admission kell a
tárgylátogatás indításához. A HOME keresési szakaszának alapkerete 60 s,
az új tárgy miatti feladatváltás közben is működik; a 300 s-os munkaablak
változatlan. Az explicit `activity_s` felülírható, a HYPERACTIVE alapja marad 20 s.
Az objektum-wire
üres jelenetnél is megőrzi az eredeti `processed_image` mérési időt.

Az egyszeriséget World-futásnapló őrzi (legfeljebb 16 kísérlet); azonos odometriai
scope-ban a közeli, azonos osztályú új track konzervatívan ugyanannak számít.
Közeli azonos tárgyak szétválasztása, a ≥3 tárgyas próba és fizikai pontosság még
nincs igazolva. Térképi scope-/hely-/stabilitásváltozás tervrevízióval kihagyható;
a képi forráskötést az érkezés utáni újraészlelés ellenőrzi. Az
engedett navigációs kudarc a meglévő STOP-pal igazolt BLOCKED útba kerül.
Más hiba megszakítja a futást. A munkaablak végén STOP és saját cleanup történik;
A H3 első helyi lezáró beszámolója a World ugyanazon futásnaplójából sorolja fel
a ténylegesen meglátogatott tárgyakat és a kimaradt kísérletek számát; eredmény
nélkül nem állít látogatást. A strukturált `report` hang nélkül is visszatér.
H2 bemutatkozás, emberhez vitt beszámoló és H4/H5 hazatérés még nincs.

A voice külön fogyasztói kérésre aktiválható; indulása alapból `REQUEST_ONLY`,
nem indít ébresztős párbeszédet vagy mikrofoncapture-t. Wake-hez explicit
`R2B4_VOICE_WAKE_ENABLED=1` vagy `--wake` kell. A közös voice-owner szigorú
fél-duplex működése és a korábbi STOP-út megmarad;
részletek a [hang leírásában](PERCEPTION_AND_VOICE.md#voice-és-modellkapcsolat).

Motormentes evidence: production SDK/socket/worker teszt a teljes látogatással,
üres vagy forrást váltott újraészlelés, hibás végpóz, hanghiba, STOP, nested
TaskGraph JSON export/restore és lezárt döntési input replay.
A felhasználó által lefuttatott
[21:54-es élő próba](analysis/20261228_home_h1_live_followup.md)
(`ca5a8452b22e4107b4319102e256db52`) önellenőrzést, kezdőpózt/readinesst és két
befejezett cirkálást adott, de tárgylátogatást és tárgynév-kimondást nem.
Terminális eredmény: `FAILED / OBJECT_SOURCE_STARTUP_TIMEOUT` az új nézőpont
megfigyelésénél. A humán tapasztalat szerint a mozgás rendben volt, az elvárt
viselkedés nem teljesült. **A futás H1 eredménye FAIL.**
A [forrásalapú elemzés és javítás](analysis/20261228_home_h1_live_followup.md)
rögzíti a túl szűk `KNOWN` szűrést, a cirkálás közbeni feladatváltás hiányát és
az objektumválaszból kimaradt kép-időbélyeget. Ezek javítva, production wire-t
használó SDK/worker regresszióval; a régi kép snapshot-megújítással sem válik újjá.
A [22:12-es következő próba](analysis/20261228_home_h1_live_followup.md)
ugyanazzal a korábban indult public hosttal futott: az új kép-időbélyeg már
megjelent, de a 18 visszaépített stabil tárgyablaknál sem történt feladatváltás.
H1 ismét **FAIL**; a futás felhasználói STOP-pal zárult. A forrásazonosító eddig
a lemezt olvasta újra, így nem igazolta a betöltött owner verzióját.
A LIFE-azonosító most az egyes modulok betöltéskor rögzített hashét tartalmazza,
a Brainét is. Új HOME/HYPERACTIVE indítás előtt a módosított, még betöltött
ownert `LIFE_OWNER_SOURCE_CHANGED` hibával utasítja el, feladatcsere és
mozgás-előkészítés előtt; a tétlen public host újraindítása szükséges.
A [22:45-ös futás](../runtime/captures/v3_20261228_224557_2597_capture.mcap)
már friss kóddal futott; a környezeti hiba jelzése és a folytatás működött,
de a három friss/stabil tárgyablak mind natív STOP/HOLD alatt jelent meg.
A korai review-visszatérés javítva; a tényleges Brain review az eredeti
három ponton **3/3 feladatváltást kér**, eredeti STOP-evidence mellett.
A 20 s-os cirkálások közti 6–8 s újraindítási állás ritkítására a HOME
keresése alapból 60 s; új tárgy továbbra is megszakíthatja. A natív collision,
nullaparancs és lejárati hold megmarad. Az audiojob olvasási időtúllépése
az eredeti határidőn belül ismételhető, új beszédküldés nélkül.

A javítás utáni [23:11-es élő próba](../runtime/captures/v3_20261228_231157_11698_capture.mcap)
H0/readiness után 60 s-os cirkálást kért, de a hangfelismerő `állj` találatára
STOP-pal megszakadt. Új tárgylátogatásig nem jutott; a saját mozgási runtime
leállt. Ekkor a javítás utáni fizikai H1 és hallható tárgynév még **NOT PROVEN** volt.
A felhasználó téves felismerést jelzett; a helyi háttérbeli hang-STOP ezért
kapcsolható, alapértelmezésben OFF (`R2B4_VOICE_STOP_INTERRUPT_ENABLED=0`).

A [2026-12-29-i további négy HOME-próba](analysis/20261228_home_h1_live_followup.md)
már friss kóddal futott. A szék vizuális megnevezése saját audiojobbal `PLAYED`;
a felhasználó megfelelő beszédet és hallható TV-/kanapé-/székneveket igazolt.
A HOME cirkálás közben friss, forráshoz kötött vizuális felismerést is közölhet;
ha nincs távolságmérés, ezt jelzi. Ebből nem keletkezik teljesített látogatás
vagy tárgyhely. Bizonytalan beszéd-submitot ugyanarra a címkére nem ismétel.

A teljes H1-et két reprodukált hiba akasztotta meg: a canonical cancel eredménye
előbb ért a gyermekhez a YIELD-válasznál, illetve a cél elveszett az indulási
előkészítés közben. A worker most a normál cancel eredményét a változatlan
host STOP-igazolásig vezeti; más cleanup-hiba továbbra is végleges hiba.
A navigáció előkészítése megelőzi a végső friss célminősítést. Dispatch előtti
célvesztést a Brain csak friss canonical STOP, változatlan idle behavior és
generáció mellett hagyhat ki; végső admissionnél elveszett cél saját owneri
eredménnyel BLOCKED, majd új mérés követi. Frissességi és mozgási kapu nem lazult.
A négy futás teljes H1 eredménye **FAIL**; javítás utáni fizikai H1 **NOT PROVEN**.
Motormentes végállapot: **77 célzott / 24 alap / 34 release PASS**.

A [2026-12-30-i folytatás](analysis/20261230_home_hri.md) leválasztotta az
opcionális HRI-t, megtartotta a szigorú fél-duplex és STOP-utat, és naplóalapú
helyi beszámolót adott. A HRI nélküli H0 elindult; a következő, hangos futás
mozgást és humán visszajelzéssel hallható/érthető tárgyközlést adott, teljes
látogatást még nem. Az elhalt SLAM-endpoint, elakadt frontier-child és a
publikált command utáni diagnosztikai várakozás célzott javítást kapott.
Az aktív megközelítés közbeni célvesztés most is ownerrel és friss STOP-pal
zárható BLOCKED-ra; a HOME nem vár feladatváltás utáni általános beszédre.
A javítás utáni harmadik próba H0 előtt Pico-feedback-hiány miatt STOP-pal
lezárt. Az aznapi három H1-próba **FAIL**, az utóbbi célvesztési javítás
fizikai H1-eredménye **NOT PROVEN**. H2 és H4/H5 továbbra is nyitott.

A megadott [18:19-es futás](../runtime/captures/v3_20261230_181906_12141_capture.mcap)
H0-t, kezdőpózt, cirkálást és tárgyközléseket adott, teljes látogatást nem.
A tévé és a szék a dispatch előtt, rövid range-lejáratnál végleg kimaradt;
a terminális hiba `NO_LIVE_RUNTIME_STATUS`. **H1: FAIL.** A capture strukturálisan
ép, de a public eseménystream veszteséges. A felhasználó kérésére az új
megközelítés térképi tárgyhelyet követ. Production SDK/worker teszt igazolja a
képi kiesés melletti térképi megközelítést, a kötelező újraészlelést és a
scope-váltás/elmozdulás utáni leállást. A futás eredeti adatain végzett szűk
offline újraszámítás a tévé korábbi kiesési pontján megtartja a térképi célt;
ez nem az új működés fizikai bizonyítéka. Részletek az
[aznapi feljegyzésben](analysis/20261230_home_hri.md#1819-es-folytatás--térképi-tárgymegközelítés).
A térképi H1 fizikai eredménye **NOT PROVEN**; a futásvégi státuszhiány konkrét
oka továbbra is nyitott.

A [2026-12-31-én motormentesen lezárt stabilizálási szelet](analysis/20261231_home_stabilization.md)
a december 30-i hat későbbi MCAP alapján két célzott javítást rendezett:
a Nav2/Following/SLAM élő státuszok a meglévő privát tmpfs-útvonalat használják,
az `observe_objects` pedig friss eredeti mérést követel. A Brain az activity
közben frissen elfogadott vizsgálati eredményt ugyanahhoz az activityhez köti;
a beszédre várás nem járatja le utólag. Másik activity ezt nem használhatja fel.
A hibás általános vizsgálat 69 eredeti snapshotjának szűk újraszámítása sikeres,
az alapkapu 24/24 és a release 34/34 PASS. Új élő próba nem történt;
a kért RC 60 s / HOME 300 s hang nélkül / HOME 300 s hanggal sorozat és a
javítások utáni fizikai H1 továbbra is **NOT PROVEN**.

## Elvárt működés

A robot önellenőrzéssel indul, érvényes lokalizációt szerez és rögzíti a
kezdőpózt. A tényleges készenléttől számított **300 s munkafázisban** a friss
észlelések, a meglévő tudás és a saját eredményei alapján választ otthoni
feladatot. A térképezés/lokalizáció, környezetfigyelés és kommunikáció a
tevékenységekkel együtt működik, saját erőforrásigényekkel.

A robot a szoba felismerhető, elérhető tárgyait egyenként felkeresi. Tárgyhoz
megközelítés, felé fordulás, új megfigyelés, nevének kimondása és szemantikus
térképi megjegyzése tartozik. Az észlelés után a megközelítés a minősített
térképi tárgyhelyet használja; a képből eltűnés önmagában nem törli a célt.
A cél **1,0 m** tárgytávolság; a fejlesztési
kiinduló tolerancia **±0,2 m és ±15°**. A tényleges pozíció-/távolságmérés és
a felhasználó megfigyelése külön bizonyíték. Elérhetetlen, mozgó vagy elveszett
cél kihagyható, indokolt eredménnyel. A robot ugyanazt a tárgypéldányt a
futásban egyszer járja végig; két külön szék két külön cél.

Ismeretlen embernél a robot friss, kötött észlelésből megközelít, üdvözöl,
megkérdezi a nevét, meghallgatja és megjegyzi a választ. Egy emberhez egy
futásban egyszer kezdeményez bemutatkozást. A ruhaszín, trackfolytonosság és
térbeli mozgás együtt segítse a futáson belüli társítást; az opcionális
hangszín későbbi kiegészítés, nem az első szelet előfeltétele. Ruhaszín nem
biztos személyazonosság: hasonló öltözet, takarás vagy forrásváltás esetén
bizonytalanságot kell kezelni, nem neveket összecserélni. A név emberi válaszhoz
és friss személyhez kötött állítás; restart utáni felismerés ebből nem következik.

A kommunikáció változatos, érthető és eseményhez kötött: mit lát, mihez indul,
mit jegyzett meg, mi sikerült, mi maradt ki és miért. Új tény nélkül ne ismételje
a felfedezési szándékot vagy ugyanannak az embernek a névkérését. A `PLAYED`
kézbesítési bizonyíték; a hallhatóságot a fizikai próba külön értékeli.

300 s után új tárgylátogatás vagy bemutatkozás már nem indul. A robot
korlátozott ideig embert keres. Ha talál, friss cél alapján **1 m-re megközelíti,
felé fordul**, és tényszerűen elmondja, mit csinált, mit látott és kivel
találkozott. Ezután visszatér a kezdő **x/y/yaw** pózhoz. Ember hiányában rövid
helyi összegzés után tér vissza. A beszámoló és visszatérés külön bounded
lezárási szakasz: a teljes futás hosszabb lehet öt percnél. Kezdeti keret
emberkeresésre 30 s, megközelítésre 45 s, beszámolóra 60 s, visszatérésre 90 s;
ezeket a konkrét fizikai tapasztalat alapján kell beállítani, nem sikert várva
korlátlanul hosszabbítani.

## Meglévő ownerek és szükséges funkcionális bővítések

| HOME eredmény | Meglévő út, első forrás | Konkrét fejlesztési igény |
| --- | --- | --- |
| Önálló otthoni feladatválasztás | [hyperactive_life](../robot_skills/hyperactive_life.py), [BrainCore](../r2b4_orchestration/brain_core.py), [LocalTaskPlanner](../r2b4_orchestration/local_task_planner.py), [TaskGraph](../r2b4_orchestration/task_graph.py) | `home_life` főskill, otthoni célok és munkafázis/lezárás ugyanazon Brain-goalon; közös életciklus újrahasználata. |
| Kezdőpóz és visszatérés | [SpatialService](../r2b4_orchestration/spatial_service.py), [teach_place](../robot_skills/teach_place.py), [go_to_place](../robot_skills/go_to_place.py), [SLAM owner](../tools/slam_toolbox.py) | Futáshoz kötött teljes kezdőpóz, frame-/map-/odometria-azonosság, tényleges visszaérkezés. |
| Tárgylátogatás | [ObjectPerception](../r2b4_perception/object_perception.py), [ObjectMemory](../r2b4_orchestration/object_memory.py), [approach_object](../robot_skills/approach_object.py), [navigate_object](../r2b4_orchestration/behavior_system.py), [observe_objects](../robot_skills/observe_objects.py) | Következő még fel nem keresett példány; végső célirány/yaw, 1 m standoff, újrafelismerés, magyar név és mentés utófeltételei. |
| Egyszeri emberi bemutatkozás | [PersonIdentity](../r2b4_orchestration/person_identity.py), [follow_person](../robot_skills/follow_person.py), [face_person](../robot_skills/face_person.py), [teach_person](../robot_skills/teach_person.py), [listen](../robot_skills/listen.py) | Ruhaszín-megfigyelés a meglévő vision/tracker útban; bizonytalan futáson belüli társítás, friss célhoz kötött névkérdés/válasz és egyszeriség. |
| Beszámoló és együttműködés | [HRI audio](../r2b4_orchestration/hri_audio.py), [voice service](../r2b4_voice/voice_service.py), [World](../r2b4_orchestration/world_model.py), [search_person](../robot_skills/search_person.py) | Ownerrel igazolt eredményekből helyi összegzés; lezárási emberkeresés és célhoz fordulás a visszatérés előtt. |
| SDK, worker és minősítés | [Robot SDK](../r2b4_orchestration/robot_sdk.py), [runtime](../r2b4_orchestration/robot_runtime.py), [skill library](../r2b4_orchestration/skill_library.py), [tesztpolitika](PYTEST_POLICY.md) | Katalógus/grant csak a ténylegesen használt képességekre; célzott production SDK/worker teszt, megfelelő replay/sim, külön fizikai elfogadás. |

A `home_life` a `hyperactive_life` képességeire épül. A közös mechanizmust
az eddigi ownerben kell fejleszteni; új executive, második tracker, világmodell,
geometriai térkép, lifecycle-manager vagy motion-authority nem készül.
Csak konkrét HOME feladat vagy bizonyított működési/biztonsági hiba indokol
SDK-, algoritmus-, csomag- és ownership-változást. Új driver/algoritmus előtt
célzott hivatalos forrásellenőrzés szükséges. PASSIVE/ACTIVE/CUSTOM, általános
robot-framework és korábbi GOLDEN-kapuk újbóli lezárása nincs a scope-ban.

## Állapot, azonosság és bizonyítható eredmény

- A Brain a cél-/terv-/cursor-owner. A World és meglévő személy-/tárgymemória
  tárolja az entitásokat, kapcsolatokat és eredményepizódokat. A munkafázis
  ugyanahhoz a run-idhez tartozik; nincs második mutable „feldolgozott célok” lista.
- Tárgy-egyszeriséghez osztálynév helyett példányazonosság, hely és folytonosság
  kell. Új tracker-id önmagában nem új tárgy; bizonytalan társítás nem válhat
  automatikusan új tartós entitássá. A stabil tárgyhely szemantikus bejegyzés,
  a geometriai térképet továbbra is a SLAM Toolbox írja.
- A bemutatkozás eredményében különüljön el a megközelítés, üdvözlés,
  névkérdés kézbesítése és elfogadott válasz. Timeout/csend/félrehallás esetén
  maradhat ismeretlen a név; ne fusson újra az egész találkozás minden döntésnél.
  Több ember beszéde nem köthető automatikusan az éppen kiválasztott személyhez.
- A normál SLAM térképezés/lokalizáció futás közben működik. A mentett térképhez
  kötött hely és a jelen futás odometriájához kötött kezdőpóz külön érvényességi
  scope; egyiket sem szabad a másikként használni. Térképmódváltás és új mentett
  térkép kiválasztása ne legyen minden feladatváltás része.
- Beszámolóba csak tényleges észlelés, elfogadott név és ownerrel igazolt
  eredmény kerüljön. A kihagyás és bizonytalanság is eredmény, nem kitalált siker.
  A visszatérésnek önálló utófeltétele van; Python `SUCCEEDED` nem elég.
- STOP/cancel/fault/ownerhalál lezárja a munkát és a saját erőforrásigényeket.
  Ilyenkor beszámolóhoz odamenés vagy hazatérés sem indul automatikusan.
  Restart nem folytathat régi TaskGraph-ot vagy anonim személyazonosságot;
  az érvényes tartós tárgy-/helytudás megmaradhat.

## Megvalósítási szeletek és elfogadási pontok

| Szelet | Látható eredmény | Célzott ellenőrzés |
| --- | --- | --- |
| **H0 — futáskeret és kezdőpóz** | `home_life` a közös SDK/Brain úton elindul; új önellenőrzés, readiness és érvényes kezdőpóz után kezdi a munkaórát. | Kontrollált ownerrel teljes SDK/worker út; STOP/restart nem folytat, megszakadt nested TaskGraph export/restore JSON-képes marad, minden saját igény lezárul. |
| **H1 — egy teljes tárgylátogatás, majd több példány** | Megkeres → megközelít → felé fordul → újraészlel → megnevez → megjegyez; következőként másik példányt választ. | Előbb egy működő függőleges szelet; utána ≥3 felismerhető tárgy, két azonos osztályú példánnyal, egyszeriség és elmozdított/eltűnt/elérhetetlen cél. A 3 tárgy próbahelyzet, nem production bemutatósorrend. |
| **H2 — emberi találkozás és név** | Friss személyhez egyszer odamegy, köszön, nevet kér és megjegyzi; ruhaszín segíti a társítást. | Két ember, hasonló ruházat, takarás, névválasz és csend; nevet nem cserélhet össze, forrásváltás nem éleszthet régi kötést. |
| **H3 — informatív helyi kommunikáció** | Észlelés, szándék, megjegyzett tudás, eredmény és probléma releváns, ismétlésszegény közlése. | Mozgás melletti audio és saját hangra reagálás ellenőrzése; tényszerűség, egyszeri kérdés, timeout és fél-duplex névválasz. |
| **H4 — 5 perc utáni lezárás** | Új munka megszűnik; bounded emberkeresés, 1 m-es szembefordulás és beszámoló, majd teljes kezdőpózra visszatérés. | Ember jelen/hiányzik/elveszik; korlátozott keresés és visszatérés; map-/odometriaváltás és STOP esetén nincs kitalált hazaérkezés. |
| **H5 — integrált otthoni próba** | 300 s érdemi munkafázis és lezárás a fenti funkciókkal, párhuzamos érzékeléssel és kommunikációval. | Kifejezetten engedélyezett fizikai próba, eredeti MCAP és humán értékelés; feladat-/példány-/név-/póz-eredmények, erőforrásterhelés és tényleges korlátok. |

Minden szeletnél az adott működési kérdéshez legolcsóbb meglévő eszköz kell.
Érdemi kód/config után célzott ellenőrzés és `./r test`; közös command/safety/
composition határ módosításakor `./r test release` is. A teszt és replay az
adott lezárt határt igazolja, nem fizikai pontosságot. A HOME funkcionális
elfogadása a megvalósult feladatokból és humán tapasztalatból áll; a régi GOLDEN
K01–K15 teljesítése nem új automatikus előfeltétel. Ismert hibát nem minősítünk át.

## A következő session konkrét belépője

Olvasd az [AGENTS](../AGENTS.md) szabályait, ezt a lapot és a
[GOLDEN lezárását](AGENTIKUS_KEPESSEGEK.md), majd `git status --short`.
Őrizd a working tree módosításait; commit/push csak külön kérésre.
A H0/H1 érintett útját szűken kövesd: symbol → hívó → production bekötés →
aktív config → célzott ellenőrzés. Ne indíts új általános auditot vagy roadmapet.

A H0 és egy H1 tárgylátogatás első implementációja elkészült a fenti scope-ban.
A következő cél a fizikai H0/H1 próba és a több példányra vonatkozó elfogadás:
futáskeret, érvényes kezdőpóz, egy friss tárgy teljes meglátogatása és
valós eredményének visszaadása a Brainnek. A sorrendet és a legkisebb szükséges
strukturális változást a source alapján válaszd; a teljes HOME tervet ne váltsa
fel új infrastruktúra-program. Az itt még nem implementált részek a H0–H5
táblában maradnak nyilván. Új sessionben az élő mozgáshoz külön kifejezett
felhasználói engedély kell; a korábbi GOLDEN-futások engedélye nem bootengedély.
