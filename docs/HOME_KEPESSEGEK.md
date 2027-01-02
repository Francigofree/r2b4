# HOME roadmap — otthoni robottevékenységek

**2027-01-01 · Egyetlen aktív roadmap és új session-belépő.**
[AGENTS](../AGENTS.md) · [Robotalkotmány](../ROBOT_ALKOTMANY.md) ·
[GOLDEN lezárás és elfogadott alap](AGENTIKUS_KEPESSEGEK.md) · [Eszközök](TOOLS.md)

**Aktuális prioritás: H2 emberi találkozás, a HOME GOLDEN alap megőrzésével.**
A felhasználó a **13:59-es HOME futást GOLDEN-ként elfogadta**: természetes,
szakadozásmentes mozgás, érthető kommunikáció, tárgykeresés, összegzés és
hazatérés. Ez humán funkcionális elfogadás; a régi K01–K15 mérési verdictet
nem módosítja. Az [egyszerű, általános HRI-protokoll](HRI_PROTOCOL.md) és
az LVL1 `approach_person` / `ask_person_name`, LVL2 `meet_person` szoftveres
szelete implementált. A HOME új látható személyhez kezdeményez találkozást;
ha nincs új ember, az eddigi tárgy-/riport-/visszatérési viselkedés marad.
Az új H2 fizikai elfogadása a külön futás eredményéhez kötött. A [18:05-ös H2-hiba és javítás](analysis/20270101_home_h2_followup.md) az eredeti MCAP-ból követhető.

A H2-höz kapcsolódó [ownership-tisztítás](analysis/20270101_skill_ownership.md)
a két LVL2 saját, önálló SDK-receptjébe viszi a feladatspecifikus folyamatot
és részállapotot. A HOME/LIFE tevékenységreceptjeit és lezárását a saját LVL3
programjaik birtokolják; a központi policy/futtató katalógusból delegál.
Új funkcionális skill hozzáadása nem igényelhet feladatspecifikus központi ágat.
Az egyetlen Brain goal/cursor és a kanonikus STOP-életciklus megmarad.
A bővítési szerződést egy harmadik, csak fixture-ben deklarált skill
SDK/socket/worker regressziója védi; a tárolás közbeni STOP és a sikertelen
completion-mentés külön ellenőrzött határ. Ez motormentes bizonyíték:
az új H2 fizikai találkozás továbbra is **NOT PROVEN**.

A 2027-01-01-i motormentes ownership-ellenőrzés: **PASS**. Az új skill és
HYPERACTIVE terv/replay határ 20, a HOME/HRI/memória 69, az aktív
SDK/Brain/Planner/alapskill út 154 sikeres célzott esetet adott.
`./r test`: **24 PASS**; `./r test release`: **35 PASS**, benne a katalógusból
bővíthetőség új kötelező szcenáriójával. A [részletes ownership-leírás](analysis/20270101_skill_ownership.md#ellenőrzési-határ)
megadja a mérési határt és a logokat. Új élő mozgás ebben a szeletben nem indult.

A felhasználó a
03:14-es visszatérést kifejezetten jónak értékelte (humán becslés: kb. 3,4 cm,
5–20°). Az eredeti friss térképi végpóz 4,83 cm / 4,76° eltérést adott;
a két mérési mód külön bizonyíték. A következő fejlesztés a mozgás közbeni
megszakítások és a tárgytevékenységek minősége, nem új lezárási program.
A [03:14-es adatokra épülő stabilizáció](analysis/20270101_home_motion_stabilization.md)
natív LiDAR-STOP-ot és a Nav2 akadálytörlését azonosította: a tervezőmargin
12 cm, a körvonal alatti akadálytörlés kikapcsolva, a végső védelem változatlan.
A tárgylátogatások megközelítési és vizsgálati szakaszán háttérben készülő,
beszédes nevű fényképek alapértelmezésben a projekt `pic/` könyvtárába kerülnek
(`/home/alba/project_r2b4/pic`), eredeti kamerametaadatokkal.
A kamera névleges mountja a felhasználó becslése alapján 21 cm / +10° felfelé.
Az utolsó, 13:31-kor indított rövid kör egy tartós látogatással, három mentett
fotóval és `SUCCEEDED/CLOSED` eredménnyel zárt. A visszatérés becsült eltérése
2,64 cm / 3,13°; a felhasználó külön **kb. 1 cm-es, tökéletes hazaérést,
élőben ELFOGADVA** eredményt jelzett. **H4 aktuális fizikai elfogadás: PASS.**
A korábbi 120 s-os hangolási kört érezhetően simábbnak látta. Maradó cél a
hosszabb munkafázis mozgásminősége, a rövid availability-várakozások és a
tárgyhely-változás miatt kihagyott megközelítések minőségi javítása.

A felhasználó a GOLDEN működési alapját elfogadta. A következő session feladata
a **`home_life`** megvalósítása: értelmes otthoni tevékenységek a már működő
robotikai és kognitív képességekkel. A `home_life` H0/H1 első szelete implementált és védett LVL3 katalóguselem;
H3-ból naplóalapú helyi beszámoló is működik. Az LVL0–LVL3 katalógus, a közös
LVL2 `visit_object` és a H4 bounded kezdőpózra visszatérése implementált;
H1-M-ből a tartós tárgyazonosság, dátumozott eseményarchívum és új észlelés
nélküli, mentett térképi tárgyfelidézés is implementált, motormentes scope-ban.
A 03:05-ös, hang nélküli 60 s-os körben két tartós látogatás és a kezdőhelyre,
kezdőirányba visszatérés sikerült, humán megerősítéssel; a becsült végpóz eltérése
4,7 cm / 1,14°. Ez a rövid H4-szelet fizikai sikere. A teljes 300 s-os HOME
lezárása még nem igazolt: a legutóbbi hosszú próba megközelítéskor megszakadt.
Az emberi találkozás szoftveres szelete elkészült; az emberhez vitt beszámoló még fejlesztendő.
Autostart/deploy vagy bootváltozás nem történt.

## Aktuális implementáció — H0/H1 első szelet

A [home_life](../robot_skills/home_life.py) és a HYPERACTIVE ugyanazt a
[közös worker-életciklust](../r2b4_orchestration/life_execution.py), Brain-goalt és
TaskGraph-ownert használja. A LVL3 szakmai döntéseit a saját `Program`, a LVL2
folyamatát a saját `Task` adja; a
[LifePolicy](../r2b4_orchestration/life_policy.py) felügyel és delegál.
A közös futtató a Brain szűk, futáshoz kötött goal-API-ját használja.
A host az invokáció admissionjét, lineage-ét és
cleanupját kezeli; nem épít második feladatmemóriát vagy cursort.
A HOME friss natív önellenőrzés és navigációs readiness
után a meglévő GoalOriginben rögzíti a teljes, minősített SLAM-térképi kezdőpózt.
A SpatialService friss lokalizációt, runtime-/boot-/odometria-kötést és pontos
map-/gráfrevízió-/SLAM-session azonosságot követel. Mapping közben a null
gráfrevízió ugyanazon élő SLAM-sessionben használható; ez futáspóz, nem mentett
hely vagy restart után folytatható feladat. Átmenetileg hiányzó térképi kontextus
az eredeti H0-readiness keretében várakozik, munkaóra és pozitív parancs nélkül.
Csak a minősítés után indul a 300 s-os munkaablak.

A meglévő ObjectMemory stabilitási evidence-ével minősített friss tárgyhoz és
érvényes térképi tárgyhelyéhez a `visit_object.Task` saját
`approach_object → inspect_object → speak` gráfot ad (`skill.visit_object` v5).
A megközelítés az észlelés után a tárgy térképi helyéhez kötődik, nem igényli a
folyamatos képi láthatóságot vagy a kamerás range folyamatos megújulását.
Mentett térképnél az eredeti map/revision-kötés él; mapping közben a
`RUN_MAP` tárgyhely az eredeti runtime-, boot-, SLAM-/odometria-session- és
folytonossági scope-ban használható. A null revízió nem mentett térkép.
A SpatialService friss lokalizációt követel; scope-váltás vagy igazolt
elmozdulás érvényteleníti a célt. Restart nem éleszti újra a futástérképi helyet.
A megközelítés névlegesen 1,0 m-re, a tárgy felé néző yaw-val tervez.
Friss natív pózból 0,7–1,6 m közelség és legfeljebb 35° irányeltérés már
használható nézőpont: itt canonical STOP-pal befejezheti a navigációt, és ha
már induláskor ott áll, nem kér új mozgást. A meglévő akadály- és safety-kapuk élnek.
Az 1,2 s-os első megfigyelés után szükség esetén bounded célfenntartás és két
kis nézőpont következik, közös 30 s-os keretben. Friss tárgyészlelés kell. Új track is jó,
ha a meglévő ObjectMemory egyértelműen az eredeti, legfeljebb 0,6 m-rel változott
landmarkhoz köti, azonos kamera-/tracker-generációban és odometriaepochban.
Hiányzó vagy bizonytalan újraészlelés `UNCONFIRMED` kísérlet; a robot folytathatja
a munkát, de nem állítja, hogy felismerte és megnevezte a tárgyat.
Az LVL2 a World-ownerrel futásepizódot és magyar névvel helyhez kötött
szemantikus megjegyzést ír; a sikeres skillvisszatéréshez tartós mentés is kell.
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

Az egyszeriséget World-futásnapló őrzi (legfeljebb 16 kísérlet), elsődlegesen
tartós landmark-ID-val; régi, ID nélküli kísérlethez marad a konzervatív helyegyezés.
A sikeres tárgy egyszeri marad. Sikertelen kísérlet után ugyanahhoz a landmarkhoz
legfeljebb egy új próba választható, legalább 30 s elteltével és azóta készült,
500 ms-nál frissebb, canonical társítású képi/range-észlelésből. Emléklekérdezés
és puszta időmúlás nem nyit új próbát; a korábbi eredmény és hely megmarad.
Közeli azonos tárgyak fizikai szétválasztása, a ≥3 tárgyas próba és fizikai pontosság még
nincs igazolva. Térképi scope-/hely-/stabilitásváltozás tervrevízióval kihagyható;
a képi forráskötést az érkezés utáni újraészlelés ellenőrzi. Az
engedett navigációs kudarc a meglévő STOP-pal igazolt BLOCKED útba kerül.
Más hiba megszakítja a futást. A munkaablak végén STOP után a worker lezárja
a saját tárgyfigyelő-sessionjét, még a riport és visszatérés előtt. A már nem
igényelt kamera-/Following-számítás a meglévő ownerben elengedhető; más fogyasztó
igénye és a navigáció megmarad. A szolgáltatás teljes teardownjára nem vár.
A H3 első helyi lezáró beszámolója a World ugyanazon futásnaplójából sorolja fel
a ténylegesen meglátogatott tárgyakat és a kimaradt kísérletek számát; eredmény
nélkül nem állít látogatást. A strukturált `report` hang nélkül is visszatér.
H2 bemutatkozás a közös Brain-receptben működik; az emberhez vitt beszámoló még nincs. Normál ablakvég után
a HOME helyi beszámolót, majd legfeljebb 90 s-os visszatérést kér az eredeti
x/y/yaw pózhoz. `return_to_start=false` célzott, hazatérés nélküli H1-próbára való.
A visszatérés saját host-behaviorének friss végpóza legfeljebb 0,2 m / 15°
eltéréssel igazolandó. Scope-vesztés, hiba vagy STOP nem indít hazatérést.
A pontos natív céltoleranciák megmaradnak. Natív siker, de szigorúbb általános
`NAV2_SUCCESS_UNCONFIRMED` kapu esetén a HOME csak az eredeti mission,
azonos scope és 500 ms-nál frissebb elfogadott globális fix mellett zárhat
a fenti H4-végpózfeltétellel; egyéb HOLD vagy régi fix nem siker.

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
mozgás-előkészítés előtt. A 2027-01-01-i host-életciklus ezt a tétlen határon
automatikus, tartós checkpoint utáni interpretercserével oldja meg; a védelem
megmarad, aktív munka mellett várakozik. Részletek a
[publikus rendszer leírásában](PUBLIC_ROBOT_SYSTEM.md#összeállítás-és-végrehajtás).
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
fizikai H1-eredménye **NOT PROVEN**. Akkor H2 és H4/H5 még nyitott volt; a jelenlegi visszatérési szeletet a hierarchia fejezet írja le.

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

A [2026-12-31-i hierarchikus fejlesztés és élő próbák](analysis/20261231_skill_hierarchy_home.md)
a meglévő katalógust LVL0–LVL3-ra rendezte, és a közös Brain-receptből közvetlenül
hívható `visit_object` feladatot, valamint bounded kezdőpózra visszatérést adott.
A 60 s-os RC-program lezárult, a humán visszajelzés szerint folyamatosan, szépen
cirkált; közben safety-HOLD-ok is voltak. A hang nélküli HOME H0/origin/cirkálás
után tárgymegközelítésig jutott, majd érkezési toleranciahiba után a BLOCKED
célazonosság-ellenőrzésén elbukott (**H1 FAIL**). A dispatch-elt térképi cél
ellenőrzése és a friss STOP-pal igazolt toleranciahibás kísérlet kihagyása javítva;
a hibás/stale póz és a sikertelen látogatás továbbra sem lesz siker.

Az életszerű nézőponttal futó következő hangos körben az owner **3 teljesített,
3 PLAYED-del megnevezett látogatást** és egy UNCONFIRMED kísérletet rögzített.
A humán megfigyelés felismerést, navigálást, tárgyneveket, sikeres célba érkezést
és záró beszámolót igazolt; a megközelítés minősége még javítandó.
A teljes HOME-futás a visszatérés kezdetén FAILED lett: a folyamatos
origin-ellenőrzés a natív HOLD-ot hibásan a kezdőpóz érvénytelenségének vette.
Az új kérés readiness-kapuja megmarad, menet közben külön scope-ellenőrzés és
a meglévő natív kimeneti kapu él. Részletek és a következő próba eredménye az
[élő feljegyzésben](analysis/20261231_skill_hierarchy_home.md).

A viselkedés minőségének iterációjához a meglévő MCAP-rögzítésre épülő
`./r mcap activity CAPTURE --output tmp/egyedi-vizsgalat` ad offline,
szűrhető mozzanat-idővonalat, activity-eredményeket, megközelítési méréseket,
beszéd-visszaigazolásokat és becsült pályát. Eltérések vizsgálatához az eredeti
message-id és idő visszakereshető; az adatvesztés és a hiányzó határ látható.
Az ismételt, változatlan behavior-kötés nem ír új Brain-transitiont; a tényleges
választás/eredmény megmarad. Nincs második executive vagy rögzítési owner.
A rövid következő élő kör már a cirkálásnál eszköz-HOLD-ba került:
`PICO_FEEDBACK_UNAVAILABLE` és stale/pending helyi odometria, majd FAILED.
Ebből nincs visszatérési bizonyíték. A következő fizikai iteráció előtt a
Pico-visszajelzés kiesésének konkrét okát kell tisztázni; a szoftveres
visszatérési javítás célzottan ellenőrzött, fizikai eredménye **NOT PROVEN**.

## H1-M — hosszú távú memória, 2026-12-31

Az egyetlen szemantikus authority a [PublicWorldModel](../r2b4_orchestration/world_model.py).
Az ObjectMemory társítja a tárgypéldányt, a SpatialService minősíti a hely
használhatóságát, a LifePolicy a Brain goalján választ feladatot; a host a meglévő passzív íróba köti
a tárolást. Az élő `object_position`, az utolsó ismert `object_landmark` és a
történeti esemény külön nézet (`memory_view`). A térkép ownere marad a SLAM Toolbox.

A meglévő `runtime/public_world/state.json` mentése atomikus csere, fájl- és
könyvtár-fsync után sikeres. A `world.save` az új eseményarchívum tranzakcióját
is lezárja; hiba `MEMORY_ONLY` és explicit ok. Az 5 s-os háttérmentés nem az
utolsó öt másodperc áramszüneti garanciája. Restore megőrzi az eredeti bootot,
mérési időt és scope-ot; aktív cél nem folytatódik.

A látogatási megjegyzés és egyszeriség a tartós `object_landmark:*` ID-hoz
kötődik. Új track csak egyetlen, 25 cm-en belüli helyegyezéssel, az 50 cm-es
jelöltkörzet másik jelöltje nélkül társítható. Külön, együtt észlelt székek
külön példányok; követett elmozdulás ugyanazt az ID-t frissíti `MOVING`, majd
új stabil helyre. Generációváltás új stabilitási bizonyítékot kíván.
Bizonytalan közeli vagy korábbi, távoli azonos osztályú emlék mellett az új
észlelés `AMBIGUOUS`/`UNRESOLVED` társítás, jelölt-ID-kkel; a régi helyét nem
írja felül. Új együttészlelés vagy egyértelmű helyegyezés oldhatja fel.
Külsőleg azonos, észrevétlenül áthelyezett tárgyak globális fizikai
újraazonosítása nincs bizonyítva.

A [World saját archívuma](../r2b4_orchestration/world_memory.py)
`runtime/public_world/memory.sqlite3` alatt indexeli a szemantikus megfigyeléseket,
találkozásokat és tevékenységeredményeket. SQLite standard könyvtárral,
`synchronous=EXTRA`, korlátos batch és 512 KiB cache;
[hivatalos tartóssági szerződés](https://www.sqlite.org/pragma.html#pragma_synchronous).
Nyers szenzorfolyam nem kerül ide; változatlan tárgy-/találkozás-evidence
legfeljebb ötpercenként ismétlődik. A RAM állapot és rövid epizódgyűrű korlátos,
régebbi események lemezről lapozhatók. Hiány/íráshiba a `memory_status` és
`history_gap` alatt látható; a memória sora független a diagnosztikai queue-tól.
A meglévő, dátum nélküli emlék `UNDATED` marad. Új eseménynél a rendszer UTC
faliórájából és az eredeti mérési korból számolt dátum tárolódik, külön a
monotonic frissességtől; be nem állított óra dátuma hiány.

LVL0 `query_world(kind="memories", since_utc=..., until_utc=...,
after_sequence=...)`, LVL1 `remember_objects`/`approach_object`, LVL2
`visit_object(entity_id="object_landmark:...")`, LVL3 `home_life` és a meglévő
HYPERACTIVE ugyanazt a World/Spatial memóriát használja. A HOME új detekció
nélkül is kiválaszt érvényes mentett landmarkot: azonos `map_id`, pontos
gráfrevízió és friss lokalizáció kell. `RUN_MAP` restart után nem használható;
archív koordinátából nem lesz aktuális navigációs cél. Újrafelismeréshez az
érkezés utáni friss kép/range és ugyanazon tartós ID-hoz kötött új társítás
kell az aktuális forrásgenerációból. Hiány esetén `UNCONFIRMED`, a régi emlék marad.

[Motormentes ellenőrzés](../tests/packs/feature/test_home_long_term_memory.py):
külön folyamat mentés utáni szabálytalan kilépése és kisebb monotonic órájú
új boot; két szék, hely és esemény felidézése; új trackerrel társítás;
elmozdítás/bizonytalanság; három nap 660 eseménye nyolcelemű RAM-gyűrű mellett;
SDK/socket/worker látogatás üres induló jelenetből, pozitív/hiányzó új
megfigyelés és lezárt policy-input replay. Ezek szoftveres eredmények.
**Valódi teljes kikapcsolás, lokalizálás és fizikai visszakeresés: NOT PROVEN.**
A H1-M fizikai elfogadás után a következő HOME funkció a H2 találkozás, majd
az emberhez vitt H4-beszámoló; ezeket az alábbi aktív prioritás őrzi.

## H3 helyi beszámoló és ownership-rendezés — 2027-01-01

A LVL1 [report_home_run](../robot_skills/report_home_run.py) a meglévő LVL0
`query_world` és opcionális `speak` útját használja. A policy a Worldban rögzíti
a lezárt munkafázis summaryját; a magyar riport és hangkézbesítése a skillben
készül, a goal nem tárol második riport-/látogatáslistát. A HOME és a véges
`visit_object` normál lezárása ugyanazt az eljárást hívja.

```python
report = await robot.skill.invoke("report_home_run", run_id="KORABBI_RUN_ID", announce=False)
```

A konkrét `home:run:ID` ledgerét használja. Restart és RAM-eviction után ugyanaz
az eredmény az eredeti World-eseményarchívumból is felidézhető. A korábbi ledger-
verziókat nem fűzi össze; az utolsó summary és ledger számainak egyezniük kell.
Hiányos ledger, ismeretlen/nem lezárt futás vagy levágott/hibás archívum explicit
hiba, nem bizonyítatlan nulla látogatás. Az opcionális hanghiba a strukturált
riportot nem teszi sikertelenné; az `announcement` külön jelzi a kézbesítést.
Ez H3/memóriafunkció, nem H2 vagy emberhez vitt H4-beszámoló.
A 2027-01-01 00:36-os rövid élő futás előkészítés közben
`RUNTIME_READY_TIMEOUT` hibával lezárt (0 tick / 0 activity); H1/visszatérés
nem igazolt. Saját worker/runtime cleanup történt. Ugyanezen ABORTED futásról
az új skill motormentesen, tényszerű nulla látogatásos riportot adott.
Az [audit és mérési határ](analysis/20270101_high_level_ownership.md) rögzíti a
host-/Brain-problémák forrásbizonyítékát és a refaktor ellenőrzését.

A [2027-01-01 01:11-es élő folytatás](analysis/20270101_home_return_command.md)
300 s munkafázist, két tárgymegközelítést, egy teljesített/PLAYED-del megnevezett
látogatást és tényszerű helyi beszámolót adott. A tévé újraészlelés/range nélkül
UNCONFIRMED maradt; a teljesített cél `toilet` címkéjének fizikai helyessége
külön humán ellenőrzést kíván. A teljes futás **FAIL**: a kezdőpóz kicsi negatív
exponenciális x értékét a navigációs CLI külön opciónak értelmezte, ezért a
parancsfolyamat még mission-publikáció előtt kilépett. Az eredeti command-log és
az eredeti originből futtatott parser-reprodukció ezt igazolja. A generált
float argumentumok most `--név=érték` formában jutnak a valódi CLI-hez;
command/mailbox/mission regresszió igazolja a teljes póz pontos megőrzését.
A lejárati teszt az aktuális policy-owner órájára átvezetve ismét elutasítja
a késői mozgást. **53 célzott / 24 alap / 34 release PASS**; új fizikai futás
nem indult, a javítás utáni visszatérés továbbra is **NOT PROVEN**.

A [2027-01-01-i öt futás összevetése](analysis/20270101_home_runs.md)
megőrizte a két hosszú kör egy-egy teljesített/PLAYED-del megnevezett látogatását.
A 01:43-as visszatérési mission már létrejött, de az elfogadott globális
SLAM-fixek kiesése miatt HOLD-ban maradt, majd felhasználói STOP zárta le.
A három rövid próbából egy kézi STOP, egy üres timeout és egy státuszhiány.
Egy új, hang nélküli élő próba konkrétan reprodukálta a státuszkiesési abortot:
a natív tickek mellett a passzív státuszírás több mint egy másodpercet késett.
A LIFE most hiányzó státusznál nem választ új feladatot; az explicit WAITING
választ legfeljebb 3 s-ig, az eredeti munka-/lezárási ablakban várhatja újra.
A futó activity review-ja nem módosít tervet a rés alatt. Friss adat után az
eredeti generáció- és admission-kapuk élnek; STOP/yield/outcome továbbra is
friss natív bizonyítékot kíván. A cirkálás késői állapotolvasása is csak az
eredeti behavior és határidő alatt ismételhető. Ez nem oldja fel a globális
lokalizáció követelményét és nem igazol fizikai hazaérkezést.
A javítás utáni hang nélküli, 300 s-os munkafázis lefutott: egy tartósított
széklátogatás, egy UNCONFIRMED kísérlet és helyi riport; a visszatérési mission
`NAV2_FAILED`-del zárt, saját cleanup után aktív runtime nem maradt.
**Teljes HOME: FAIL; fizikai visszatérés: NOT PROVEN.** Az új hat regresszió,
a rögzített választási input replayje, a 24 alap- és 34 release-teszt PASS/MATCH
a saját scope-jában. A visszatérés további fejlesztését az
[új élő folytatás](analysis/20270101_home_return_map_origin.md) rögzíti.
A Nav2-telemetria most a terminális action-státuszt, hibakódot és célazonosságot
is megőrzi. Az új rövid körben három látogatás és sikeres Nav2-visszatérés után
a helyi origóhoz mért eltérés még 33 cm volt: az odometriai cél dispatchkori
térképi átszámítása és a későbbi helyi érkezési ellenőrzés eltért.
A HOME ezért induláskor SLAM-térképi pózt köt a fenti scope-hoz, és ugyanabban
a frame-ben ellenőrzi a visszatérést. Térkép-/sessioncsere hibát ad; nincs
lokális fallback, utólagos újraankorozás vagy lazább érkezési tolerancia.
Átmeneti globális HOLD változatlan identitás mellett megengedett; dispatchhez
és érkezéshez ismét minősített póz kell. A késői SLAM-késleltetés miatt a natív
scan-időköz és TF-horizont célzott beállítást kapott, frissességi lazítás nélkül.
A 02:52-es körben három látogatás után 105-ös progress-hiba maradt; a humán
megfigyelés szabad pályát és a kezdőhely előtti 65–70 cm-es megállást igazolt.
A fölösleges tárgyfigyelő munkafázis utáni igénye is elengedve. A javítás utáni
03:02-es hosszú próba egy látogatás után `LIFE_BLOCKED_OUTCOME_UNPROVEN` hibával,
még a munkafázis vége előtt megszakadt (**FAIL**). A 03:05-ös rövid kör két
látogatással, sikeres visszatéréssel és saját runtime-leállással zárt.
A friss térképi végpóz 4,7 cm / 1,14° eltérést adott, a felhasználó a tényleges
visszaérkezést is megerősítette. **Rövid H4 fizikai próba: PASS; teljes 300 s-os
HOME a végső javításokkal: NOT PROVEN.** A választási replay MATCH (16 döntés),
a végső alap-/release-ellenőrzés 24/34 PASS, a megőrzött HYPERACTIVE-út két
regressziója PASS; ezek saját szoftveres scope-jukra vonatkoznak.
A részletes élő eredmény és a capture-vesztés korlátja a fenti feljegyzésben van.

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
A tervezési cél **1,0 m** tárgytávolság; használható nézőpont
**0,7–1,6 m és legfeljebb 35°** irányeltérés. A tényleges pozíció-/távolságmérés és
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

## LVL0–LVL3 skillhierarchia és felelősségi szerződés

A hierarchia a Robot SDK szemantikus képességeit rendezi; nem a V3 L0–L12
rétegeit, jogosultságait vagy processzeit másolja. A szint a feladat jelentését
jelöli, nem a Python-kód hosszát vagy a belső robotikai algoritmus összetettségét.
Az egyetlen publikált katalógus a [basic.json](../robot_skills/basic.json),
paraméter- és forrásownere a [SkillLibrary](../r2b4_orchestration/skill_library.py).
A meglévő skillnevek és az SDK közvetlen owner-műveletei tovább használhatók.

| Szint | Felelősség és eredmény | Implementált váz / kapcsolatok |
| --- | --- | --- |
| **LVL0 — elemi szemantikus művelet** | Egy owner körülhatárolt művelete vagy megfigyelése, eredeti idővel/scope-pal és saját eredménnyel. Nem választ otthoni célt. | Állapot/readiness: `get_capabilities`, `read_state`, `report`, `wait`, `call_service`; észlelés: `measure_sensors`, `observe_person`, `observe_objects`, `validate_person_target`; média: `take_photo`, `record_video`; HRI: `speak`, `listen`, `ask`; tudás: `query_world`, `query_spatial`, `observe_world`, `save_memory`, `manage_map`; véges mozgás: `move_relative`, `turn_by`, `navigate_to`, `cancel_motion`. A natív navigáció bonyolultsága nem teszi a koordinátás SDK-műveletet háztartási feladattá. |
| **LVL1 — robotikai eljárás** | Egy konkrét észlelési/térbeli/kommunikációs részfeladat végrehajtása, saját bounded lifecycle-lal. A cél adott; a működő alsó ownerek végzik a követést, navigációt és safety-t. | `monitor_region`, `teach_place`, `teach_person`, `remember_objects`, `go_to_place`, `approach_object`, `room_cruise`, `follow_person`, `face_person`, `search_person`, `return_to_origin`, `greet`, `report_home_run`. Az utóbbi motormentes, egy konkrét futás eredményéből helyi beszámolót készít. Például `approach_object` a térbeli minősítést, a saját megfigyelési igényt és a meglévő Nav2-behaviort használja. |
| **LVL2 — véges funkcionális feladat** | Több részfeladatból és ellenőrzött utófeltételből álló eredmény; friss tudás alapján revideálható. A terv/cursor a Brain goalján marad. | `visit_object(entity_id, timeout_s, announce)` → `approach_object` → `observe_objects` → opcionális `speak` + host által tartósított World-látogatás. Az önálló SDK-hívás és a HOME ugyanazt a `skill.visit_object` planner-receptet használja. A megőrzött M1 `patrol_greet` szintén LVL2: saját, működő Python-fázisait használja. `meet_person(target_track_id, timeout_s)` ugyanazon Brain-receptben végzi a személymegközelítést, a fél-duplex névkérdezést és lezárást. Következő: emberhez vitt beszámoló. |
| **LVL3 — életvezetési policy** | Feladatválasztás, időkeret, prioritás és funkcionális lezárás a meglévő Brain-goalon. Alsó képességet használ, nem válik annak ownerévé. | `hyperactive_life`, `home_life`. A HOME friss új emberhez a közös találkozási receptet részesíti előnyben; egyébként tárgylátogatást kér, majd normál ablakvégén beszámol és visszatér. |

A descriptor `level`, `category`, `requires_motion`, `capabilities`,
`result_description` és új **`uses`** mezője az SDK `list/describe/source`
útján olvasható. A `uses` közvetlen, alacsonyabb szintű skillkapcsolatot ír le;
a katalógus az ismeretlen, önmagára mutató és nem lefelé vezető élt elutasítja.
Nem automatikus végrehajtási sorrend, capability-grant vagy motorengedély.
Owner-API-híváshoz nem készül mesterséges wrapperlánc. A védett repository
skillek másolhatók; a felhasználói másolat szerkeszthető, szintje `None`, és nem
örököl igazolatlan hierarchikus minősítést. Az `availability.ready` itt a
skillforrás olvashatósága; a fizikai readiness mindig az adott owneré.

```python
procedures = await robot.skill.list(level=1)
tasks = await robot.skill.list(level=2)
visit = await robot.skill.invoke("visit_object", entity_id="object:…", timeout_s=90, announce=False)
```

A `run` külön invokációt indít; az `invoke`/`sequence` ugyanazt az SDK-t,
cancelt és erőforrásigényeket viszi tovább. A véges `visit_object` más skillből
is hívható. Nem cseréli másik tárgyra a kért példányt; a határidőn belül nem
igazolt látogatás hiba. Befejezett objective után ugyanazon invokáció új véges
objective-ot kérhet; aktív objective fölé nem indíthat második állapotgépet.
A HOME belső gráfja a receptet ugyanazon goalra lapítja, nem indít nested
HOME-ot vagy új workert. A `return_to_origin` előfeltétele a Brain által már
rögzített, ugyanazon élő invokációhoz tartozó origin és az engedett activity;
a worker nem adhat visszatérési koordinátát. Régi origin nem mozgásjog.

| Owner | Egyetlen állapottartó felelősség | Másik komponens feladata |
| --- | --- | --- |
| **Orchestration/public host** | Kliens-/invokációazonosság, admission/revokáció, saját demand/cleanup, eredeti owner-inputok és eredmények bekötése. | Nem választ új háztartási célt és nem tárol második cursort vagy feldolgozott tárgylistát. |
| **BrainCore** | Egyetlen goal registry, végrehajtási binding, gráf/cursor és goal-lifecycle. | A futáshoz kötött policy-API-n enged átmenetet; nem tartalmaz HOME-tárgy-, beszéd- vagy riportlogikát. |
| **LifePolicy** | LIFE/HOME döntési és outcome-szabályok a Brain ugyanazon goalján, saját registry/cursor nélkül. | A World/Spatial/ObjectMemory nézeteiből dönt; konkrét lépést az SDK-worker hajt végre, pozitív motorjogot nem ad. |
| **LocalTaskPlanner** | Állapotmentes recept-/TaskGraph-képzés és paraméterezés. | Nem futtat, nem pollol és nem tárol második feladatsort. |
| **Közös worker-végrehajtó** | A Brain által kijelölt egy lépés `invoke`-ja, párhuzamos saját megfigyelés/hang, cancel és cleanup. | Nem választ célpontot és nem minősíti saját visszatérési flagjével a robotikai sikert. |
| **Behavior / Spatial / World / perception / voice** | Saját robotikai végrehajtás, térbeli érvényesség, tények/epizódok, tracker és hang. | A geometriai térképet továbbra is a SLAM Toolbox írja; a végső pozitív mozgásauthority változatlan. |

A HOME-recepteknek verziózott method-idjük, bounded lépéseik, explicit célkötésük és
ownerrel igazolt utófeltételeik vannak. A meglévő, önálló Python-algoritmus (például M1) saját belső fázisállapotát őrzi;
a Brain annak teljes goalját birtokolja, nem futtat mellé második fázisgépet.
Nem készül új workflow-DSL, broker,
executive, lifecycle-manager vagy általános pluginrendszer. Új skill először
meglévő ownerből komponáljon; új állapot csak a ténylegesen új felelősséghez kell.

### Funkcionális megvalósítási prioritás

1. **H0/H1 közös alap:** publikált LVL0/LVL1 katalógus, közös LVL2 `visit_object`,
   direkt és nested SDK/worker út; friss tárgy/scope, igazolt érkezés,
   újraészlelés, tartós megjegyzés és STOP. Implementált; fizikai H1 és több
   példány elfogadása továbbra is külön nyitott mérés.
2. **H4 visszatérési szelet:** normál munkaablak → canonical STOP → tényszerű
   helyi riport → ugyanazon invokáció bounded teljes-pózos visszatérése.
   Implementált. A `return` külön host-outcome; hibás póz/scope nem siker.
   A határidőt a policy a döntésnél és a host dispatch előtt is ellenőrzi;
   a behavior és a natív watchdog csak a maradék keretet kapja.
   STOP/cancel/fault/ownerhalál esetén nincs lezáró mozgás.
3. **H1-M memória:** a fenti szoftveres szelet implementált. Következő
   elfogadás: teljes kikapcsolás → emlékek felidézése új észlelés nélkül →
   azonos mentett gráf friss lokalizációja → két külön szék felkeresése,
   újraészlelés, tartós aktualizálás. Fizikai próba csak külön engedéllyel.
4. **H2 emberi találkozás:** implementált LVL1 `approach_person` és
   `ask_person_name`, LVL2 `meet_person`, ugyanazon Brain-goal/TaskGraph és
   LIFE worker útján. A HOME-ban friss új ember elsőbbséget kap. Névleges
   1,15 m-es Nav2-cél, 1,0–1,3 m / 0,30 rad mért nézőpont és igazolt STOP
   után szigorú fél-duplex névkérdés, legfeljebb egy pontosítás, összesen 30 s.
   A PersonIdentity tartós nevet és dátumozott eseményt ment; csend, elutasítás,
   célvesztés és bizonytalan beszélő ismeretlen marad. Több embernél egyező
   ruhaszínű önleírás szükséges, ez nem akusztikus beszélőfelismerés.
   A ruhaszín a meglévő kép-/tracker-owner megfigyelése, nem tartós azonosság.
   A futásnapló sikertelen próbánál is védi az egyszeriséget.
   Részletes szerződés és korlát: [HRI-protokoll](HRI_PROTOCOL.md).
5. **H4 emberhez vitt beszámoló:** LVL2 `report_to_person` a meglévő keresés,
   a H2-ben elkészült megközelítés és a World ugyanazon futásnaplója alapján;
   ember hiányában helyi riport. Ezután a már meglévő visszatérés. Még nyitott.
6. **H3/H5 integráció és fizikai elfogadás:** ismétlésszegény közlések,
   ≥3 tárgypéldány, emberi találkozás, teljes 300 s-os munka és lezárás eredeti
   MCAP-pal/humán értékeléssel. A javítások után a célzott motormentes ellenőrzés,
   `./r test` és közös composition-változásnál `./r test release` szükséges.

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
  kötött hely és a HOME élő SLAM-sessionjéhez kötött térképi kezdőpóz külön
  érvényességi scope; egyiket sem szabad a másikként használni. Térképmódváltás és új mentett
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
| **H1-M — hosszú távú memória** | Kikapcsolás után felidézhető tárgypéldány, hely és dátumozott esemény; érvényes lokalizáció mellett emlékből keresés és új társítás. | Motormentes szelet implementált; valódi teljes kikapcsolás és fizikai visszakeresés NOT PROVEN, a fenti H1-M scope szerint. |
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

## Térképalapú interakciók — a H1-M/H2/H3/H4/H5 folytatása

2027-01-02. A [beérkezett kiegészítés](../Downloads/R2B4_HOME_terkepalapu_interakcio_roadmap.md)
TMP0–TMP6 címkéi az alábbi HOME-szeleteket részletezik; ez az egyetlen aktív roadmap.
A robot térbeli tudás alapján válasszon célt, majd új érzékeléssel ellenőrizze és
pontosítsa azt. A minősített álló tárgy térképi célja nem függ folyamatos
kameralátástól. A dinamikus ember tartós azonossága és aktuális helye külön tény.
A cél megtartása nem motorengedély: STOP/cancel, lease, friss lokalizáció,
akadályvédelem és fél-duplex HRI változatlan.

A 13:59-es humán elfogadású HOME GOLDEN alap megmarad. A 19:55-ös futás
két H2 célvesztése és a külön heartbeat/STOP-confirmation FAIL nem válik
elfogadássá. A 3,027 / 10,216 s host→native rés konkrét belső oka eredeti
határesemények nélkül nyitott. A mentett térképes teljes kikapcsolás és fizikai
visszakeresés, valamint az új H2 fizikai siker továbbra is NOT PROVEN.

A következő sorrend: TMP0 célzott tisztázás és biztonságos STOP; vele
párhuzamosan TMP1 motormentes ellenőrzés és TMP2 funkcionális javítás; majd
TMP3 bounded keresés, TMP4 helybizonytalanság, TMP5 találkozás és TMP6 integráció.
A TMP2 jelenlegi szoftveres szelete landmarkazonosító alapján választ,
RUN_MAP és mentett térkép esetén is megengedi a kamera nélküli ajánlatot,
a globális saved-place `qualified` jelentésének tágítása nélkül. A friss
track csak minősített kiegészítő evidence; sikerhez új canonical társítás kell.
Átmeneti kontextushiány lépéshatáron legfeljebb 3 s-os várakozás; a futó
navigáció a saját ownerének érvényességi ellenőrzése alatt marad. A konkrét
térkép-/scope- vagy bizonyított helyváltozás érvényteleníti a feladat célját.
A TMP1 relokalizáló explicit projektgyökeret kap a supervisortól, a státuszfájl
RAM-beli helyétől függetlenül. Ezek szoftveres változások; fizikai elfogadásuk
külön, az adott próbára vonatkozó evidence alapján állapítható meg.

A [2027-01-02-i célzott ellenőrzés](analysis/20270102_home_map_interaction.md)
65 + 37 fejlesztői tesztet, 24 gate- és 35 release-PASS-t adott. Az engedélyezett
élő 10°-os fordulás előbb egy hibás host HOLD→SAFETY_STOP átvezetést mutatott;
annak javítása után az eredeti 15 s-os határidőnél TIMEOUT lett, mert a natív
NAV2_SUCCESS_UNCONFIRMED állapot és a becsült 2,63° maradó irányhiba megmaradt.
A canonical STOP visszaigazolt, a runtime leállt. TMP0 két sikeres indulás/
megállás elfogadása FAIL; TMP2 kamera nélküli tárgylátogatásának fizikai
elfogadása NOT PROVEN. A natív terminális áthaladás egyik konkrét hibája
azonosított: a korábbi goal checker még forgó robotnál is lezárt. A konfiguráció
most a natív `StoppedGoalChecker` sebességkapuját is kéri, változatlan véges
határidő és mission-toleranciák mellett. A fizikai iránykonvergencia és a korábbi
indítási késés továbbra is nyitott. Az új élő kontroll mozgás előtt Pico
inicializálási timeouttal állt meg; STOP-ACK nem érkezett, új mozgás nem indult.

A későbbi [11:02–11:08-as négy élő teszt](analysis/20270102_home_map_interaction.md#a-11021108-kor-indított-négy-élő-teszt-utáni-javítás)
alapján a Spatial index változatlan World-tényekkel történő újratöltési hibája
javítva: a friss cél független robotupdate mellett megmarad, új mérés/konfliktus
továbbra is átjut. MOVING-ra minősített tárgy megközelítése a meglévő
STOP/OBJECT_TARGET_UNAVAILABLE úton zár, friss STOP után a HOME folytatható.
A lehetetlen, boot előtti Nav2 scan/odom-idő explicit időalaphiba; frissességet
nem kap. A megfigyelés mindkét ROS-offsetet megőrzi az új méréshez.
A 35,45 s-os completion-határ és az időalapeltérés pontos oka még nyitott;
ezeket nem tekintjük a retention-javítással fizikailag lezártnak.
Az új session 10°-os kontrollja friss, 1,685 µs-on belül egyező ROS-időalapok
mellett 9,119 s után natív progress-hibával zárt. Az explicit irányszögű
NAVIGATE most a natív PoseProgressChecker szögfeltételét is használja;
EXPLORE-nál a korábbi 10 cm / 8 s feltétel megmarad. A nulla parancs
revokációja és a STOP-védelem változatlan. A kontroll STOP-visszaigazolt,
a runtime leállt; a fizikai iránykonvergencia és TMP0 elfogadása továbbra
is nyitott. TMP0 fizikai kontroll: FAIL; TMP2/TMP3 fizikai elfogadás: NOT PROVEN.

A TMP3 szoftveres szelete implementált: közös `visit_object` recept → LVL1
`inspect_object`, egy 30 s-os keret, 3 s célfenntartás és legfeljebb két kis
fordulás. A host tényleges mozgásreceiptje után készült kép/range és a canonical
landmark-társítás kell a névhez és a sikermentéshez. Nem-találat `UNCONFIRMED`,
szenzor- vagy fordulási hiba külön ok. Az első/második nézőpont, nem-találat és
STOP/határidő motormentes SDK-kontrollja a fenti mérési leírásban szerepel.
TMP3 fizikai elfogadás: NOT PROVEN.

A [11:40-es és 11:49-es élő futás összevetése](analysis/20270102_home_1140_1149.md)
ugyanazon skillforrást és konfigurációt, de eltérő bootot igazolt. A 11:40-es
széklátogatás és kimondás sikerült, majd a futás heartbeat-producer leállítási
hibával, másodlagos STOP-confirmation hibával zárt. A producer lezárása most
pidfd-hez kötött SIGTERM → bounded SIGKILL utat kap; a friss canonical STOP
visszaigazolása továbbra is szükséges. A VS Code okozta hiba nem bizonyított.
A 11:49-es futás SUCCEEDED/CLOSED: három igazolt és kimondott tárgy, helyi
beszámoló, 1,46 cm / 3,60° becsült visszatérési eltérés. A hat H2-megközelítés
célvesztése és a három TMP3-kisfordulás TIMEOUT-ja külön megmaradó hiba.
A TMP4 újrapróbálási szoftveres szelete implementált a fenti naplóban;
a keresett régi hely bizonytalanságának tartós visszacsatolása még nyitott.
Új fizikai futás nem indult, a javítások fizikai eredménye NOT PROVEN.

### TMP0 – működő alap rögzítése és célzott parancskésés (P0, szűk)
**Cél:** stabil indulás és bizonyítható befejezés; H2 alapkésése ne legyen elfedve a memóriával.
- Eredeti capture alapján a 3,027 / 10,216 s host→native késést bontsd előkészítés/STOP, processz indítás, első mailbox publish, natív befogadás/ACK időkre. A meglévő owner és napló legyen a mérési pont; a PID47465 cleanup eltérés külön vizsgálandó. Ne növeld vakon a freshness vagy watchdog határokat, ne építs új parancsbuszt.
- A tényleges nyers capture alapján a H2 célvesztése nem igazolt Nav2 planítási hiba. A H2 javítása és a statikus térképi cél fejlesztése külön bizonyíték. A késés javítása párhuzamosan előkészíthető a TMP1–2-vel, de mozgásos elfogadást csak igazolt biztonságos STOP mellett.
- **Elfogadás:** pontos időszakasz ismert, javítás után két célzott, engedélyezett indulás/megállás működik; a korábbi HOME GOLDEN fő viselkedése megmarad. Nincs új teljes rendszeraudit. Ha a gyökérok bizonyíték hiányában nyitott, jelöld, ne találgass.

### TMP1 – H1-M térképi és tárgymemória működésének igazolása (P1)
**Cél:** a robot ma megjegyzett tárgyat holnap tényleg megtalálhat.
- Meglévő SLAM Toolbox mentés → konkrét map_id/revision → localization mód, ismert indulási hely vagy meglévő relokalizáció. A hint nélküli globális relokalizáció jelenlegi projektgyökér-problémáját csak ha ez az út használatos, célzottan ellenőrizd (`slam_toolbox_bridge` projektgyökere ne a RAM státuszútvonalból származzon; explicit project root).
- A két külön széket és egy fix tárgyat már a megfelelő **mentett térképre lokalizált** módban tanítsd; canonical world.save, teljes kikapcsolás, visszatöltés, azonos map/revision. Ne relabeld automatikusan a korábbi RUN_MAP tényeit, ne töröld a történeti adatokat.
- A jelenlegi mentett térképi last_known út reuse, külön memóriarendszer nincs.
- **Elfogadás:** új detekció előtt visszaolvasható landmark ID, friss localization után ugyanaz navigálható, egy cél felkeresése és friss újraészlelése sikerül. Két azonos osztályú példány külön marad. Rossz térkép/revízió vagy lokalizálatlan állapot nem ad célt. További többnapos teszt később, nem ipari minősítés.

### TMP2 – a térképi cél legyen elsődleges (P1, lényegi kis funkció)
**Cél:** nem kell a tárgynak folyamatosan a kamerán lennie; ne essen ki a feladatválasztásból.
- `SpatialService.spatial_opportunities`: a már minősített azonos RUN_MAP stationary landmarkot is lehessen felajánlani last-known tudásként friss globális póz, helyes runtime/session/odometry/map scope mellett. Ne tágítsd blanket módon a jelenlegi qualified flaget (mentett helyek qualification); explicit megfelelő landmark-ajánlat. A mentett map út marad.
- `ObjectMemory` / `visit_candidates`: a célválasztás landmark ID szerint legyen egységes, ne egy régi track ID szerint. Friss track kiegészítő evidence, nem útvonal előfeltétele. Különösen ellenőrizd a rebootkor újrahasznált track ID és a last_known kizárási feltételét. Meglévő minősítő owner közli a koordinátát/frame-et; Brain nem számolja.
- Task.bind/visit_target_changed: különítsd el a friss kontextus átmeneti hiányát (bounded HOLD/várakozás), a tényleges térkép-/scope-váltást/konfliktust és az igazolt tárgyelmozdulást (cél érvénytelenítés/replan). A hiányos query nem bizonyít elmozdulást. Ne adjon stale adat új mozgásjogot.
- **Elfogadás:** meglévő laborpróba 1→0 gap helyett ugyanazon RUN_MAP + kamerahiány 1 minősített jelölt, saved map ugyancsak 1; új boot RUN_MAP továbbra sem használható. Direkt visit_object és HOME ugyanazt a receptet használja. Engedélyezett élő próba: tárgy oldalra kerül a kamerából / rövid takarás, a robot a minősített térképi célhoz tovább navigál, majd friss vizsgálat. Negatív kontroll: valódi scope-/helyváltozás, STOP vagy nem biztonságos ösvény esetén nem indul/továbbmegy.

### TMP3 – bounded aktív tárgykeresés és nézőpont (P1)
**Cél:** a helyre érkezés után a robot ne egyetlen sikertelen kameraképnél adja fel.
- A meglévő LVL2 visit_object.Task receptet fejleszd. Beszéd és tartós siker csak friss, ugyanahhoz az instance-hoz kötött pozitív eredmény után. A nyers kamera/LiDAR eseményekből az ObjectObservation/ObjectMemory igazolja az új hely/ID-t.
- Első próbálkozás: meglévő standoff és inspect. Ha nincs találat, 2–5 s **kiinduló, mérés alapján hangolható** célfenntartás / friss megfigyelési ablak, majd legfeljebb kis számú (pl. két) alternatív nézőpont. Álló körülnézés, már meglévő turn_by és observe_objects, csak szükség esetén másik Nav2 által elérhető, costmap szerint biztonságos megfigyelési pont. Ne használj vak hátrálást vagy a tárgy fizikai koordinátáját szabad navigációs pontként. A meglévő nézőpont- és biztonsági logikát használd.
- Legegyszerűbb újrahasznosítható LVL1 eljárás pl. inspect_object/reacquire_object, amely az aktív LVL2 Task adott node-jában a már meglévő SDK-eljárásokkal bounded keresést végez. Nincs külön cursor, nem indít önálló LVL2 taskot futó taskból. Task.observe/complete a tényleges host receiptet és friss post-view kép/range associationt ellenőrzi. Az eredmény szemantikus, a keresés feladata nem találja ki a látogatássikert. A meglévő on_failure él önmagában nem működik a LIFE completion ágon, ne építs hipotetikus recovery frameworköt. Ha generikus bővítés szükséges, csak valódi ilyen szerződéshatáron.
- Ha valamelyik nézőpont sikeres, a régi task folytatódik, név és mentés. Ha nem: keresett terület/rögzített nézőpontok alapján NOT_FOUND_IN_SEARCHED_AREA vagy UNCONFIRMED; a feladat elegánsan lezár, másik feladat választható. Szenzorhiba, megakadályozott mozgatás és takarás külön ok, nem bizonyított hiány.
- **Elfogadás:** 1 tárgy eltűnik a megközelítés közben, majd 1. vagy 2. nézőpontból felismerhető; ugyanaz a landmark, egy siker. Másik próba: valóban nincs ott, bounded feladás, nincs téves siker, nincs végtelen körözés. STOP/cancel közben nincs késői command/mentés/cursor. Elég két célzott kontroll és rövid élő próba, ne követelj száz scenariót.

### TMP4 – eredmény visszacsatolása és változó tárgyhely (P2)
**Cél:** a robot külön tudja, hogy valami létezett és hogy jelenleg hol van.
- A World meglévő object_landmark, object_identity, task_experience és archive adatait használd. Eredeti hely, eredeti mérési idő, map/scope és megfigyelés-forrás maradjon meg. A friss pozitív újraészlelés megerősít; a friss, megfelelő nézőpontból/range-ből bejárt keresési terület nem-találata a **helyre** vonatkozó bizonytalanságot növeli. Nincs törlés, nincs új "utolsó látás" timestamp egy sikertelen keresés miatt. Ne adj önkényes 82%-ot vagy ±25 cm-t olyan adatnak, amely nincs mérve.
- A meglévő MOVING→STATIONARY azonos track esetén már kezeli elmozdulást; a másik track, ugyanaz a címke önmagában nem újraazonosítás. Több azonos szék esetén meglévő, egyértelmű idő-/térbeli társítás és kizáró evidence; hiányában AMBIGUOUS/UNRESOLVED. Új megfigyelési bizonyítékot gyűjt, nem von össze kényszerrel. Elfogadható, hogy egy később áthelyezett teljesen azonos szék tartós fizikai ID-ja nem bizonyítható.
- A felkeresési ledgerben legyen a korábbi eredmény és ok, de egy sikertelen hely ne zárja ki örökre a későbbi új evidence alapján történő kísérletet. Futtatáson belül bounded dedup/cooldown a meglévő ledger alapján. Ne hozz létre második táblát/memória-ownert. A tartós mentés existing ctx.save/world.save, cancellation és egyszeri completion megőrizve.
- **Elfogadás:** egy szék elmozdítása megfigyelt folytonossággal azonos ID-t frissít; két azonos címke takarás/átrendezés után bizonytalan, nem téves összevonás. Üres régi helyen a történeti hely megmarad, az aktuálisan használható hely bizonytalanná válik; csak friss, minősített bizonyítékkal áll vissza, újraindítás után is. Fájl/snapshot és archive ellenőrzés elég; nincs új probabilisztikus framework.

### TMP5 – H2 rugalmas, térképi kontextusú emberi találkozás (P2, TMP0 és a fenti minta után)
**Cél:** a rövid vizuális megszakadás ne vessen véget az egész társas interakciónak; a robot keressen újra, ne indítson vak üldözést.
- MeetPerson.Task és approach_person meglévő út marad. Tartós személyazonosság külön a gyorsan elévülő person_position tracktől. Utolsó észlelési hely/terület csak keresési hipotézis, megőrzött intent. 2–5 s kezdő visszaszerzési ablak, szükség esetén bounded körülnézés / meglévő search_person módszer. Ha a track elavul, **a feladat nem bukik automatikusan**, ugyanakkor közvetlen személymegközelítéshez a friss, azonos személy és safety feltételek maradnak. Ha a robotnak a kereséshez mozognia kell, az csak a minősített térképi szabad megfigyelési pontra, Nav2 és friss LiDAR mellett történjen, nem a személy régi helyére mint interakciós célra. A már engedélyezett véges, igazoltan biztonságos út esetleges folytatása külön capability-owner döntés; a memory nem adhat motorjogot. Név/azonosság alapján nem lehet aktuális helyet feltételezni.
- Megtaláláskor új friss OBSERVED, célazonosság, hely és emberi távolság ellenőrzése; új megközelítés csak új kvalifikációval. A 19:55-ös command start latency nem oldható meg pusztán hosszabb HRI TTL-lel. Ha a személy távozott, elutasítja vagy bizonytalan, lezárás és másik tevékenység.
- Köszönés, bemutatkozás, friss 1–1,3m/irány bizonyíték és STOP után névkérdés, explicit fél-duplex, forráshoz kötött névválasz és memória. Több embernél a ruhaszín nem globális személyazonosító, meglévő attribution. Késői válasz nem köthető új emberhez.
- **Elfogadás:** első egyemberes siker (közelítés, álló helyzet, tényleges hangforduló, mentés); rövid takarás esetén ugyanazon találkozás kísérlete folytatódik, friss újraészlelés igazol; ténylegesen elment embernél bounded feladás és HOME folytatás. Két ember/névcsere kontroll később, kereséskor safety/STOP érvényes. H2 fizikai PASS csak friss tényleges siker.

### TMP6 – integrált HOME és tudáskarbantartás (P3)
**Cél:** használható embodied AI környezetismeret, nem demonstráció.
- HOME Program választ jól minősített emlékezeti célt, új tárgyat vagy kis terület-újraellenőrzést. Költség (távolság, elérhetőség), információ haszna, korábbi látogatás/utolsó ellenőrzés, közben személy prioritás. Először egyszerű szabály: még nem felkeresett vagy régen ellenőrzött minősített tárgy, rövid út; hiányos/ambiguous esetben ne keressen végtelenül. Már meglévő visited_area/coverage felhasználható, de csak a valódi lefedettség scope-jában. Nincs új teljes környezetfeltérképező rendszer.
- H3 hiteles beszámoló: megfigyelte / felkereste / nem találta a keresett helyen / bizonytalan. H4 report_to_person meglévő H2 és H3 felhasználásával, utána a már működő return. Ember hiányában helyi riport. Normál ablakvég és explicit STOP külön.
- H5: 300 s integrált futás, legalább több tárgypéldány, emberi találkozás, beszámoló és hazatérés eredeti MCAP-pal. A már elért 13:59 GOLDEN nem írható felül; az új verzióra külön evidencia.
- **Későbbi opcionális cél:** kompakt szemantikus térkép/World query az LLM számára, mért haszon alapján időbeli változás becslése, tanulás a sikertelen viewpointokból. Nem előfeltétel. Ne tölts teljes world dumpot LLM-be, és ne építs új ontológiát.

## A következő session konkrét belépője

Olvasd az [AGENTS](../AGENTS.md) szabályait, ezt a lapot és a
[GOLDEN lezárását](AGENTIKUS_KEPESSEGEK.md), majd `git status --short`.
Őrizd a working tree módosításait; commit/push csak külön kérésre.
A H0/H1 érintett útját szűken kövesd: symbol → hívó → production bekötés →
aktív config → célzott ellenőrzés. Ne indíts új általános auditot vagy roadmapet.

A H0/H1, az SDK-ból elérhető LVL2 tárgylátogatás, a H4 visszatérési és a H1-M memória szoftveres szelete elkészült a fenti scope-ban.
A következő célokat a fenti TMP0–TMP6 sorrend vezeti: a térképi tárgycél és
a bounded újrakeresés folytatása, a H2 fizikai minősítése és az emberhez vitt
H4-beszámoló, a 13:59-es humán elfogadású HOME GOLDEN alap megőrzésével. A H1-M teljes
kikapcsolás utáni fizikai visszakeresése külön NOT PROVEN marad.
A sorrendet és a legkisebb szükséges
strukturális változást a source alapján válaszd; a teljes HOME tervet ne váltsa
fel új infrastruktúra-program. Az itt még nem implementált részek a H0–H5
táblában maradnak nyilván. Új sessionben az élő mozgáshoz külön kifejezett
felhasználói engedély kell; a korábbi GOLDEN-futások engedélye nem bootengedély.
